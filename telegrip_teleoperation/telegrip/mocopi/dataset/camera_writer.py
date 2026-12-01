"""Bounded per-camera JPEG queue shared by primary and accessory capture."""

import json
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor


def write_json_line(file, row):
    file.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
    file.flush()


class CameraWriter:
    def __init__(self, root, file, name, *, frame_limit=8, byte_limit=64 * 1024**2, quality=95):
        self.root, self.file, self.name = root, file, name
        self.frame_limit, self.byte_limit, self.quality = frame_limit, byte_limit, quality
        self.pending = deque()
        self.queued_bytes = 0
        self.max_queue = 0
        self.max_bytes = 0
        self.saturated = False
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"{name}-jpeg")

    def __enter__(self):
        return self

    def _save(self, row, image, jpeg):
        import cv2

        started = time.monotonic()
        target = self.root / row["file"]
        if jpeg is not None:
            target.write_bytes(jpeg)
        else:
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                raise OSError(f"JPEG encoding failed: {target.name}")
            row["encode_duration_s"] = time.monotonic() - started
            target.write_bytes(encoded)
        row["storage_duration_s"] = time.monotonic() - started
        write_json_line(self.file, row)

    def submit(self, row, image, jpeg=None):
        while self.pending and self.pending[0][0].done():
            future, size = self.pending.popleft()
            self.queued_bytes -= size
            future.result()
        size = image.nbytes if jpeg is None else len(jpeg)
        if len(self.pending) >= self.frame_limit or self.queued_bytes + size > self.byte_limit:
            self.saturated = True
            raise RuntimeError(f"{self.name}: JPEG writer queue saturated; episode rejected")
        future = self.executor.submit(self._save, row, image.copy() if jpeg is None else None, jpeg)
        self.pending.append((future, size))
        self.queued_bytes += size
        self.max_queue = max(self.max_queue, len(self.pending))
        self.max_bytes = max(self.max_bytes, self.queued_bytes)

    def stats(self):
        return {
            "queue_size": sum(not future.done() for future, _ in self.pending),
            "queue_capacity": self.frame_limit,
            "byte_capacity": self.byte_limit,
            "max_queue_size": self.max_queue,
            "max_queue_bytes": self.max_bytes,
            "saturated": self.saturated,
        }

    def __exit__(self, exc_type, *_):
        self.executor.shutdown(wait=True)
        if exc_type is None:
            for future, _ in self.pending:
                future.result()
