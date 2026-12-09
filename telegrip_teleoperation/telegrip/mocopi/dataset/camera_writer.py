"""Bounded per-camera JPEG queue shared by primary and accessory capture."""

import json
import math
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from numbers import Integral

import numpy as np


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
        self.frames = 0
        self.last_stamp = -math.inf
        self.last_frame_id = None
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

    def record_frame(self, source, *, origin, earliest, directory, shape, stop):
        """Read on the acquisition thread and submit one validated frame for storage."""
        stamp, image = source.read()
        if not math.isfinite(stamp):
            raise ValueError(f"{self.name}: camera timestamp is not finite")
        if stop.is_set() or stamp < earliest:
            return
        if stamp <= self.last_stamp:
            raise ValueError(f"{self.name}: camera timestamps must increase")
        if image.shape != shape or image.dtype != np.uint8:
            raise ValueError(f"{self.name}: expected uint8 BGR {shape}, got {image.dtype} {image.shape}")
        frame_id = getattr(source, "last_frame_id", self.frames)
        if (
            not isinstance(frame_id, Integral)
            or frame_id < 0
            or (self.last_frame_id is not None and frame_id <= self.last_frame_id)
        ):
            raise ValueError(f"{self.name}: camera frame IDs must increase")
        metrics = dict(getattr(source, "last_metrics", {}))
        if "skipped_frames" in metrics:
            # Open cameras keep producing frames between episodes.
            metrics["skipped_frames"] = frame_id - self.last_frame_id - 1 if self.frames else 0
            if not self.frames:
                metrics["sampled_content_repeat"] = False
        row = {
            **metrics,
            "file": f"{directory}/{self.frames:08d}.jpg",
            "timestamp_s": stamp - origin,
            "frame_id": int(frame_id),
        }
        try:
            self.submit(row, image, getattr(source, "last_jpeg", None))
        finally:
            if reporter := getattr(source, "report_writer_stats", None):
                reporter(self.stats())
        self.frames += 1
        self.last_stamp, self.last_frame_id = stamp, frame_id
        return row, image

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
