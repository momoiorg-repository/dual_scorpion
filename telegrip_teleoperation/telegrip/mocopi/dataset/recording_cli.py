"""Terminal entry point for the same episode worker as LeLab."""

import json
import select
import sys
from pathlib import Path

from .recording import EpisodeRecorder, RecordingSettings
from .with_camera_cad import require_model


def record(config, args):
    settings = RecordingSettings(**json.loads(Path(args.settings).read_text()))
    config["recording_model_provenance"] = require_model(config)
    recorder = EpisodeRecorder(config, settings, args.session, args.output)
    recorder.start(export_only=args.export_only)
    announced = None
    controls = {"n": "next", "r": "rerecord", "p": "pause", "c": "resume", "m": "mark", "s": "stop"}
    interactive = sys.stdin.isatty()
    if interactive:
        print("n next / r re-record / p pause / c resume / m mark contact / s stop, then Enter")
    try:
        while recorder.worker.is_alive():
            view = recorder.status()
            current = (view["current_phase"], view["saved_episodes"], view["reference_index"])
            if current != announced:
                print(
                    f"{current[0]} · {current[1]}/{settings.num_episodes} saved · mark {current[2]}",
                    flush=True,
                )
                announced = current
            if interactive and select.select([sys.stdin], [], [], 0.2)[0]:
                control = controls.get(sys.stdin.readline().strip().lower())
                if control:
                    try:
                        recorder.control(control)
                    except ValueError as exc:
                        print(exc, file=sys.stderr)
            else:
                recorder.worker.join(0.15)
    except KeyboardInterrupt:
        recorder.control("stop")
        recorder.worker.join()
    status = recorder.status()
    if status["current_phase"] == "failed":
        raise RuntimeError(status["error"])
    return {k: v for k, v in status.items() if k not in ("preview", "device_status")}
