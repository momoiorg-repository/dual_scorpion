"""Non-destructive video-editor-style interval cutter for MOCOPI / HumanGripper takes."""

from __future__ import annotations

import contextlib
import json
import os
import shutil
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from .mocopi_playback import attempt_folder, prepare_playback

_editor_lock = threading.Lock()


def _load_json_rows(path: Path) -> tuple[list[dict[str, Any]], np.ndarray]:
    if not path.is_file():
        return [], np.empty(0, dtype=float)
    with path.open(encoding="utf-8") as handle:
        rows = [json.loads(line) for line in handle if line.strip()]
    stamps = np.asarray([float(row["timestamp_s"]) for row in rows], dtype=float)
    return rows, stamps


def _write_json_lines(path: Path, rows: list[dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")


def _link_or_copy(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        dst.unlink()
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def _snapshot_tree(src: Path, dst: Path) -> None:
    """Copy metadata/jsonl files and hardlink images into backup/staging tree."""
    dst.mkdir(parents=True, exist_ok=True)
    for root_str, dirs, files in os.walk(src):
        rel_root = Path(root_str).relative_to(src)
        for d in dirs:
            (dst / rel_root / d).mkdir(parents=True, exist_ok=True)
        for name in files:
            s_file = Path(root_str) / name
            d_file = dst / rel_root / name
            if s_file.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp", ".webp"}:
                _link_or_copy(s_file, d_file)
            else:
                shutil.copy2(s_file, d_file)


def _atomic_swap_dir(target: Path, staged: Path, backup_tmp: Path) -> None:
    if backup_tmp.exists():
        shutil.rmtree(backup_tmp)
    if target.exists():
        target.rename(backup_tmp)
    try:
        staged.rename(target)
    except BaseException:
        if backup_tmp.exists() and not target.exists():
            backup_tmp.rename(target)
        raise
    if backup_tmp.exists():
        shutil.rmtree(backup_tmp)


def _playback_window(
    manager: Any,
    row: dict[str, Any],
    raw: Path,
    metadata: dict[str, Any],
    cam_stamps: np.ndarray,
    plan: dict[str, Any] | None,
) -> tuple[float, float, int]:
    if plan and plan.get("frames"):
        frames = plan["frames"]
        fps = int(plan.get("fps") or manager.settings.fps or 30)
        start = float(frames[0]["source_time_s"])
        end = float(frames[-1]["source_time_s"])
        return start, end, fps
    fps = int(manager.settings.fps or 30)
    usable_end = (
        float(metadata["usable_end_s"])
        if float(metadata.get("trim_end_s", 0.0) or 0.0) > 0 and metadata.get("usable_end_s") is not None
        else float(cam_stamps[-1])
    )
    start = max(float(cam_stamps[0]), float(row.get("start_s", metadata.get("recording_start_s", cam_stamps[0]))))
    end = min(usable_end, float(row.get("end_s", usable_end)))
    if not start < end:
        start, end = float(cam_stamps[0]), usable_end
    return start, end, fps


def _extract_issue_ranges(
    plan: dict[str, Any] | None,
    origin_s: float,
    total_duration_s: float,
    fps: int,
) -> list[dict[str, Any]]:
    if not plan or not plan.get("frames"):
        return []
    reasons = plan.get("blocking_reasons") or []
    if not reasons:
        return []
    frames = plan["frames"]
    by_frame: dict[int, list[str]] = {}
    for entry in reasons:
        idx = entry.get("frame")
        if isinstance(idx, int) and 0 <= idx < len(frames):
            side = entry.get("side")
            text = str(entry.get("reason") or "IK failed")
            label = f"{side}: {text}" if side else text
            by_frame.setdefault(idx, []).append(label)
    if not by_frame:
        return []

    pad = 0.5 / max(fps, 1)
    merge_gap = max(0.12, 2.5 / max(fps, 1))
    ranges: list[dict[str, Any]] = []
    for idx in sorted(by_frame):
        t_rel = float(frames[idx]["source_time_s"]) - origin_s
        s = max(0.0, t_rel - pad)
        e = min(total_duration_s, t_rel + pad)
        reason_text = "; ".join(dict.fromkeys(by_frame[idx]))
        if ranges and s - ranges[-1]["end_s"] <= merge_gap:
            ranges[-1]["end_s"] = max(ranges[-1]["end_s"], e)
            ranges[-1]["frame_count"] += 1
            if reason_text not in ranges[-1]["reasons"]:
                ranges[-1]["reasons"].append(reason_text)
        else:
            ranges.append(
                {
                    "start_s": round(s, 3),
                    "end_s": round(e, 3),
                    "frame_count": 1,
                    "reasons": [reason_text],
                }
            )
    for item in ranges:
        item["start_s"] = round(float(item["start_s"]), 3)
        item["end_s"] = round(float(item["end_s"]), 3)
        item["reason"] = " / ".join(item.pop("reasons")[:2])
    return ranges


def _load_plan_for_row(manager: Any, row: dict[str, Any], folder: Path) -> dict[str, Any] | None:
    from telegrip.mocopi.dataset import gripper_bundle, gripper_pipeline

    raw_mocopi = folder / "raw" / "mocopi.jsonl"
    raw_sha = gripper_bundle.digest(raw_mocopi) if raw_mocopi.is_file() else None
    candidates: list[Path] = []
    for key in ("plan", "diagnostic_plan"):
        candidate = row.get(key)
        if candidate and Path(candidate).is_file():
            candidates.append(Path(candidate))
    candidates.extend(sorted(folder.glob("plan*/*.plan.json"), key=lambda p: p.stat().st_mtime_ns, reverse=True))

    for path in candidates:
        try:
            return gripper_pipeline.load_plan(path, manager.config)
        except (ValueError, OSError):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                if (
                    isinstance(data, dict)
                    and isinstance(data.get("frames"), list)
                    and data["frames"]
                    and (raw_sha is None or data.get("raw_mocopi_sha256") in (None, raw_sha))
                ):
                    return data
            except (ValueError, OSError):
                continue
    return None


def has_editable_raw(manager_dir: Path, row: dict[str, Any]) -> bool:
    folder = attempt_folder(manager_dir, row["attempt"])
    raw = folder / "raw"
    return (
        (raw / "session.json").is_file()
        and (raw / "camera.jsonl").is_file()
        and (raw / "mocopi.jsonl").is_file()
    )


def get_editor_state(manager: Any, attempt: int) -> dict[str, Any]:
    with manager.lock:
        rows = manager.doc["episodes"]
        if not 0 <= attempt < len(rows):
            raise ValueError("Unknown attempt")
        row = dict(rows[attempt])
    folder = attempt_folder(manager.directory, attempt)
    raw = (folder / "raw").resolve()
    if raw.parent != folder or not (raw / "session.json").is_file():
        raise ValueError("このテイクには編集可能な録画データがありません")
    metadata = json.loads((raw / "session.json").read_text(encoding="utf-8"))
    if metadata.get("status") not in ("complete", "aborted"):
        raise ValueError("収録の保存が完了してから編集してください")
    cam_rows, cam_stamps = _load_json_rows(raw / "camera.jsonl")
    moc_rows, _ = _load_json_rows(raw / "mocopi.jsonl")
    if len(cam_rows) < 3 or len(moc_rows) < 3:
        raise ValueError("編集するにはカメラと Mocopi が 3 フレーム以上必要です")

    plan = _load_plan_for_row(manager, row, folder)
    origin_s, end_s, fps = _playback_window(manager, row, raw, metadata, cam_stamps, plan)
    total_duration_s = max(0.0, end_s - origin_s)

    playback = None
    try:
        # Prepare seekable video for complete or aborted captures so out-of-range frames can be trimmed.
        playback = prepare_playback(manager, row)
    except (ValueError, OSError, KeyError):
        playback = None

    issue_ranges = _extract_issue_ranges(plan, origin_s, total_duration_s, fps)
    return {
        "attempt": attempt,
        "status": row.get("status"),
        "reason": row.get("reason"),
        "task": manager.settings.task,
        "fps": fps,
        "duration_s": round(total_duration_s, 4),
        "playback_start_s": origin_s,
        "playback_end_s": end_s,
        "frame_count": len(cam_rows),
        "has_original_backup": (folder / "raw.original").is_dir(),
        "edit_history": row.get("edit_history", []),
        "issue_ranges": issue_ranges,
        "ik_mode": (plan or {}).get("mode") or manager.settings.ik_mode,
        "playback": playback,
    }


def check_take_ik(manager: Any, attempt: int, *, ik_mode: str | None = None) -> dict[str, Any]:
    """Run diagnostic IK on an attempt (including rejected/edited takes) without altering status."""
    from telegrip.mocopi.dataset import gripper_pipeline

    with manager.lock:
        rows = manager.doc["episodes"]
        if not 0 <= attempt < len(rows):
            raise ValueError("Unknown attempt")
        row = dict(rows[attempt])
    if not manager.calibration:
        raise ValueError("HumanGripper の校正が設定されていないため IK チェックを行えません")

    folder = attempt_folder(manager.directory, attempt)
    raw = (folder / "raw").resolve()
    metadata = json.loads((raw / "session.json").read_text(encoding="utf-8"))
    if metadata.get("status") != "complete":
        raise ValueError("先に範囲を確定・保存すると IK 可動域チェックを実行できます")
    if not row.get("reference"):
        raise ValueError("基準ポーズ/参照情報がないため IK チェックを行えません")

    mode = ik_mode or manager.settings.ik_mode
    if mode == "default":
        mode = "trajectory-opt"
    cam_rows, cam_stamps = _load_json_rows(raw / "camera.jsonl")
    origin_s, end_s, fps = _playback_window(manager, row, raw, metadata, cam_stamps, None)

    diag_dir = folder / f"plan-diag-{time.time_ns()}"
    report = gripper_pipeline.run(
        manager.config,
        raw,
        manager.settings.calibration,
        diag_dir,
        fps=fps,
        gap=0.06,
        mocopi_gap_s=manager.mocopi_gap_s,
        reference=row["reference"],
        start=origin_s,
        end=end_s,
        obstacles=manager.obstacles,
        mode=mode,
        side=manager.settings.side,
        park=manager.settings.park,
    )
    plan_path = diag_dir / f"{mode}.plan.json"
    plan = gripper_pipeline.load_plan(plan_path, manager.config)
    with manager.lock:
        stored = manager.doc["episodes"][attempt]
        stored["diagnostic_plan"] = str(plan_path)
        stored["metrics"] = report[mode]
        manager._save()
    total_duration_s = max(0.0, end_s - origin_s)
    blocking = int(report[mode]["blocking_frames"])
    return {
        "attempt": attempt,
        "mode": mode,
        "blocking_frames": blocking,
        "ik_passed": blocking == 0,
        "metrics": report[mode],
        "issue_ranges": _extract_issue_ranges(plan, origin_s, total_duration_s, fps),
    }


def _normalize_keep_segments(
    keep_segments: list[list[float]] | list[tuple[float, float]],
    total_duration_s: float,
    min_duration_s: float,
) -> list[tuple[float, float]]:
    if not keep_segments:
        raise ValueError("保持（保存）する区間を 1 つ以上指定してください")
    cleaned: list[tuple[float, float]] = []
    for pair in keep_segments:
        if len(pair) != 2:
            raise ValueError("各保持区間は [開始秒, 終了秒] で指定してください")
        start, end = float(pair[0]), float(pair[1])
        if not np.isfinite([start, end]).all():
            raise ValueError("保持区間の時刻は有限数値である必要があります")
        start = max(0.0, start)
        end = min(total_duration_s, end)
        if end - start <= 1e-4:
            continue
        if cleaned and start <= cleaned[-1][1] + 1e-4:
            prev_s, prev_e = cleaned[-1]
            cleaned[-1] = (prev_s, max(prev_e, end))
        else:
            cleaned.append((start, end))
    total_kept = sum(end - start for start, end in cleaned)
    if not cleaned or total_kept < min_duration_s:
        raise ValueError(f"保持区間の合計が短すぎます（最低 {min_duration_s:.2f} 秒必要です）")
    return cleaned


def _update_reference_for_edit(
    folder: Path,
    row: dict[str, Any],
    raw_mocopi_sha256: str,
    abs_segments: list[tuple[float, float]],
    segment_shifts: list[float],
) -> tuple[str | None, dict[str, Any] | None]:
    ref_str = row.get("reference")
    if not ref_str:
        return None, None
    ref_path = Path(ref_str)
    if not ref_path.is_file():
        return None, None
    ref_doc = json.loads(ref_path.read_text(encoding="utf-8"))
    point_kind = ref_doc.get("point_kind")
    if point_kind == "neutral_pose":
        updated = {**ref_doc, "mocopi_sha256": raw_mocopi_sha256, "points": []}
        staged_ref = ref_path.with_suffix(".json.tmp")
        staged_ref.write_text(json.dumps(updated, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        staged_ref.replace(ref_path)
        return str(ref_path), None

    # Legacy contact marks: remap any mark inside kept segments; fail clearly if fewer than 3 remain.
    remapped_points = []
    for pt in ref_doc.get("points", []):
        stamp = float(pt["timestamp_s"])
        for (seg_s, seg_e), shift in zip(abs_segments, segment_shifts, strict=True):
            if seg_s - 0.06 <= stamp <= seg_e + 0.06:
                remapped_points.append({**pt, "timestamp_s": stamp + shift})
                break
    if len(remapped_points) < 3:
        raise ValueError(
            "contact 基準点マーク（3点以上）を含まない編集はサポートされていません。"
            "開始直後の基準点タッチ区間を残すか、ニュートラルポーズ校正をご使用ください。"
        )
    updated = {**ref_doc, "mocopi_sha256": raw_mocopi_sha256, "points": remapped_points}
    staged_ref = ref_path.with_suffix(".json.tmp")
    staged_ref.write_text(json.dumps(updated, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    staged_ref.replace(ref_path)
    return str(ref_path), None


def edit_attempt(
    manager: Any,
    attempt: int,
    keep_segments: list[list[float]] | list[tuple[float, float]],
    *,
    recheck_ik: bool = True,
    ik_mode: str | None = None,
) -> dict[str, Any]:
    """Slice and splice raw streams cleanly to keep only operator-selected intervals."""
    from telegrip.mocopi.dataset import gripper_bundle as bundle, gripper_pipeline as pipeline
    from telegrip.mocopi.dataset.gripper_quality import sync_failure_message, sync_report
    from telegrip.mocopi.dataset.session import Session, aligned_segments, common_stream_end

    with _editor_lock:
        with manager.lock:
            if manager.worker and manager.worker.is_alive():
                raise ValueError("録画またはエクスポート中はエピソードを編集できません")
            rows = manager.doc["episodes"]
            if not 0 <= attempt < len(rows):
                raise ValueError("Unknown attempt")
            row = dict(rows[attempt])

        folder = attempt_folder(manager.directory, attempt)
        raw = (folder / "raw").resolve()
        if raw.parent != folder or not (raw / "session.json").is_file():
            raise ValueError("編集対象の生データが見つかりません")

        metadata = json.loads((raw / "session.json").read_text(encoding="utf-8"))
        if metadata.get("status") not in ("complete", "aborted"):
            raise ValueError("録画が完了していないため編集できません")

        cam_rows, cam_stamps = _load_json_rows(raw / "camera.jsonl")
        moc_rows, moc_stamps = _load_json_rows(raw / "mocopi.jsonl")
        if len(cam_rows) < 3 or len(moc_rows) < 3:
            raise ValueError("カメラまたは Mocopi フレームが不足しています")

        plan = _load_plan_for_row(manager, row, folder)
        origin_s, end_s, fps = _playback_window(manager, row, raw, metadata, cam_stamps, plan)
        total_duration_s = max(0.0, end_s - origin_s)
        min_keep = max(0.1, 3.0 / max(fps, 1))
        rel_segments = _normalize_keep_segments(keep_segments, total_duration_s, min_keep)
        abs_segments = [(origin_s + s, origin_s + e) for s, e in rel_segments]

        # Back up the untouched original take once before first edit.
        original_backup = folder / "raw.original"
        if not original_backup.exists():
            staging_backup = folder / f".raw.original.{time.time_ns()}"
            _snapshot_tree(raw, staging_backup)
            ref_str = row.get("reference")
            if ref_str and Path(ref_str).is_file():
                shutil.copy2(Path(ref_str), staging_backup / ".editor_reference.json")
            origin_doc = {
                "start_s": row.get("start_s"),
                "end_s": row.get("end_s"),
                "duration_s": row.get("duration_s"),
                "frame_count": row.get("frame_count"),
                "trim_end_s": row.get("trim_end_s", 0.0),
                "status": row.get("status"),
                "reason": row.get("reason"),
            }
            (staging_backup / ".editor_origin.json").write_text(json.dumps(origin_doc, indent=2), encoding="utf-8")
            staging_backup.rename(original_backup)

        # Load optional accessory & slam streams.
        stream_specs: dict[str, tuple[list[dict[str, Any]], np.ndarray, bool]] = {}
        if metadata.get("head_pose_source") == "slam" and (raw / "slam.jsonl").is_file():
            s_rows, s_stamps = _load_json_rows(raw / "slam.jsonl")
            stream_specs["slam"] = (s_rows, s_stamps, False)
        accessories_meta = dict(metadata.get("accessories", {}))
        for acc_name, acc_spec in accessories_meta.items():
            acc_path = (raw / acc_spec["file"]).resolve()
            if not acc_path.is_relative_to(raw):
                raise ValueError(f"不正なアクセサリパスです: {acc_name}")
            a_rows, a_stamps = _load_json_rows(acc_path)
            stream_specs[acc_name] = (a_rows, a_stamps, acc_name.startswith("wrist_"))

        # Partition every stream cleanly across segments using non-overlapping Voronoi windows.
        num_segs = len(abs_segments)
        dt = 1.0 / max(fps, 1)
        seg_cam: list[list[dict[str, Any]]] = []
        seg_moc: list[list[dict[str, Any]]] = []
        seg_extra: dict[str, list[list[dict[str, Any]]]] = {k: [] for k in stream_specs}
        segment_shifts: list[float] = []
        prev_cam_last: float | None = None
        last_stream_remapped: dict[str, float] = {}

        for idx, (seg_s, seg_e) in enumerate(abs_segments):
            # Primary camera strictly inside [seg_s - half_dt, seg_e + half_dt], partitioned by midpoints.
            left_bound = float("-inf") if idx == 0 else 0.5 * (abs_segments[idx - 1][1] + seg_s)
            right_bound = float("inf") if idx == num_segs - 1 else 0.5 * (seg_e + abs_segments[idx + 1][0])

            cam_lo = max(left_bound, seg_s - 0.5 * dt) if idx > 0 else max(-1e9, seg_s - 0.5 * dt)
            cam_hi = min(right_bound, seg_e + 0.5 * dt) if idx < num_segs - 1 else min(1e9, seg_e + 0.5 * dt)
            c_mask = (cam_stamps >= cam_lo) & (cam_stamps <= cam_hi)
            if idx == num_segs - 1:
                c_mask &= cam_stamps <= seg_e + 0.5 * dt
            c_rows = [cam_rows[i] for i in np.flatnonzero(c_mask)]
            if not c_rows:
                # Fallback to nearest frame inside exact [seg_s, seg_e] if subsegment was ultra-short
                c_mask = (cam_stamps >= seg_s - dt) & (cam_stamps <= seg_e + dt)
                c_rows = [cam_rows[i] for i in np.flatnonzero(c_mask)]
            if not c_rows:
                raise ValueError(f"保持区間 {idx + 1} ({rel_segments[idx][0]:.2f}s - {rel_segments[idx][1]:.2f}s) にカメラフレームがありません")

            c_t0 = float(c_rows[0]["timestamp_s"])
            c_t1 = float(c_rows[-1]["timestamp_s"])
            max_splice_pad = min(0.025, 0.42 * dt)
            pad_l = 0.06 if idx == 0 else min(max_splice_pad, max(0.0, seg_s - abs_segments[idx - 1][1]) * 0.45)
            pad_r = 0.06 if idx == num_segs - 1 else min(max_splice_pad, max(0.0, abs_segments[idx + 1][0] - seg_e) * 0.45)
            aux_lo = max(left_bound + 1e-7, c_t0 - pad_l) if idx > 0 else c_t0 - pad_l
            aux_hi = min(right_bound - 1e-7, c_t1 + pad_r) if idx < num_segs - 1 else c_t1 + pad_r

            m_mask = (moc_stamps >= aux_lo) & (moc_stamps <= aux_hi)
            m_rows = [moc_rows[i] for i in np.flatnonzero(m_mask)]
            if not m_rows:
                raise ValueError(f"保持区間 {idx + 1} に Mocopi フレームがありません")

            seg_extras_rows: dict[str, list[dict[str, Any]]] = {}
            for name, (s_rows, s_stamps, _) in stream_specs.items():
                mask = (s_stamps >= aux_lo) & (s_stamps <= aux_hi)
                selected = [s_rows[i] for i in np.flatnonzero(mask)]
                if not selected and len(s_rows):
                    nearest = int(np.argmin(np.abs(s_stamps - 0.5 * (c_t0 + c_t1))))
                    if aux_lo <= float(s_stamps[nearest]) <= aux_hi:
                        selected = [s_rows[nearest]]
                seg_extras_rows[name] = selected

            # Keep primary camera grid cadence across splice seams while preserving strict monotonicity for all streams.
            if prev_cam_last is None:
                shift = -c_t0
            else:
                shift = (prev_cam_last + dt) - c_t0
                stream_pairs = [
                    ("camera", c_t0),
                    ("mocopi", float(m_rows[0]["timestamp_s"])),
                    *((name, float(sel[0]["timestamp_s"])) for name, sel in seg_extras_rows.items() if sel),
                ]
                for s_name, first_t in stream_pairs:
                    if s_name in last_stream_remapped:
                        shift = max(shift, last_stream_remapped[s_name] - first_t + 1e-4)

            segment_shifts.append(shift)
            prev_cam_last = c_t1 + shift
            last_stream_remapped["camera"] = c_t1 + shift
            last_stream_remapped["mocopi"] = float(m_rows[-1]["timestamp_s"]) + shift
            for name, sel in seg_extras_rows.items():
                if sel:
                    last_stream_remapped[name] = float(sel[-1]["timestamp_s"]) + shift

            seg_cam.append(c_rows)
            seg_moc.append(m_rows)
            for name, sel in seg_extras_rows.items():
                seg_extra[name].append(sel)

        # Materialize staged raw directory atomically.
        with tempfile.TemporaryDirectory(dir=folder) as tmp_root:
            staged = Path(tmp_root) / "raw"
            staged.mkdir(parents=True, exist_ok=True)
            for name in os.listdir(raw):
                src_item = raw / name
                if src_item.is_file() and src_item.suffix in {".yaml", ".yml"}:
                    shutil.copy2(src_item, staged / name)

            new_cam: list[dict[str, Any]] = []
            for seg_rows, shift in zip(seg_cam, segment_shifts, strict=True):
                for item in seg_rows:
                    src_img = (raw / item["file"]).resolve()
                    dst_img = (staged / item["file"]).resolve()
                    if src_img.is_file():
                        _link_or_copy(src_img, dst_img)
                    new_cam.append(
                        {
                            **item,
                            "frame_id": len(new_cam),
                            "timestamp_s": float(item["timestamp_s"] + shift),
                        }
                    )
            _write_json_lines(staged / "camera.jsonl", new_cam)

            new_moc: list[dict[str, Any]] = []
            for seg_rows, shift in zip(seg_moc, segment_shifts, strict=True):
                for item in seg_rows:
                    updated_item = {**item, "timestamp_s": float(item["timestamp_s"] + shift)}
                    if "frame_id" in updated_item:
                        # Guarantee strictly increasing frame_id even across edited captures.
                        updated_item["frame_id"] = len(new_moc)
                    new_moc.append(updated_item)
            _write_json_lines(staged / "mocopi.jsonl", new_moc)

            new_slam_count = 0
            if "slam" in stream_specs:
                new_slam: list[dict[str, Any]] = []
                for seg_rows, shift in zip(seg_extra["slam"], segment_shifts, strict=True):
                    for item in seg_rows:
                        new_slam.append({**item, "timestamp_s": float(item["timestamp_s"] + shift)})
                _write_json_lines(staged / "slam.jsonl", new_slam)
                new_slam_count = len(new_slam)

            new_accessories = {}
            for name, acc_spec in accessories_meta.items():
                is_wrist = stream_specs[name][2]
                out_rows: list[dict[str, Any]] = []
                for seg_rows, shift in zip(seg_extra[name], segment_shifts, strict=True):
                    for item in seg_rows:
                        updated_item = {**item, "timestamp_s": float(item["timestamp_s"] + shift)}
                        if is_wrist and "file" in updated_item:
                            src_img = (raw / updated_item["file"]).resolve()
                            dst_img = (staged / updated_item["file"]).resolve()
                            if src_img.is_file():
                                _link_or_copy(src_img, dst_img)
                            if "frame_id" in updated_item:
                                updated_item["frame_id"] = len(out_rows)
                        out_rows.append(updated_item)
                if not out_rows:
                    raise ValueError(f"保持区間後にアクセサリストリーム {name} が空になりました")
                _write_json_lines(staged / acc_spec["file"], out_rows)
                new_accessories[name] = {**acc_spec, "frames": len(out_rows)}

            # Update session.json cleanly as complete + unclipped
            new_meta = {
                **metadata,
                "status": "complete",
                "trim_end_s": 0.0,
                "usable_end_s": None,
                "camera_frames": len(new_cam),
                "mocopi_frames": len(new_moc),
                "recording_start_s": float(new_cam[0]["timestamp_s"]),
                "recording_end_s": float(new_cam[-1]["timestamp_s"]),
                "actual_recording_duration_s": float(new_cam[-1]["timestamp_s"] - new_cam[0]["timestamp_s"]),
                "edited": True,
                "edited_keep_segments": [[round(s, 4), round(e, 4)] for s, e in rel_segments],
            }
            for k in ("usable_camera_frames", "usable_mocopi_frames", "usable_slam_frames"):
                new_meta.pop(k, None)
            if "slam" in stream_specs:
                new_meta["slam_frames"] = new_slam_count
            if new_accessories:
                new_meta["accessories"] = new_accessories
            (staged / "session.json").write_text(
                json.dumps(new_meta, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                encoding="utf-8",
            )

            # Validate staged session before swapping!
            raw_mocopi_sha = bundle.digest(staged / "mocopi.jsonl")
            recovered_reference: str | None = None
            if row.get("reference"):
                _update_reference_for_edit(folder, row, raw_mocopi_sha, abs_segments, segment_shifts)
            elif (
                manager.calibration
                and (manager.calibration.get("registration") or {}).get("mode") == "neutral_pose"
                and not manager.settings.reference_points
            ):
                ref_path = folder / "reference.json"
                bundle.write_new_json(
                    ref_path,
                    {
                        "mocopi_sha256": raw_mocopi_sha,
                        "point_kind": "neutral_pose",
                        "points": [],
                    },
                )
                recovered_reference = str(ref_path)

            from telegrip.mocopi.dataset.session import accessory_stream, camera_grid_start

            staged_session = Session(staged)
            min_starts = [float(staged_session.camera_times[0]), float(staged_session.motion_times[0])]
            for acc_name in staged_session.meta.get("accessories", {}):
                _, acc_stamps = accessory_stream(staged_session, acc_name)
                min_starts.append(float(acc_stamps[0]))
            if staged_session.slam_times is not None:
                min_starts.append(float(staged_session.slam_times[0]))
            new_start_s = camera_grid_start(staged_session.camera_times, max(min_starts))
            new_end_s = float(common_stream_end(staged_session, 0.06))
            if new_end_s - new_start_s < 2 / fps:
                raise ValueError("編集後の有効時間が短すぎます（最低 3 フレーム以上必要です）")

            quality = sync_report(
                staged_session,
                fps,
                new_start_s,
                new_end_s,
                max_gap_s=0.06,
                mocopi_gap_s=manager.mocopi_gap_s,
            )
            if not quality["passes"]:
                raise ValueError(f"編集後のセンサー同期が条件を満たしません: {sync_failure_message(quality)}")
            if not manager.calibration:
                segs, _ = aligned_segments(staged_session, fps, 0.06, start_s=new_start_s, end_s=new_end_s)
                if len([seg for seg in segs if len(seg) >= 2]) != 1:
                    raise ValueError("編集後の Mocopi データが 1 本の連続区間になりません")

            # Swap staged -> raw cleanly
            backup_tmp = folder / f".raw.swap.{time.time_ns()}"
            _atomic_swap_dir(raw, staged, backup_tmp)

        # Invalidate cached playback videos so UI reloads edited footage immediately
        playback_dir = folder / "playback"
        if playback_dir.is_dir():
            shutil.rmtree(playback_dir, ignore_errors=True)

        # Verify reference against the swapped session if HumanGripper calibration is attached
        effective_ref = recovered_reference or row.get("reference")
        if manager.calibration and effective_ref:
            swapped_session = Session(raw)
            ref_quality = pipeline._verify_reference(
                swapped_session, manager.calibration, effective_ref, manager.config
            )
        else:
            ref_quality = row.get("reference_quality")

        edit_entry = {
            "edited_at_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "keep_segments_s": [[round(s, 3), round(e, 3)] for s, e in rel_segments],
            "new_duration_s": round(new_end_s - new_start_s, 3),
        }

        with manager.lock:
            stored = manager.doc["episodes"][attempt]
            stored.pop("plan", None)
            stored.pop("diagnostic_plan", None)
            stored.pop("metrics", None)
            stored.pop("dataset_episode_index", None)
            stored.update(
                start_s=new_start_s,
                end_s=new_end_s,
                duration_s=new_end_s - new_start_s,
                frame_count=len(new_cam),
                trim_end_s=0.0,
                quality=quality,
                **({"reference": effective_ref} if effective_ref else {}),
                reference_quality=ref_quality,
                status="accepted",
                reason=None,
                edited=True,
                edit_history=[*stored.get("edit_history", []), edit_entry],
            )
            manager._save()
            row_snapshot = dict(stored)

        ik_passed: bool | None = None
        ik_error: str | None = None
        if recheck_ik and manager.calibration and row_snapshot.get("reference"):
            chosen_mode = ik_mode or manager.settings.ik_mode
            if chosen_mode == "default":
                chosen_mode = "trajectory-opt"
            try:
                updated_row = manager._make_plan(dict(row_snapshot), mode=chosen_mode)
                with manager.lock:
                    manager.doc["episodes"][attempt].update(updated_row, status="accepted", reason=None)
                    manager._save()
                ik_passed = True
            except ValueError as exc:
                ik_passed = False
                ik_error = str(exc)
                # Preserve edited raw + sync + diagnostic_plan WITHOUT rejecting/discarding edits or raising HTTP 500!
                diag_plans = sorted(folder.glob("plan*/*.plan.json"), key=lambda p: p.stat().st_mtime_ns, reverse=True)
                with manager.lock:
                    target_row = manager.doc["episodes"][attempt]
                    target_row["status"] = "accepted"
                    target_row["reason"] = f"編集保存済（IK 再調整待ち: {ik_error}）"
                    if diag_plans:
                        target_row["diagnostic_plan"] = str(diag_plans[0])
                    manager._save()

        editor_state = get_editor_state(manager, attempt)
        return {
            "status": "edited",
            "attempt": attempt,
            "ik_passed": ik_passed,
            "ik_error": ik_error,
            "editor": editor_state,
            "session": manager.status(),
        }


def reset_attempt_edits(manager: Any, attempt: int) -> dict[str, Any]:
    """Restore raw.original back to raw so the operator starts cleanly from the unedited capture."""
    from telegrip.mocopi.dataset.gripper_quality import sync_report
    from telegrip.mocopi.dataset.session import Session, common_stream_end

    with _editor_lock:
        with manager.lock:
            if manager.worker and manager.worker.is_alive():
                raise ValueError("録画またはエクスポート中は復元できません")
            rows = manager.doc["episodes"]
            if not 0 <= attempt < len(rows):
                raise ValueError("Unknown attempt")
            row = dict(rows[attempt])

        folder = attempt_folder(manager.directory, attempt)
        raw = (folder / "raw").resolve()
        backup = folder / "raw.original"
        if not backup.is_dir():
            raise ValueError("元データのバックアップが存在しません（未編集のテイクです）")

        with tempfile.TemporaryDirectory(dir=folder) as tmp_root:
            restored = Path(tmp_root) / "raw"
            _snapshot_tree(backup, restored)
            origin_ref = restored / ".editor_reference.json"
            if origin_ref.is_file() and row.get("reference"):
                shutil.copy2(origin_ref, Path(row["reference"]))
            origin_meta = restored / ".editor_origin.json"
            origin_doc = json.loads(origin_meta.read_text(encoding="utf-8")) if origin_meta.is_file() else {}
            origin_ref.unlink(missing_ok=True)
            origin_meta.unlink(missing_ok=True)

            backup_tmp = folder / f".raw.swap.{time.time_ns()}"
            _atomic_swap_dir(raw, restored, backup_tmp)

        shutil.rmtree(backup, ignore_errors=True)
        playback_dir = folder / "playback"
        if playback_dir.is_dir():
            shutil.rmtree(playback_dir, ignore_errors=True)

        metadata = json.loads((raw / "session.json").read_text(encoding="utf-8"))
        restored_status = origin_doc.get("status", "accepted")
        quality = row.get("quality")
        if metadata.get("status") == "complete":
            sess = Session(raw)
            start_s = origin_doc.get("start_s") or float(sess.camera_times[0])
            end_s = origin_doc.get("end_s") or float(common_stream_end(sess, 0.06))
            with contextlib.suppress(ValueError):
                quality = sync_report(sess, manager.settings.fps, start_s, end_s, max_gap_s=0.06, mocopi_gap_s=manager.mocopi_gap_s)
        else:
            start_s = origin_doc.get("start_s")
            end_s = origin_doc.get("end_s")

        with manager.lock:
            stored = manager.doc["episodes"][attempt]
            stored.pop("plan", None)
            stored.pop("diagnostic_plan", None)
            stored.pop("metrics", None)
            stored.pop("dataset_episode_index", None)
            stored.pop("edited", None)
            stored.pop("edit_history", None)
            stored.update(
                start_s=start_s,
                end_s=end_s,
                duration_s=origin_doc.get("duration_s"),
                frame_count=origin_doc.get("frame_count"),
                trim_end_s=origin_doc.get("trim_end_s", 0.0),
                quality=quality,
                status="rejected" if metadata.get("status") == "aborted" else ("accepted" if restored_status == "converted" else restored_status),
                reason=origin_doc.get("reason") if metadata.get("status") == "aborted" or restored_status == "rejected" else None,
            )
            manager._save()

    editor_state = get_editor_state(manager, attempt)
    return {"status": "reset", "attempt": attempt, "editor": editor_state, "session": manager.status()}
