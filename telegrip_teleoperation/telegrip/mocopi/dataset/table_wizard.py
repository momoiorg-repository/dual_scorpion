"""Interactive data entry and reusable prechecks for table calibration."""

from pathlib import Path

import numpy as np
import yaml

from . import gripper_bundle as bundle, table_calibration as table, with_camera_cad as cad
from .gripper_calibration import PivotConsensusError, compensate_spine
from .session import Session
from .table_visualization import alignment_plot, cad_plot, preview_plot


def cad_guide(config, directory, *, side, closed, support, view_mapping=None):
    provenance = None
    if closed is None:
        closed, _, provenance = cad.view_gripper_endpoints(config, side, view_mapping)
    report, parts = cad.cad_contact(config, side, closed, detailed_visual=True)
    if provenance:
        report["nominal_gripper_endpoints"] = provenance
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    cad_plot(directory / f"{side}-contact.png", report, parts, support=support)
    alignment_plot(directory / f"{side}-alignment.png", report, parts)
    bundle.write_new_json(directory / f"{side}-contact.json", report)
    return report


def pivot_preview(
    config,
    fit,
    validation,
    side,
    threshold,
    fit_crop=None,
    validation_crop=None,
    *,
    output,
    pivot_mode="strict",
):
    first = Session(fit)
    epoch, evidence = bundle.world_context(first), first.meta["source"]
    if pivot_mode == "mocopi":
        a, ai, a_spine = table._samples_with_spine(Path.cwd(), fit, side, config, epoch, evidence, fit_crop)
        b, bi, b_spine = table._samples_with_spine(
            Path.cwd(), validation, side, config, epoch, evidence, validation_crop
        )
    else:
        a, ai = table._samples(Path.cwd(), fit, side, config, epoch, evidence, fit_crop)
        b, bi = table._samples(Path.cwd(), validation, side, config, epoch, evidence, validation_crop)
        a_spine = b_spine = None
    if ai["sha256"] == bi["sha256"]:
        raise ValueError("Record the sweep again for independent validation")
    directory = Path(output)
    directory.mkdir(parents=True, exist_ok=False)
    identity = cad.require_model(config)
    try:
        result = table.fit_contact(
            a, b, threshold, mode=pivot_mode, fit_spine=a_spine, check_spine=b_spine
        )
    except ValueError as exc:
        report = {"status": "failed", "reason": str(exc), "model": identity, "pivot_mode": pivot_mode}
        if isinstance(exc, PivotConsensusError):
            info = exc.diagnostics
            if info["well_conditioned_fit"]:
                percent = 100 * info["fit_inliers"] / info["fit_samples"]
                reason = (
                    f"1本目の推定手首から計算した接触点は、同じ支点の周り "
                    f"{info['inlier_threshold_m'] * 1000:g} mm に {percent:.1f}% のフレームしか収まりませんでした。"
                    f"{info['fit_samples']}フレーム中 {info['required_fit_inliers']} 以上が必要です。"
                )
            else:
                reason = "1本目の回転の広がりが小さく、支点を安定して求められませんでした。"
            report.update(
                reason=reason + f" 2方向目の回転の広がりは1本目 {info['fit_second_axis_deg']:.1f}°、"
                f"2本目 {info['validation_second_axis_deg']:.1f}°（基準 {info['min_second_axis_deg']:g}°以上）です。",
                diagnostics=info,
            )
        bundle.write_new_json(directory / "pivot.json", report)
        if isinstance(exc, PivotConsensusError):
            raise ValueError(report["reason"]) from exc
        raise
    report = {
        **result,
        "model": identity,
        "status": "contact_only",
        "side": side,
        "offset_mm": (np.asarray(result["offset_m"]) * 1000).tolist(),
    }
    plot_a = compensate_spine(a, a_spine) if pivot_mode == "mocopi" else a
    plot_b = compensate_spine(b, b_spine) if pivot_mode == "mocopi" else b
    preview_plot(directory / "pivot.png", side, result, plot_a, plot_b, ai, bi)
    bundle.write_new_json(directory / "pivot.json", report)
    return report


def _ask(label):
    try:
        return input(label).strip()
    except EOFError as exc:
        raise ValueError("Table wizard input ended; use an interactive terminal") from exc


def _numbers(label, count, default=None):
    raw = _ask(label)
    if not raw and default is not None:
        return default
    result = [float(value) for value in raw.replace(",", " ").split()]
    if len(result) != count or not np.isfinite(result).all():
        raise ValueError(f"Enter {count} finite numbers separated by spaces")
    return result if count != 1 else result[0]


def _rows(label, default, minimum, callback):
    count = _numbers(f"{label} の件数 [{default}] > ", 1, default)
    if int(count) != count or not minimum <= count <= 30:
        raise ValueError(f"Enter an integer between {minimum} and 30")
    return [callback(index + 1) for index in range(int(count))]


def _xyz_mm(label):
    return (np.asarray(_numbers(f"{label} を Base の X Y Z [mm] で入力 > ", 3)) / 1000).tolist()


def _angles():
    path = _ask("既存の実測 gripper 対応表 JSON/YAML のパス（空なら対話入力） > ")
    if path:
        return yaml.safe_load(Path(path).expanduser().read_text())
    print("実測した開閉端と検証値を入力します。物理角の基準は左右で個別に記録してください。")

    def pair(i):
        return _numbers(f"{i}. 生カウント 物理角[deg] Robot CAD角[deg] > ", 3)

    fit = _rows("角度フィット", 2, 2, pair)
    validation = _rows("角度独立検証", 2, 2, pair)
    motor = Path(_ask("既存 HumanGripper モーター校正 JSON のパス > ")).expanduser()
    return angle_recipe(
        fit,
        validation,
        motor,
        _ask("物理角・CAD対応値の測定根拠 > "),
        _numbers("実測した安全な Robot CAD角の下限 上限 [deg] > ", 2),
        _numbers("事前に定めた開閉角の独立誤差上限 [deg] > ", 1),
    )


def angle_recipe(fit, validation, motor, basis, limits, maximum_error):
    return {
        "human_calibration_sha256": bundle.digest(motor),
        "measurement_basis": basis,
        "human_count_to_angle_deg": [record[:2] for record in sorted(fit)],
        "angle_to_robot_joint_deg": [[record[1], record[2]] for record in sorted(fit, key=lambda r: r[1])],
        "safe_robot_joint_deg": limits,
        "validation": validation,
        "validation_max_deg": maximum_error,
    }


def wizard(config, args):
    root = Path(args.work_dir).resolve()
    root.mkdir(parents=True, exist_ok=False)
    model = cad.require_model(config)
    print(f"With Camera · {model['mjcf']['path']} · {model['mjcf']['sha256']}")
    side = args.side or _ask("装着側 [left/right] > ")
    if side not in ("left", "right"):
        raise ValueError("Choose left or right")
    print(
        "スマホで標準校正を行い mocopi-track mount-check と mocopi-track mocopi-check --duration 10 で確認します。"
    )
    print("同じ手首ベルト位置と握り方を維持し、Mocopi Reset 後は別の参照 ID を使います。")
    mount, sensor = _ask("手首マウント ID > "), _ask("Mocopi センサー ID > ")
    closed = args.closed_cad_deg
    view_mapping = str(Path(args.view_mapping).expanduser().resolve()) if args.view_mapping else None
    encoder_fit = {}
    if closed is None:
        motor_path = (
            str(Path(args.motor_calibration).expanduser().resolve()) if args.motor_calibration else None
        )
        table.encoder_gripper(config, side, motor_path, view_mapping)
        encoder_fit = {"encoder_endpoints": {"motor_calibration": motor_path, "view_mapping": view_mapping}}
        print("モーター校正とWith Camera設定から開閉量を換算します。")
    quality = {
        "max_contact_m": _numbers("接触点の許容誤差 [mm] [5] > ", 1, 5) / 1000,
        "max_registration_m": _numbers("独立 Base 点の許容誤差 [mm] [5] > ", 1, 5) / 1000,
        "max_orientation_deg": _numbers("独立姿勢の許容誤差 [deg] [3] > ", 1, 3),
    }
    report = cad_guide(
        config, root / "cad", side=side, closed=closed, support=args.support, view_mapping=view_mapping
    )
    print(f"図を開き、固定指外側の先端角を探してください · {root / 'cad' / (side + '-contact.png')}")
    print(
        "机の縁にテープ印を付け、図のように本体を縁の外へ出します。顎を閉じたまま左右・前後・斜めへ傾けます。"
    )
    evidence_note = _ask("現物で一致を確認できた角と根拠を記録 > ")
    if not evidence_note:
        raise ValueError(
            "Cannot calibrate unless the corresponding rigid corner can be identified on the hardware"
        )
    if args.record_pivot:
        from .capture import capture_session

        ref = _ask("現在の Mocopi 参照 ID > ")
        for name in ("fit", "validation"):
            _ask(f"{name} · 図の姿勢で印に角を合わせてから Enter > ")
            capture_session(
                config, root / name, args.duration, f"table-pivot-{side}-{name}", reference_id=ref
            )
        fit, check = root / "fit", root / "validation"
    else:
        fit, check = (
            Path(_ask(f"{label} の raw セッションフォルダー > ")).expanduser().resolve()
            for label in ("Pivot fit", "独立 Pivot")
        )
    pose_session = Session(fit)
    epoch, evidence = bundle.world_context(pose_session), pose_session.meta["source"]
    print(f"Mocopi {len(pose_session.motion)}サンプル · 参照ID {epoch['reference_id']}")
    fit_crop = _numbers("fit の有効な開始 終了 [timestamp_s]（空なら全区間） > ", 2, [])
    check_crop = _numbers("独立テイクの有効な開始 終了 [timestamp_s]（空なら全区間） > ", 2, [])
    preview = pivot_preview(
        config,
        fit,
        check,
        side,
        quality["max_contact_m"],
        fit_crop or None,
        check_crop or None,
        output=root / "pivot-preview",
    )
    rmse = 1000 * preview["fit"]["fixed_point_error_m"]["rmse"]
    err = preview["validation"]["pivot"]["fixed_point_error_m"]
    print(
        f"接触 Pivot 合格 · XYZ {np.round(preview['offset_mm'], 2)} mm · RMSE {rmse:.2f} mm · "
        f"独立 P95 {err['p95'] * 1000:.2f} mm · 最大 {err['max'] * 1000:.2f} mm · "
        f"再現性 {preview['repeatability_m'] * 1000:.2f} mm · rank {preview['rank']} · "
        f"軸の広がり {np.round(np.rad2deg(preview['orientation_spread_rad']), 2)} deg"
    )
    print(f"CAD TCP → 接触点 {np.round(np.asarray(report['tcp_to_contact_m']) * 1000, 2)} mm")
    print("テープで机の +X（縁から内向き）、+Y（縁に沿い +Z が上を向く方向）を記録します。")
    marks = {name: _xyz_mm(name) for name in ("origin", "x_inward", "y_along")}
    table.table_axes(marks)
    print("既存の capture で位置合わせ・姿勢合わせを記録し、各静止区間の中央時刻を記入します。")
    measure = Path(_ask("位置と姿勢の fit セッション > ")).expanduser().resolve()
    validation = Path(_ask("位置と姿勢の独立検証セッション > ")).expanduser().resolve()
    if bundle.digest(measure / "mocopi.jsonl") == bundle.digest(validation / "mocopi.jsonl"):
        raise ValueError("Use a separate capture to validate table marks and alignments")

    def position(i, source):
        return {
            "side": side,
            "session": str(source),
            "timestamp_s": _numbers(f"{i}. 接触時刻 [s] > ", 1),
            "robot_point_m": _xyz_mm("同じ接触点"),
        }

    def orientation(i, source):
        time_s = _numbers(f"{i}. 静止した姿勢時刻 [s] > ", 1)
        axes = _ask("面基準軸のうち机 +X と +Z を向くもの（例 +y -x） > ").split()
        table.tcp_rotation(np.eye(3), axes)
        return {"session": str(source), "timestamp_s": time_s, "alignment_axes_along_table_xz": axes}

    registration = {
        key: _rows(label, count, minimum, lambda i, source=source: position(i, source))
        for key, label, count, minimum, source in (
            ("fit", "登録", 6, 3, measure),
            ("validation", "未使用点", 3, 2, validation),
        )
    }
    poses = {
        key: _rows(label, count, count, lambda i, source=source: orientation(i, source))
        for key, label, count, source in (
            ("fit", "姿勢フィット", 3, measure),
            ("validation", "独立姿勢", 2, validation),
        )
    }
    if closed is not None:
        encoder_fit = {
            "human_closed_count": _numbers("閉状態の HumanGripper 生カウント > ", 1),
            "gripper": _angles(),
            "robot_closed_cad_deg": closed,
        }
    recipe = {
        "method": table.METHOD,
        "world": epoch,
        "evidence": evidence,
        **quality,
        "observation_session": str(measure),
        "table_marks_base_m": marks,
        "registration": registration,
        "sides": {
            side: {
                "sensor_id": sensor,
                "mount_id": mount,
                "physical_contact_evidence": evidence_note,
                "pivot_fit": str(fit),
                "pivot_validation": str(check),
                "orientation": poses,
                **encoder_fit,
                "pivot_fit_crop_s": fit_crop or None,
                "pivot_validation_crop_s": check_crop or None,
                "support": args.support,
            }
        },
    }
    path = root / "table-recipe.json"
    bundle.write_new_json(path, recipe)
    return bundle.build_calibration(config, path, root / "calibration.json", report_dir=root / "diagnostics")
