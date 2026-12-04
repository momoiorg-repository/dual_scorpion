"""CLI wiring for calibrated HumanGripper datasets."""

import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from . import gripper_bundle as bundle, gripper_pipeline as pipeline
from .gripper_calibration import BONES, errors, fit_pivot
from .session import Session


def add_commands(sub):
    calibration = sub.add_parser(
        "human-gripper-calibrate", help="Fit and validate TCP, orientation, world and angle mapping"
    )
    calibration.add_argument("--recipe", required=True)
    calibration.add_argument("--output", required=True)
    calibration.add_argument("--report-dir", help="New directory for With Camera table diagnostics")
    guide = sub.add_parser("human-gripper-table-cad", help="Find and visualize the fixed With Camera contact")
    wizard = sub.add_parser(
        "human-gripper-table-wizard", help="Guide tabletop calibration without a new fixture"
    )
    for entry in (guide, wizard):
        entry.add_argument("--side", choices=tuple(BONES), required=entry is guide)
        entry.add_argument("--closed-cad-deg", type=float, help="Manual override for the saved CAD endpoint")
        entry.add_argument("--view-mapping", help="With Camera mapping YAML with display gripper endpoints")
        entry.add_argument("--support", choices=("edge", "plane"), default="edge")
    guide.add_argument("--output", required=True)
    wizard.add_argument("--work-dir", required=True)
    wizard.add_argument(
        "--record-pivot", action="store_true", help="Prompt before recording Mocopi and camera"
    )
    wizard.add_argument("--duration", type=float, default=25)
    wizard.add_argument("--motor-calibration", help="HumanGripper motor calibration JSON")
    table_pivot = sub.add_parser("human-gripper-table-pivot", help="Fit and plot a contact-only pivot")
    for option in ("fit", "validation", "output"):
        table_pivot.add_argument(f"--{option}", required=True)
    table_pivot.add_argument("--side", choices=tuple(BONES), required=True)
    table_pivot.add_argument("--max-contact-mm", type=float, default=None)
    table_pivot.add_argument("--pivot-mode", choices=("strict", "mocopi"), default="strict")
    table_pivot.add_argument("--fit-crop-s", type=float, nargs=2)
    table_pivot.add_argument("--validation-crop-s", type=float, nargs=2)
    pivot = sub.add_parser(
        "human-gripper-pivot", help="Fit an offset from separate calibration and validation recordings"
    )
    pivot.add_argument("--fit", required=True)
    pivot.add_argument("--validation", required=True)
    pivot.add_argument("--side", choices=tuple(BONES), required=True)
    pivot.add_argument("--cad-offset", nargs=3, type=float)
    pivot.add_argument("--output", required=True)
    verify = sub.add_parser(
        "human-gripper-check-calibration", help="Verify calibration and current model identity"
    )
    verify.add_argument("--calibration", required=True)
    pose = sub.add_parser(
        "human-gripper-pose-at", help="Extract synchronized wrist pose for a fixture measurement"
    )
    pose.add_argument("--input", required=True)
    pose.add_argument("--time-s", type=float, required=True)
    pose.add_argument("--side", choices=tuple(BONES), required=True)
    for name in ("human-gripper-build", "human-gripper-compare-ik"):
        run = sub.add_parser(name, help="Generate an absolute TCP plan and compare or export it")
        for option in ("input", "calibration", "report-dir", "reference-check"):
            run.add_argument(f"--{option}", required=True)
        run.add_argument("--fps", type=int, default=30)
        run.add_argument("--max-sync-s", type=float, default=0.06)
        run.add_argument("--start-s", type=float)
        run.add_argument("--end-s", type=float)
        run.add_argument("--obstacles")
        run.add_argument(
            "--phases", help="JSON/YAML with pre_grasp/grasp/lift/place raw timestamp_s intervals"
        )
        run.add_argument("--side", choices=tuple(BONES), help="Fit one arm and keep the other parked")
        run.add_argument("--park-deg", type=float, nargs=8, metavar="DEG")
        run.add_argument(
            "--strict-sync",
            action="store_true",
            default=None,
            help="Require cadence and offset checks at any FPS (automatic at 30 Hz)",
        )
        if name == "human-gripper-build":
            run.add_argument("--output", required=True)
            run.add_argument("--repo-id", required=True)
            run.add_argument(
                "--ik-mode", choices=(*pipeline.IK_MODES, pipeline.COLLISION_IK), default="hand-6dof"
            )
    for name, variables, description in (
        ("human-gripper-audit-contacts", ("archive", "output"), "Recompute and visualize archived contacts"),
        (
            "human-gripper-evaluate-rigidity",
            ("calibration", "measurements", "output"),
            "Compare wrist-to-TCP offsets across independent fixture conditions",
        ),
        (
            "human-gripper-simulate-cube",
            ("plan", "scene", "output"),
            "Evaluate dynamic grasp, lift and placement",
        ),
    ):
        command = sub.add_parser(name, help=description)
        for option in variables:
            command.add_argument(f"--{option}", required=True)
    sync = sub.add_parser(
        "human-gripper-sync-report", help="Audit synchronization on a target timestamp grid"
    )
    sync.add_argument("--input", required=True)
    sync.add_argument("--output", required=True)
    sync.add_argument("--fps", type=int, default=30)
    sync.add_argument("--start-s", type=float)
    sync.add_argument("--end-s", type=float)
    sync.add_argument("--max-sync-s", type=float, default=0.06)
    playback = sub.add_parser("human-gripper-replay-sim", help="Reproduce a saved 16-DoF plan in MuJoCo")
    playback.add_argument("--plan", required=True)
    playback.add_argument("--gui", action="store_true")
    hardware = sub.add_parser(
        "human-gripper-preflight", help="Check a prospective real replay offline without connecting"
    )
    live = sub.add_parser(
        "human-gripper-replay-real", help="Replay a reviewed 16-channel dataset on hardware"
    )
    for entry in (hardware, live):
        for option in ("plan", "calibration", "mapping", "robot-id", "gripper-limits", "output"):
            entry.add_argument(f"--{option}", required=True)
        entry.add_argument("--calibration-dir")
        entry.add_argument("--max-arm-speed-deg-s", type=float, required=True)
        entry.add_argument("--max-gripper-speed-percent-s", type=float, required=True)
        entry.add_argument("--dataset", required=entry is live)
        entry.add_argument("--cube-report")
        entry.add_argument(
            "--rigidity-report", help="Independent Base contact validation for table calibration"
        )
        entry.add_argument("--speed-factor", type=float, default=None, required=entry is live)
    for option in ("left-port", "right-port", "reviewed-preflight", "confirm-robot"):
        live.add_argument(f"--{option}", required=True)
    live.add_argument("--execute", action="store_true")
    live.add_argument("--control-hz", type=int, required=True)
    evaluation = sub.add_parser(
        "human-gripper-evaluate-trials", help="Summarize measured pick-and-place trial records"
    )
    evaluation.add_argument("--trials", required=True)
    evaluation.add_argument("--output", required=True)


def evaluate_trials(path):
    results = {}
    boolean = {"true": True, "false": False}
    unique = set()
    with Path(path).open(newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            condition, trial = row["condition"], row["trial_id"]
            if not condition.strip() or not trial.strip() or trial in unique:
                raise ValueError("Trial IDs must be nonempty and unique across conditions")
            unique.add(trial)
            grasp, lift, place = (
                boolean[row[name].lower()] for name in ("grasp_success", "lift_success", "place_success")
            )
            if place > lift or lift > grasp:
                raise ValueError("Place requires lift and lift requires grasp")
            group = results.setdefault(condition, [])
            group.append((row, grasp, lift, place))
    summaries = {}
    for condition, rows in results.items():
        size = len(rows)
        summary = {
            "trials": size,
            "failures": dict(
                Counter((row["failure_mode"] or "unspecified") for row, _, _, placed in rows if not placed)
            ),
        }
        for index, name in enumerate(("grasp", "lift", "pick_and_place"), 1):
            count = sum(row[index] for row in rows)
            summary[name] = {"successes": count, "rate": count / size}
        for key in ("placement_error_m", "tcp_trajectory_rmse_m"):
            values = [float(row[key]) for row, *_ in rows if row[key].strip()]
            if values and (not np.isfinite(values).all() or min(values) < 0):
                raise ValueError(f"Invalid measurement for {key}")
            summary[key] = errors(values) if values else None
        summaries[condition] = summary
    return {"status": "measured_trials" if summaries else "unmeasured", "conditions": summaries}


def dispatch(args, config):
    command = args.command
    if command == "human-gripper-calibrate":
        return bundle.build_calibration(config, args.recipe, args.output, report_dir=args.report_dir)
    if command.startswith("human-gripper-table-"):
        from . import table_wizard

        if command == "human-gripper-table-wizard":
            return table_wizard.wizard(config, args)
        if command == "human-gripper-table-cad":
            return table_wizard.cad_guide(
                config,
                args.output,
                side=args.side,
                closed=args.closed_cad_deg,
                support=args.support,
                view_mapping=args.view_mapping,
            )
        from .gripper_calibration import MOCOPI_PIVOT_CONTACT_M, TABLE_PIVOT_CONTACT_M

        default_contact = (
            MOCOPI_PIVOT_CONTACT_M if args.pivot_mode == "mocopi" else TABLE_PIVOT_CONTACT_M
        )
        return table_wizard.pivot_preview(
            config,
            args.fit,
            args.validation,
            args.side,
            default_contact if args.max_contact_mm is None else args.max_contact_mm / 1000,
            args.fit_crop_s,
            args.validation_crop_s,
            output=args.output,
            pivot_mode=args.pivot_mode,
        )
    if command == "human-gripper-check-calibration":
        return bundle.load_calibration(args.calibration, config)
    if command == "human-gripper-pose-at":
        session = Session(args.input)
        bundle.check_sequence(session.motion)
        bones, _ = bundle.world_bones_at(
            session, args.time_s, config["tracking"]["max_pair_dt_s"], [BONES[args.side]]
        )
        return {
            "world": bundle.world_context(session),
            "source_pose": bones[BONES[args.side]].tolist(),
            "mocopi_sha256": bundle.digest(session.root / "mocopi.jsonl"),
        }
    if command == "human-gripper-pivot":
        session = Session(args.fit)
        context = bundle.world_context(session)
        evidence = session.meta["source"]
        a, fit = bundle._pivot_record(args.fit, args.side, context, evidence, config)
        b, validation = bundle._pivot_record(args.validation, args.side, context, evidence, config)
        if fit["sha256"] == validation["sha256"]:
            raise ValueError("Calibration and validation recordings must be independent")
        result = fit_pivot(a, b, cad_offset=args.cad_offset)
        bundle.write_new_json(args.output, result)
        return result
    if command in ("human-gripper-build", "human-gripper-compare-ik"):
        return pipeline.run(
            config,
            args.input,
            args.calibration,
            args.report_dir,
            fps=args.fps,
            gap=args.max_sync_s,
            reference=args.reference_check,
            start=args.start_s,
            end=args.end_s,
            obstacles=args.obstacles,
            mode=getattr(args, "ik_mode", "hand-6dof"),
            output=getattr(args, "output", None),
            repo_id=getattr(args, "repo_id", None),
            compare=command == "human-gripper-compare-ik",
            side=args.side,
            park=args.park_deg,
            strict_sync=args.strict_sync,
            phases_path=args.phases,
        )
    if command == "human-gripper-audit-contacts":
        from .contact_audit import audit

        return audit(config, args.archive, args.output)
    if command == "human-gripper-simulate-cube":
        from .cube_trial import simulate

        return simulate(config, pipeline.load_plan(args.plan, config), args.scene, args.output)
    if command == "human-gripper-sync-report":
        from .gripper_quality import sync_report

        result = sync_report(
            Session(args.input), args.fps, args.start_s, args.end_s, max_gap_s=args.max_sync_s
        )
        bundle.write_new_json(args.output, result)
        return result
    if command == "human-gripper-evaluate-rigidity":
        from .gripper_quality import rigid_check

        result = rigid_check(config, bundle.load_calibration(args.calibration, config), args.measurements)
        bundle.write_new_json(args.output, result)
        return result
    if command == "human-gripper-replay-sim":
        return pipeline.replay(config, pipeline.load_plan(args.plan, config), gui=args.gui)
    if command == "human-gripper-evaluate-trials":
        result = evaluate_trials(args.trials)
    elif args.dataset:
        from . import gripper_hardware

        live = command == "human-gripper-replay-real"
        if live and (not args.execute or args.confirm_robot != args.robot_id):
            raise ValueError("Hardware replay requires --execute and --confirm-robot equal to --robot-id")
        plan = pipeline.load_plan(args.plan, config)
        calibration = bundle.load_calibration(args.calibration, config)
        result = gripper_hardware.prepare(
            config,
            plan,
            calibration,
            args.dataset,
            args.mapping,
            args.robot_id,
            args.calibration_dir,
            args.gripper_limits,
            speed_deg_s=args.max_arm_speed_deg_s,
            gripper_speed_s=args.max_gripper_speed_percent_s,
            cube_report=args.cube_report,
            speed_factor=args.speed_factor if args.speed_factor is not None else 1.0,
            rigidity_report=args.rigidity_report,
        )
        if live:
            path = Path(args.output)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8") as log:
                try:
                    result = gripper_hardware.execute(
                        config,
                        plan,
                        result,
                        args.reviewed_preflight,
                        args.mapping,
                        args.gripper_limits,
                        args.robot_id,
                        args.calibration_dir,
                        args.left_port,
                        args.right_port,
                        speed_factor=args.speed_factor,
                        control_hz=args.control_hz,
                    )
                except (ValueError, RuntimeError, OSError) as exc:
                    result = {"status": "rejected", "reason": str(exc)}
                json.dump(result, log, indent=2, allow_nan=False)
            if result["status"] != "completed":
                raise RuntimeError(f"Replay {result['status']}. Details: {path}")
            return result
    else:
        calibration = bundle.load_calibration(args.calibration, config)
        if calibration.get("method") == "with_camera_table":
            raise ValueError("Table preflight requires --dataset and --rigidity-report")
        result = pipeline.preflight(
            config,
            pipeline.load_plan(args.plan, config),
            calibration,
            args.mapping,
            args.robot_id,
            args.calibration_dir,
            args.gripper_limits,
            speed_deg_s=args.max_arm_speed_deg_s,
            gripper_speed_s=args.max_gripper_speed_percent_s,
            speed_factor=args.speed_factor if args.speed_factor is not None else 1.0,
        )
    bundle.write_new_json(args.output, result)
    return result
