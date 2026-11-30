"""CLI wiring for calibrated HumanGripper datasets."""

import csv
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
        if name == "human-gripper-build":
            run.add_argument("--output", required=True)
            run.add_argument("--repo-id", required=True)
            run.add_argument("--ik-mode", choices=pipeline.IK_MODES, default="hand-6dof")
    playback = sub.add_parser("human-gripper-replay-sim", help="Reproduce a saved 16-DoF plan in MuJoCo")
    playback.add_argument("--plan", required=True)
    playback.add_argument("--gui", action="store_true")
    hardware = sub.add_parser(
        "human-gripper-preflight", help="Check a prospective real replay offline without connecting"
    )
    for option in ("plan", "calibration", "mapping", "robot-id", "gripper-limits", "output"):
        hardware.add_argument(f"--{option}", required=True)
    hardware.add_argument("--calibration-dir")
    hardware.add_argument("--max-arm-speed-deg-s", type=float, required=True)
    hardware.add_argument("--max-gripper-speed-percent-s", type=float, required=True)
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
        return bundle.build_calibration(config, args.recipe, args.output)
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
        )
    if command == "human-gripper-replay-sim":
        return pipeline.replay(config, pipeline.load_plan(args.plan, config), gui=args.gui)
    if command == "human-gripper-evaluate-trials":
        result = evaluate_trials(args.trials)
    else:
        result = pipeline.preflight(
            config,
            pipeline.load_plan(args.plan, config),
            bundle.load_calibration(args.calibration, config),
            args.mapping,
            args.robot_id,
            args.calibration_dir,
            args.gripper_limits,
            speed_deg_s=args.max_arm_speed_deg_s,
            gripper_speed_s=args.max_gripper_speed_percent_s,
        )
    bundle.write_new_json(args.output, result)
    return result
