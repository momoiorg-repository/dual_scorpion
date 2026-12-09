"""Command-line tools for human demonstration recording and conversion."""

import argparse
import json
import logging
from pathlib import Path

from ..config import camera_device, load_config
from .capture import capture_session


def parser():
    result = argparse.ArgumentParser(description="mocopi + head-camera demonstration datasets")
    result.add_argument("--config", default="config/mocopi/tracking.yaml")
    sub = result.add_subparsers(dest="command", required=True)
    record = sub.add_parser("record", help="Record or resume a managed multi-episode session")
    record.add_argument("--settings", required=True, help="RecordingSettings JSON")
    record.add_argument("--session", required=True, help="Persistent raw recording directory")
    record.add_argument("--output", required=True, help="Final LeRobot dataset directory")
    record.add_argument("--export-only", action="store_true", help="Export accepted episodes without capture")
    capture = sub.add_parser(
        "capture", help="Record raw camera and mocopi streams; no IK or robot connection"
    )
    capture.add_argument("--output", required=True, help="New local session folder")
    capture.add_argument(
        "--duration",
        type=float,
        default=30,
        help="Maximum recording seconds; press q to finish the usable task early",
    )
    capture.add_argument(
        "--trim-end",
        type=float,
        default=0,
        help="Exclude this tail from a timed capture; after q, archive this much extra footage outside the usable window",
    )
    capture.add_argument("--task", required=True, help="Description of the demonstrated task")
    capture.add_argument("--camera", type=camera_device, help="Camera index or device path")
    capture.add_argument("--fake", action="store_true", help="Use visibly synthetic camera and motion")
    capture.add_argument("--head-source", choices=["mocopi", "slam"], default="mocopi")
    capture.add_argument("--image-port", type=int, default=12354, help="Local rectified image stream port")
    capture.add_argument("--reference-id", help="Identifier for this mocopi coordinate/calibration epoch")
    capture.add_argument(
        "--human-gripper", help="YAML for standalone encoder ports and optional wrist cameras"
    )
    convert = sub.add_parser("convert", help="Create a local LeRobot v3 dataset")
    convert.add_argument(
        "--input", action="append", required=True, help="Raw session folder; repeat for each"
    )
    convert.add_argument("--output", required=True, help="New local dataset folder")
    convert.add_argument("--repo-id", required=True, help="Local LeRobot repo id, e.g. local/mocopi-demo")
    convert.add_argument("--fps", type=int, default=30)
    convert.add_argument("--max-sync-s", type=float, default=0.08)
    convert.add_argument("--allow-mixed-sources", action="store_true")
    convert.add_argument("--allow-unverified-reference", action="store_true")
    evaluate = sub.add_parser("evaluate", help="Quantify raw recording quality and wrist movement")
    evaluate.add_argument("--input", required=True, help="Raw session folder")
    evaluate.add_argument("--output", help="Optional JSON report")
    evaluate.add_argument("--fps", type=int, default=30)
    evaluate.add_argument("--max-sync-s", type=float, default=0.08)
    evaluate.add_argument("--workspace", help="Optional YAML with left/right min_m and max_m")
    metrics = sub.add_parser("metrics-csv", help="Combine saved evaluation reports into one comparison CSV")
    metrics.add_argument("--input", action="append", required=True, help="Saved JSON report; repeat for each")
    metrics.add_argument("--output", required=True, help="New CSV file to write")
    plot = sub.add_parser("metrics-plot", help="Render selected report metrics as a dependency-free SVG")
    plot.add_argument("--input", action="append", required=True, help="Saved JSON report; repeat for each")
    plot.add_argument(
        "--metric",
        action="append",
        required=True,
        help="Flattened report metric, e.g. tracking.left.position_m.max; repeat for each",
    )
    plot.add_argument("--output", required=True, help="New SVG file to write")
    verify = sub.add_parser("verify", help="Read a finalized dataset and check structure and semantics")
    verify.add_argument("--dataset", required=True, help="Finalized mocopi dataset folder")
    verify.add_argument("--sample-frames", type=int, default=8, help="Sampled frames per episode (1..200)")
    verify.add_argument("--output", help="Optional JSON report")
    rerun = sub.add_parser("rerun", help="Open video, poses, actions, and timing in Rerun")
    rerun.add_argument("--dataset", required=True, help="Finalized human mocopi dataset folder")
    rerun.add_argument("--episode", type=int, help="Episode to view; omit to view all episodes")
    rerun.add_argument("--selection", help="Optional selection JSON to highlight included frames")
    rerun.add_argument("--save", help="Write a new Rerun .rrd recording")
    rerun.add_argument("--no-spawn", action="store_true", help="Do not launch the Rerun viewer")
    rerun.add_argument("--max-frames", type=int, default=0, help="Limit logged frames; zero means all")
    select = sub.add_parser("select", help="Create keep ranges from episode-local frame numbers")
    select.add_argument("--dataset", required=True, help="Finalized human mocopi dataset folder")
    select.add_argument(
        "--range",
        action="append",
        required=True,
        metavar="EPISODE:START:END",
        help="Half-open local frame range (END is exclusive); repeat for multiple ranges",
    )
    select.add_argument("--output", required=True, help="New selection JSON to write")
    apply_edit = sub.add_parser("apply-edit", help="Create a new dataset from a saved selection JSON")
    apply_edit.add_argument("--selection", required=True, help="Selection JSON created by select")
    apply_edit.add_argument("--output", required=True, help="New local edited dataset folder")
    apply_edit.add_argument("--repo-id", required=True, help="Local repo id, e.g. local/mocopi-edited")
    replay = sub.add_parser("replay-sim", help="Replay an episode in MuJoCo and quantify tracking")
    replay.add_argument("--dataset", required=True)
    replay.add_argument("--episode", type=int, default=0)
    replay.add_argument(
        "--ik-mode",
        choices=["default", "position-only", "hand-6dof", "hand-6dof-upper-arm"],
        default="default",
    )
    replay.add_argument(
        "--arm-posture",
        choices=["upper-arm", "hand-only"],
        help="Legacy posture selector; incompatible combinations with --ik-mode are rejected",
    )
    replay.add_argument("--orientation-tolerance-deg", type=float)
    replay.add_argument("--headless", action="store_true")
    replay.add_argument("--fast", action="store_true", help="Do not wait for recorded frame times")
    replay.add_argument("--slowdown", type=int, default=1, help="Hold each frame for 1..10 simulation ticks")
    replay.add_argument(
        "--preview-max-step-deg",
        type=float,
        help="Simulation-only IK catch-up per source frame; hardware limits are unchanged",
    )
    replay.add_argument("--no-camera", action="store_true", help="Do not open the recorded camera window")
    replay.add_argument("--left-urdf", help="Override the left-arm URDF for this replay")
    replay.add_argument("--right-urdf", help="Override the right-arm URDF for this replay")
    replay.add_argument("--visual-urdf", help="Optional compatible assembly URDF for CAD visuals")
    replay.add_argument("--sim-model", choices=["full", "legacy"], help="Full native CAD or legacy arm URDFs")
    replay.add_argument("--mujoco-model", help="Override the full MuJoCo XML model path")
    replay.add_argument(
        "--start-pose",
        choices=["work", "backwards", "neutral", "config"],
        help="Override the configured initial robot pose for this plan",
    )
    replay.add_argument(
        "--obstacles",
        help="Optional YAML with operator-declared box obstacles for the full model",
    )
    replay.add_argument("--plan", help="Write a new robot joint plan JSON")
    replay.add_argument("--report", help="Write a new simulation metrics JSON")
    joints = sub.add_parser(
        "convert-joints", help="Create a separate dataset of simulated joint trajectories"
    )
    joints.add_argument("--dataset", required=True, help="Source human mocopi LeRobot dataset")
    joints.add_argument("--plan", action="append", required=True, help="Plan for a source episode; repeat")
    joints.add_argument("--output", required=True, help="New local dataset folder")
    joints.add_argument("--repo-id", required=True)
    joints.add_argument("--left-urdf", help="Left-arm URDF used by the plans")
    joints.add_argument("--right-urdf", help="Right-arm URDF used by the plans")
    joints.add_argument("--mujoco-model", help="Full MuJoCo XML used by the plans")
    joints.add_argument("--max-sim-error-m", type=float, default=0.025)
    joints.add_argument("--max-sim-orientation-error-deg", type=float)
    build_robot = sub.add_parser(
        "build-robot",
        help="Run retargeting, Full-model IK, MuJoCo validation, and robot dataset export",
    )
    build_robot.add_argument("--dataset", required=True, help="Source human mocopi dataset")
    build_robot.add_argument(
        "--episode",
        action="append",
        type=int,
        help="Episode to convert; repeat for multiple episodes; omit for all",
    )
    build_robot.add_argument("--output", required=True, help="New robot dataset folder")
    build_robot.add_argument("--repo-id", required=True, help="Local robot dataset repo id")
    build_robot.add_argument("--plan-dir", help="New folder for generated plan JSON files")
    build_robot.add_argument("--report-dir", help="New folder for generated validation reports")
    build_robot.add_argument("--preview-max-step-deg", type=float)
    build_robot.add_argument(
        "--ik-mode",
        choices=["default", "position-only", "hand-6dof", "hand-6dof-upper-arm"],
        default="default",
    )
    build_robot.add_argument("--arm-posture", choices=["upper-arm", "hand-only"])
    build_robot.add_argument("--orientation-tolerance-deg", type=float)
    build_robot.add_argument("--slowdown", type=int, default=1)
    build_robot.add_argument("--max-sim-error-m", type=float, default=0.025)
    build_robot.add_argument("--max-sim-orientation-error-deg", type=float)
    compare_ik = sub.add_parser(
        "ik-compare",
        help="Run controlled IK-mode comparisons and generate thesis-ready metrics and plots",
    )
    compare_ik.add_argument("--dataset", required=True, help="Source human mocopi dataset")
    compare_ik.add_argument("--episode", type=int, default=0)
    compare_ik.add_argument("--output", required=True, help="New experiment output folder")
    compare_ik.add_argument(
        "--mode",
        action="append",
        choices=["default", "position-only", "hand-6dof", "hand-6dof-upper-arm"],
        help="Mode to run; repeat for multiple modes; omit for all",
    )
    compare_ik.add_argument("--preview-max-step-deg", type=float)
    compare_ik.add_argument("--slowdown", type=int, default=1)
    compare_ik.add_argument("--orientation-tolerance-deg", type=float)
    compare_ik.add_argument(
        "--obstacles",
        help="Optional measured box-obstacle YAML used by every compared mode",
    )
    verify_map = sub.add_parser(
        "verify-dataset-mapping",
        help="Verify full-CAD model joints independently per joint or from recorded measurements",
    )
    verify_map.add_argument(
        "--dataset",
        help="Optional Full-CAD joint dataset (required for poses mode; optional context for joint-wise)",
    )
    verify_map.add_argument("--episode", type=int, default=0)
    verify_map.add_argument("--output", required=True, help="New verified or partial mapping YAML")
    verify_map.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite an existing mapping YAML at --output",
    )
    verify_map.add_argument(
        "--mode",
        choices=["calibration", "joint-wise", "poses"],
        default="joint-wise",
        help="calibration: build a preview mapping using the assumed LeRobot midpoint; "
        "joint-wise: independent per-joint sign/reference verification; "
        "poses: legacy multi-pose least-squares fit",
    )
    verify_map.add_argument(
        "--joints",
        action="append",
        help="Target joints for joint-wise verification (e.g. right_joint3, left_joint0, or joint3); may repeat",
    )
    verify_map.add_argument(
        "--arm",
        choices=["both", "right", "left"],
        default="both",
        help="Target arm(s) for joint-wise verification when --joints is not narrower",
    )
    verify_map.add_argument(
        "--existing-mapping",
        help="Existing partial/verified mapping YAML to preserve or merge unmeasured joints",
    )
    verify_map.add_argument(
        "--measurements",
        help="Offline YAML/JSON file containing per-joint direction tests and grounded reference measurements",
    )
    verify_map.add_argument(
        "--allow-partial",
        action="store_true",
        help="Allow writing a partial mapping YAML with verified: false when some joints are unverified",
    )
    verify_map.add_argument(
        "--reference-frame",
        type=int,
        action="append",
        help="Legacy poses mode only: reference frames (repeats at least three). Disallowed in joint-wise mode.",
    )
    verify_map.add_argument(
        "--sign-test-deg",
        type=float,
        default=10.0,
        help="Minimum manual movement for each joint-wise direction test (2..45)",
    )
    verify_map.add_argument(
        "--max-other-joint-delta-deg",
        type=float,
        default=5.0,
        help="Maximum unintended movement of the other joints during a joint-wise test",
    )
    verify_map.add_argument("--max-fit-residual-deg", type=float, default=3.0)
    verify_map.add_argument("--min-model-range-deg", type=float, default=5.0)
    verify_map.add_argument("--left-port", default="/dev/not-used-left", help="Left follower serial device")
    verify_map.add_argument(
        "--right-port", default="/dev/not-used-right", help="Right follower serial device"
    )
    verify_map.add_argument("--robot-id", required=True, help="Existing calibrated robot id")
    verify_map.add_argument("--calibration-dir", help="Override the existing calibration directory")
    verify_map.add_argument("--report", help="Optional verification report JSON")
    replay_dataset = sub.add_parser(
        "replay-dataset",
        help="Replay a verified full-CAD 14-joint dataset on the real follower",
    )
    replay_dataset.add_argument("--dataset", required=True, help="Full-CAD joint dataset")
    replay_dataset.add_argument("--episode", type=int, default=0)
    replay_dataset.add_argument(
        "--mapping",
        help="Hardware mapping YAML; the default midpoint mapping is for validation only",
    )
    replay_dataset.add_argument("--execute", action="store_true", help="Connect and move the real arms")
    replay_dataset.add_argument(
        "--left-port", help="Left follower serial device, preferably /dev/serial/by-id"
    )
    replay_dataset.add_argument(
        "--right-port", help="Right follower serial device, preferably /dev/serial/by-id"
    )
    replay_dataset.add_argument("--robot-id", required=True, help="Existing calibrated robot id")
    replay_dataset.add_argument("--calibration-dir", help="Override the existing calibration directory")
    replay_dataset.add_argument("--report", help="New JSON report including all initial transition samples")
    replay_dataset.add_argument(
        "--scene-geometry",
        help="Measured scene YAML with the table, support stick and fixed gripper poses; required for execution",
    )
    replay_dataset.add_argument("--max-start-error-deg", type=float, default=2.0)
    replay_dataset.add_argument("--max-tracking-error-deg", type=float, default=5.0)
    replay_dataset.add_argument(
        "--max-joint-speed-deg-s",
        type=float,
        default=5.0,
        help="Joint speed limit; 5 deg/s is the recommended first-replay value",
    )
    replay_dataset.add_argument("--control-hz", type=float, default=20.0)
    replay_dataset.add_argument("--max-sim-error-m", type=float, default=0.025)
    replay_dataset.add_argument("--max-sim-orientation-error-deg", type=float)
    replay_dataset.add_argument(
        "--check-start",
        action="store_true",
        help="Read the current robot pose in dry-run (no torque, no motor command)",
    )
    replay_dataset.add_argument(
        "--allow-initial-move",
        action="store_true",
        help="With --execute, allow the explicit joint-space move from the current pose to the "
        "dataset start after the dry-run transition check; disabled by default",
    )
    replay_dataset.add_argument(
        "--initial-move-strategy",
        choices=["auto", "linear", "lift-first"],
        default="auto",
        help="Initial transition path: lift-first aligns joint3 and joint5 before the other joints; "
        "auto checks linear first",
    )
    export_ft = sub.add_parser(
        "export-ft-dataset",
        help="Apply a verified hardware mapping to a full-CAD joint dataset for policy fine-tuning",
    )
    export_ft.add_argument("--dataset", required=True, help="Source full-CAD joint dataset")
    export_ft.add_argument(
        "--mapping",
        help="Optional verified hardware joint mapping YAML; defaults to the lerobot-calibrate midpoint mapping",
    )
    export_ft.add_argument("--output", required=True, help="New local FT LeRobot dataset folder")
    export_ft.add_argument("--repo-id", required=True, help="Output LeRobot repo_id")
    export_ft.add_argument("--robot-id", help="Override robot id if different lookup needed")
    export_ft.add_argument("--calibration-dir", help="Override existing calibration directory")
    export_ft.add_argument(
        "--replay-report",
        help="Completed hardware_dataset_replay report JSON confirming physical execution",
    )
    export_ft.add_argument(
        "--allow-without-replay-report",
        action="store_true",
        help="Allow FT export using only the verified mapping YAML without a physical replay report",
    )
    export_ft.add_argument(
        "--arm-only",
        action="store_true",
        help="Export 14-dim arm joints without synthesized constant gripper entries",
    )
    export_ft.add_argument(
        "--gripper-value",
        type=float,
        default=0.0,
        help="Constant gripper degree used when exporting 16-dim follower FT datasets (default: 0.0)",
    )
    export_ft.add_argument(
        "--image-key",
        default="observation.images.head",
        help="Target camera feature key (e.g. observation.images.head or observation.images.top)",
    )
    export_ft.add_argument("--episode", type=int, help="Export only one source episode index")
    inspect_map = sub.add_parser(
        "inspect-dataset-mapping",
        help="Print the per-joint model/calibration/mapping table without moving the robot",
    )
    inspect_map.add_argument("--dataset", required=True, help="Full-CAD joint dataset")
    inspect_map.add_argument("--episode", type=int, default=0)
    inspect_map.add_argument(
        "--mapping",
        help="Optional mapping YAML; unverified or partial records are shown without authorizing motion",
    )
    inspect_map.add_argument("--robot-id", required=True, help="Existing calibrated robot id")
    inspect_map.add_argument("--calibration-dir", help="Override the existing calibration directory")
    inspect_map.add_argument("--left-port", default="/dev/not-used-left")
    inspect_map.add_argument("--right-port", default="/dev/not-used-right")
    inspect_map.add_argument(
        "--check-start",
        action="store_true",
        help="Connect and read the current pose; never enables torque or sends a command",
    )
    inspect_map.add_argument("--output", help="Optional JSON report")
    feedback = sub.add_parser("convert-real", help="Create a dataset from recorded robot feedback")
    feedback.add_argument(
        "--run",
        action="append",
        nargs=2,
        metavar=("PLAN", "REPORT"),
        help="Legacy plan/report pair; repeat per run",
    )
    feedback.add_argument(
        "--hardware-run",
        action="append",
        nargs=2,
        metavar=("DATASET", "REPORT"),
        help="Full-CAD dataset/hardware_dataset_replay report pair; repeat per run",
    )
    feedback.add_argument("--output", required=True, help="New local dataset folder")
    feedback.add_argument("--repo-id", required=True)
    real = sub.add_parser("replay-real", help="Validate or explicitly replay a plan on the real follower")
    real.add_argument("--plan", required=True)
    real.add_argument("--execute", action="store_true", help="Connect and move the real arm joints")
    real.add_argument("--left-port", help="Left follower serial device")
    real.add_argument("--right-port", help="Right follower serial device")
    real.add_argument("--robot-id", help="ID used for the existing robot motor calibration")
    real.add_argument("--calibration-dir", help="Override the existing robot calibration directory")
    real.add_argument("--report", help="New JSON output for measured real-robot results")
    real.add_argument("--allow-synthetic", action="store_true", help="Permit a plan sourced from --fake")
    real.add_argument("--max-sim-error-m", type=float, default=0.025)
    real.add_argument(
        "--max-sim-orientation-error-deg",
        type=float,
        help="Optionally reject plans exceeding this simulated wrist angle error",
    )
    real.add_argument("--left-urdf", help="Left-arm URDF used to create the plan")
    real.add_argument("--right-urdf", help="Right-arm URDF used to create the plan")
    real.add_argument("--mujoco-model", help="Full MuJoCo XML used for simulation-only validation")
    compare = sub.add_parser(
        "compare-real", help="Compare real feedback with simulation and measured TCP points"
    )
    compare.add_argument("--plan", required=True)
    compare.add_argument("--report", required=True)
    compare.add_argument("--reference-csv", help="Optional physical TCP measurements in robot-base metres")
    compare.add_argument("--output", help="New JSON comparison report")
    compare.add_argument("--left-urdf", help="Left-arm URDF used in the plan")
    compare.add_argument("--right-urdf", help="Right-arm URDF used in the plan")
    audit = sub.add_parser(
        "audit-episode", help="Compare raw capture, Parquet channels, targets and modeled FK"
    )
    for option in ("raw", "human-dataset", "joint-dataset", "plot-dataset", "plan", "output"):
        audit.add_argument(f"--{option}", required=True)
    audit.add_argument("--episode", type=int, default=0)

    p1 = sub.add_parser(
        "phase1-audit", help="Run 10-stage Phase 1 root-cause audit & 5-offset comparison on a session"
    )
    p1.add_argument("--raw", required=True)
    p1.add_argument("--calibration", required=True)
    p1.add_argument("--plan", required=True)
    p1.add_argument("--dataset")
    p1.add_argument("--episode", type=int, default=0)
    p1.add_argument("--repo-id")
    p1.add_argument("--reference")
    p1.add_argument("--output", required=True)

    tag_gen = sub.add_parser(
        "apriltag-generate", help="Generate actual-size printable tag36h11 PNG/SVG/PDF & ChArUco board"
    )
    tag_gen.add_argument("--board", help="Optional MarkerBoardConfig YAML/JSON")
    tag_gen.add_argument("--output", default="assets/apriltags")
    tag_gen.add_argument("--dpi", type=int, default=300)

    mj_vid = sub.add_parser(
        "mujoco-export-video", help="Export synchronized MuJoCo replay video with optional human footage"
    )
    mj_vid.add_argument("--plan", required=True)
    mj_vid.add_argument("--output", required=True)
    mj_vid.add_argument("--raw", help="Optional raw session directory to overlay Head Camera video")

    from .gripper_cli import add_commands

    add_commands(sub)
    return result


def main():
    args = parser().parse_args()
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s: %(message)s")
    try:
        config = load_config(args.config, camera=getattr(args, "camera", None))
        if args.command == "record":
            from .recording_cli import record

            result = record(config, args)
        elif args.command.startswith("human-gripper-"):
            from .gripper_cli import dispatch

            result = dispatch(args, config)
        elif args.command == "audit-episode":
            from .episode_audit import audit

            result = audit(
                config,
                args.raw,
                args.human_dataset,
                args.joint_dataset,
                args.plot_dataset,
                args.plan,
                args.output,
                args.episode,
            )
        elif args.command == "phase1-audit":
            from .root_cause_audit import audit_plan_and_dataset

            result = audit_plan_and_dataset(
                config,
                raw_session_path=args.raw,
                calibration_path=args.calibration,
                plan_path=args.plan,
                dataset_root=args.dataset,
                dataset_episode_index=args.episode,
                repo_id=args.repo_id,
                reference_path=args.reference,
            )
            out = Path(args.output)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        elif args.command == "apriltag-generate":
            from ..apriltag import MarkerBoardConfig, build_default_cad_marker_config, generate_printable_pack

            board = MarkerBoardConfig.load(args.board) if args.board else build_default_cad_marker_config()
            result = generate_printable_pack(board, args.output, dpi=args.dpi)
        elif args.command == "mujoco-export-video":
            import cv2

            from .pipeline_v2 import export_synchronized_comparison_video

            plan = json.loads(Path(args.plan).read_text(encoding="utf-8"))
            human_imgs = None
            if args.raw:
                from .session import Session, nearest_index

                sess = Session(args.raw)
                human_imgs = [
                    cv2.imread(str(sess.root / sess.camera[nearest_index(sess.camera_times, fr["source_time_s"])]["file"]))
                    for fr in plan["frames"]
                ]
            vid = export_synchronized_comparison_video(config, plan, args.output, human_images=human_imgs)
            result = {"video": str(vid), "frames": len(plan["frames"]), "fps": plan["fps"]}
        elif args.command == "capture":
            result = capture_session(
                config,
                args.output,
                args.duration,
                args.task,
                fake=args.fake,
                head_source=args.head_source,
                image_port=args.image_port,
                reference_id=args.reference_id,
                trim_end_s=args.trim_end,
                accessories=args.human_gripper,
            )
        elif args.command == "convert":
            from .convert import convert_sessions

            result = convert_sessions(
                args.input,
                args.output,
                args.repo_id,
                fps=args.fps,
                max_sync_s=args.max_sync_s,
                allow_mixed_sources=args.allow_mixed_sources,
                allow_unverified_reference=args.allow_unverified_reference,
            )
        elif args.command == "evaluate":
            from .evaluate import session_metrics

            workspace = None
            if args.workspace:
                import yaml

                workspace = yaml.safe_load(Path(args.workspace).read_text())
            result = session_metrics(
                args.input, fps=args.fps, max_sync_s=args.max_sync_s, workspace=workspace
            )
            if args.output:
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                with output.open("x", encoding="utf-8") as file:
                    file.write(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        elif args.command == "metrics-csv":
            from .report_csv import export_metrics_csv

            result = export_metrics_csv(args.input, args.output)
        elif args.command == "metrics-plot":
            from .report_plot import export_metrics_svg

            result = export_metrics_svg(args.input, args.metric, args.output)
        elif args.command == "verify":
            from .verify import verify_dataset

            result = verify_dataset(args.dataset, sample_frames=args.sample_frames, config=config)
            if args.output:
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                with output.open("x", encoding="utf-8") as file:
                    file.write(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
            if result["errors"]:
                print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
                parser().exit(1, f"Error: dataset verification failed: {', '.join(result['errors'])}\n")
        elif args.command == "rerun":
            if (Path(args.dataset) / "meta" / "mocopi_joint_dataset.json").is_file():
                if args.selection:
                    raise ValueError("--selection applies to human datasets, not robot joint datasets")
                from .rerun_view import log_robot_dataset_to_rerun

                result = log_robot_dataset_to_rerun(
                    args.dataset,
                    episode=args.episode,
                    save_path=args.save,
                    spawn=not args.no_spawn,
                    max_frames=args.max_frames,
                )
            else:
                from .rerun_view import log_dataset_to_rerun

                result = log_dataset_to_rerun(
                    args.dataset,
                    episode=args.episode,
                    selection_path=args.selection,
                    save_path=args.save,
                    spawn=not args.no_spawn,
                    max_frames=args.max_frames,
                )
        elif args.command == "select":
            from .editor import create_selection, load_dataset, save_selection

            dataset, _ = load_dataset(args.dataset)
            result = create_selection(args.dataset, dataset, args.range)
            if Path(args.output).exists():
                raise FileExistsError(f"Selection output already exists: {args.output}")
            save_selection(args.output, result)
        elif args.command == "apply-edit":
            from .editor import apply_dataset_selection

            result = apply_dataset_selection(args.selection, args.output, args.repo_id)
        elif args.command == "replay-sim":
            from .replay import replay_sim

            custom_urdf = bool(args.left_urdf or args.right_urdf or args.visual_urdf)
            sim_model = args.sim_model or ("legacy" if custom_urdf else "full")
            if (sim_model == "full" and custom_urdf) or (sim_model == "legacy" and args.mujoco_model):
                raise ValueError("Select either the full MuJoCo XML or the legacy arm URDFs")
            if args.mujoco_model:
                config["robot"]["mujoco_full_model"] = str(Path(args.mujoco_model).resolve())
            for side in ("left", "right"):
                path = getattr(args, f"{side}_urdf")
                if path:
                    config["robot"]["urdf"][side] = str(Path(path).resolve())
            if args.visual_urdf:
                config["robot"]["visual_urdf"] = str(Path(args.visual_urdf).resolve())
            elif args.left_urdf or args.right_urdf:
                config["robot"]["visual_urdf"] = None
            for path in (args.plan, args.report):
                if path and Path(path).exists():
                    raise FileExistsError(f"Output already exists: {path}")
            plan, result = replay_sim(
                config,
                args.dataset,
                args.episode,
                gui=not args.headless,
                realtime=not args.fast,
                show_camera=not args.no_camera,
                slowdown=args.slowdown,
                sim_model=sim_model,
                start_pose=args.start_pose,
                obstacles=args.obstacles,
                preview_max_step_deg=args.preview_max_step_deg,
                ik_mode=args.ik_mode,
                arm_posture=args.arm_posture,
                orientation_tolerance_deg=args.orientation_tolerance_deg,
            )
            for path, document in ((args.plan, plan), (args.report, result)):
                if path:
                    output = Path(path)
                    output.parent.mkdir(parents=True, exist_ok=True)
                    with output.open("x", encoding="utf-8") as file:
                        file.write(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        elif args.command == "convert-joints":
            from .joint_dataset import export_joint_dataset

            if args.mujoco_model:
                config["robot"]["mujoco_full_model"] = str(Path(args.mujoco_model).resolve())
            for side in ("left", "right"):
                path = getattr(args, f"{side}_urdf")
                if path:
                    config["robot"]["urdf"][side] = str(Path(path).resolve())
            result = export_joint_dataset(
                config,
                args.dataset,
                args.plan,
                args.output,
                args.repo_id,
                max_sim_error_m=args.max_sim_error_m,
                max_sim_orientation_error_deg=args.max_sim_orientation_error_deg,
            )
        elif args.command == "build-robot":
            from .robot_pipeline import build_robot_dataset

            result = build_robot_dataset(
                config,
                args.dataset,
                args.output,
                args.repo_id,
                episodes=args.episode,
                plan_dir=args.plan_dir,
                report_dir=args.report_dir,
                preview_max_step_deg=args.preview_max_step_deg,
                ik_mode=args.ik_mode,
                arm_posture=args.arm_posture,
                orientation_tolerance_deg=args.orientation_tolerance_deg,
                slowdown=args.slowdown,
                max_sim_error_m=args.max_sim_error_m,
                max_sim_orientation_error_deg=args.max_sim_orientation_error_deg,
            )
        elif args.command == "ik-compare":
            from .ik_experiment import run_ik_comparison

            result = run_ik_comparison(
                config,
                args.dataset,
                args.output,
                episode=args.episode,
                modes=args.mode,
                preview_max_step_deg=args.preview_max_step_deg,
                slowdown=args.slowdown,
                orientation_tolerance_deg=args.orientation_tolerance_deg,
                obstacles=args.obstacles,
            )
        elif args.command == "convert-real":
            if args.hardware_run:
                if args.run:
                    raise ValueError("Use either --run or --hardware-run, not both")
                from .real_dataset import export_hardware_replay_dataset

                result = export_hardware_replay_dataset(args.hardware_run, args.output, args.repo_id)
            else:
                if not args.run:
                    raise ValueError("convert-real requires --run or --hardware-run")
                from .real_dataset import export_real_dataset

                result = export_real_dataset(args.run, args.output, args.repo_id)
        elif args.command == "replay-real":
            from .real import replay_real

            if args.mujoco_model:
                config["robot"]["mujoco_full_model"] = str(Path(args.mujoco_model).resolve())
            for side in ("left", "right"):
                path = getattr(args, f"{side}_urdf")
                if path:
                    config["robot"]["urdf"][side] = str(Path(path).resolve())
            real_result = replay_real(
                config,
                args.plan,
                execute=args.execute,
                left_port=args.left_port,
                right_port=args.right_port,
                robot_id=args.robot_id,
                calibration_dir=args.calibration_dir,
                report=args.report,
                allow_synthetic=args.allow_synthetic,
                max_sim_error_m=args.max_sim_error_m,
                max_sim_orientation_error_deg=args.max_sim_orientation_error_deg,
            )
            if args.execute:
                result = {
                    "mode": "real",
                    "status": real_result["status"],
                    "frames": len(real_result["frames"]),
                    "measured_fps": real_result["measured_fps"],
                    "tracking": real_result["tracking"],
                    "report": args.report,
                }
            else:
                result = real_result
        elif args.command == "compare-real":
            from .compare import compare_real

            for side in ("left", "right"):
                path = getattr(args, f"{side}_urdf")
                if path:
                    config["robot"]["urdf"][side] = str(Path(path).resolve())
            result = compare_real(config, args.plan, args.report, args.reference_csv)
            if args.output:
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                with output.open("x", encoding="utf-8") as file:
                    file.write(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        elif args.command == "verify-dataset-mapping":
            from .hardware_dataset import (
                _resolve_arm_joint_selectors,
                build_calibration_mapping,
                load_joint_episode,
                verify_dataset_mapping,
                verify_dataset_mapping_jointwise,
            )
            from .real import arm_only_follower

            robot = arm_only_follower(
                args.left_port,
                args.right_port,
                args.robot_id,
                config["robot"]["max_joint_step_deg"],
                args.calibration_dir,
            )
            if args.mode == "calibration":
                episode = load_joint_episode(args.dataset, args.episode) if args.dataset else None
                _, result = build_calibration_mapping(
                    robot,
                    config=config,
                    episode=episode,
                    output=args.output,
                    report=args.report,
                    overwrite=args.overwrite,
                )
            elif args.mode == "joint-wise":
                if args.reference_frame:
                    raise ValueError(
                        "joint-wise mode verifies each joint independently without whole-body "
                        "dataset pose matching; do not pass --reference-frame"
                    )
                if args.measurements is None:
                    selected = _resolve_arm_joint_selectors(joints=args.joints, arm=args.arm)
                    needed_sides = {side for side, _ in selected}
                    if "left" in needed_sides and args.left_port == "/dev/not-used-left":
                        raise ValueError("joint-wise live verification of left joints requires --left-port")
                    if "right" in needed_sides and args.right_port == "/dev/not-used-right":
                        raise ValueError("joint-wise live verification of right joints requires --right-port")
                episode = load_joint_episode(args.dataset, args.episode) if args.dataset else None
                result = verify_dataset_mapping_jointwise(
                    episode,
                    robot,
                    args.output,
                    config=config,
                    joints=args.joints,
                    arm=args.arm,
                    existing_mapping=args.existing_mapping,
                    measurements=args.measurements,
                    sign_test_deg=args.sign_test_deg,
                    max_other_joint_delta_deg=args.max_other_joint_delta_deg,
                    max_residual_deg=args.max_fit_residual_deg,
                    min_model_range_deg=args.min_model_range_deg,
                    allow_partial=args.allow_partial,
                    report=args.report,
                )
            else:
                if not args.dataset:
                    raise ValueError("poses mode requires --dataset")
                if args.left_port == "/dev/not-used-left" or args.right_port == "/dev/not-used-right":
                    raise ValueError("poses mode requires --left-port and --right-port")
                episode = load_joint_episode(args.dataset, args.episode)
                result = verify_dataset_mapping(
                    episode,
                    robot,
                    args.output,
                    reference_frames=args.reference_frame,
                    max_residual_deg=args.max_fit_residual_deg,
                    min_model_range_deg=args.min_model_range_deg,
                    report=args.report,
                    config=config,
                )
        elif args.command == "inspect-dataset-mapping":
            from .hardware_dataset import inspect_dataset_mapping, load_joint_episode
            from .real import arm_only_follower

            if args.check_start and (
                args.left_port == "/dev/not-used-left" or args.right_port == "/dev/not-used-right"
            ):
                raise ValueError("--check-start requires --left-port and --right-port")
            episode = load_joint_episode(args.dataset, args.episode)
            robot = arm_only_follower(
                args.left_port,
                args.right_port,
                args.robot_id,
                config["robot"]["max_joint_step_deg"],
                args.calibration_dir,
            )
            result = inspect_dataset_mapping(
                episode,
                robot,
                config,
                mapping_path=args.mapping,
                check_start=args.check_start,
            )
            if args.output:
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                with output.open("x", encoding="utf-8") as file:
                    file.write(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        elif args.command == "replay-dataset":
            from .hardware_dataset import replay_joint_dataset

            if args.allow_initial_move and not args.execute:
                raise ValueError("--allow-initial-move is only meaningful with --execute")
            real_result = replay_joint_dataset(
                config,
                args.dataset,
                args.episode,
                mapping_path=args.mapping,
                execute=args.execute,
                left_port=args.left_port,
                right_port=args.right_port,
                robot_id=args.robot_id,
                calibration_dir=args.calibration_dir,
                report=args.report,
                max_start_error_deg=args.max_start_error_deg,
                max_tracking_error_deg=args.max_tracking_error_deg,
                max_joint_speed_deg_s=args.max_joint_speed_deg_s,
                control_hz=args.control_hz,
                max_sim_error_m=args.max_sim_error_m,
                max_sim_orientation_error_deg=args.max_sim_orientation_error_deg,
                check_start=args.check_start,
                allow_initial_move=args.allow_initial_move,
                initial_move_strategy=args.initial_move_strategy,
                scene_geometry=args.scene_geometry,
            )
            if args.execute:
                result = {
                    "mode": "real",
                    "status": real_result["status"],
                    "frames": len(real_result["frames"]),
                    "control_steps": real_result["control_steps"],
                    "time_scale": real_result["time_scale"],
                    "max_observed_speed_deg_s": real_result["max_observed_speed_deg_s"],
                    "initial_transition": real_result.get("initial_transition"),
                    "tracking": real_result["tracking"],
                    "report": args.report,
                }
            else:
                result = real_result
            if args.report and result.get("initial_transition"):
                transition = result["initial_transition"]
                result["initial_transition"] = {
                    key: value for key, value in transition.items() if key != "samples"
                }
            if args.report and not args.execute:
                result["report"] = args.report
        elif args.command == "export-ft-dataset":
            from .hardware_dataset import export_ft_dataset

            result = export_ft_dataset(
                args.dataset,
                args.mapping,
                args.output,
                args.repo_id,
                config=config,
                robot_id=args.robot_id,
                calibration_dir=args.calibration_dir,
                replay_report=args.replay_report,
                allow_without_replay_report=args.allow_without_replay_report,
                include_gripper=not args.arm_only,
                gripper_value_deg=args.gripper_value,
                image_key=args.image_key,
                episode_index=args.episode,
            )
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
        parser().exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
