"""Unified decoupled Tracking Modes A-E, Debug Offset Modes, and Prerequisite Checking."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from .apriltag.board_config import MarkerBoardConfig
from .apriltag.detector import AprilTagDetector, TagDetection
from .apriltag.pose_estimator import MultiMarkerEstimate, estimate_target_pose
from .calibration_tcp import GripperFrameTree, build_tcp_tree
from .calibration_vision import (
    CameraIntrinsics,
    HeadCameraExtrinsic,
    RobotBaseRegistration,
    monitor_camera_movement,
    validate_vision_profile,
)
from .dataset import gripper_bundle as bundle
from .dataset.gripper_calibration import BONES
from .fusion import EskfConfig, FusedPoseState, GripperESKF, TrackingState, smooth_episode_trajectory
from .geometry import inverse, pose, validate_pose
from .imu.base import GripperImuSample
from .imu.calibration import ImuCalibration
from .sync import validate_camera_imu_sync

TRACKING_MODES = (
    "mode_a_mocopi",
    "mode_b_mocopi_imu",
    "mode_c_apriltag",
    "mode_d_apriltag_imu",
    "mode_e_apriltag_imu_mocopi",
)

TRACKING_MODE_LABELS = {
    "mode_a_mocopi": "Mode A: Existing mocopi",
    "mode_b_mocopi_imu": "Mode B: mocopi + Gripper IMU",
    "mode_c_apriltag": "Mode C: AprilTag (Multi-Marker 6DoF)",
    "mode_d_apriltag_imu": "Mode D: AprilTag + IMU Fusion",
    "mode_e_apriltag_imu_mocopi": "Mode E: AprilTag + IMU + mocopi Posture",
}

TCP_OFFSET_MODES = ("existing_pivot", "optical_pivot", "cad", "marker", "manual", "zero_offset")
FILTER_MODES = ("raw", "eskf", "offline_smoother")


@dataclass
class TrackingPrerequisites:
    has_mocopi: bool = False
    has_mocopi_calibration: bool = False
    has_head_camera_images: bool = False
    has_camera_intrinsics: bool = False
    has_table_extrinsic: bool = False
    has_robot_base_registration: bool = False
    has_marker_board: bool = False
    has_imu_left: bool = False
    has_imu_right: bool = False
    imu_sync_valid: bool = False


def check_tracking_mode_availability(
    mode: str,
    prereq: TrackingPrerequisites,
    *,
    active_sides: tuple[str, ...] = ("left", "right"),
) -> tuple[bool, list[str]]:
    """Return (available, missing_reasons) so GUI and CLI clearly explain disabled modes."""
    if mode not in TRACKING_MODES:
        return False, [f"Unsupported tracking mode: {mode}"]
    reasons: list[str] = []
    if mode == "mode_a_mocopi":
        if not prereq.has_mocopi:
            reasons.append("mocopi skeleton stream is missing")
        if not prereq.has_mocopi_calibration:
            reasons.append("mocopi HumanGripper calibration is missing")
    elif mode == "mode_b_mocopi_imu":
        if not prereq.has_mocopi:
            reasons.append("mocopi skeleton stream is missing")
        if "left" in active_sides and not prereq.has_imu_left:
            reasons.append("left Gripper IMU is missing")
        if "right" in active_sides and not prereq.has_imu_right:
            reasons.append("right Gripper IMU is missing")
    elif mode in ("mode_c_apriltag", "mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi"):
        if not prereq.has_head_camera_images:
            reasons.append("Fixed Head Camera frames are missing")
        if not prereq.has_camera_intrinsics:
            reasons.append("Head Camera Intrinsic Calibration is missing")
        if not prereq.has_table_extrinsic:
            reasons.append("Table World Extrinsic Calibration is missing")
        if not prereq.has_robot_base_registration:
            reasons.append("Robot Base Registration is missing")
        if not prereq.has_marker_board:
            reasons.append("AprilTag Marker Board configuration is missing")
        if mode in ("mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi"):
            if "left" in active_sides and not prereq.has_imu_left:
                reasons.append("left Gripper IMU stream is missing (use Mode C AprilTag-only)")
            if "right" in active_sides and not prereq.has_imu_right:
                reasons.append("right Gripper IMU stream is missing (use Mode C AprilTag-only)")
            if not prereq.imu_sync_valid:
                reasons.append("Camera-to-IMU synchronization failed or is unverified")
        if mode == "mode_e_apriltag_imu_mocopi" and not prereq.has_mocopi:
            reasons.append("mocopi shoulder/elbow posture stream is missing (use Mode D)")
    return len(reasons) == 0, reasons


@dataclass
class FrameTrackingObservation:
    timestamp_s: float
    robot_from_tcp: dict[str, np.ndarray | None]
    world_from_body: dict[str, np.ndarray | None]
    apriltag_body: dict[str, np.ndarray | None]
    imu_prediction_body: dict[str, np.ndarray | None]
    mocopi_raw_wrist: dict[str, np.ndarray | None]
    confidence: dict[str, float]
    state: dict[str, TrackingState]
    valid: dict[str, bool]
    reprojection_rmse_px: dict[str, float | None]
    visible_marker_ids: dict[str, list[int]]
    camera_monitor: dict[str, Any] = field(default_factory=dict)
    mocopi_bones: dict[str, np.ndarray] = field(default_factory=dict)
    jaw_cad_deg: dict[str, float] = field(default_factory=dict)
    table_from_tcp: dict[str, np.ndarray | None] = field(default_factory=dict)
    table_from_wrist: dict[str, np.ndarray | None] = field(default_factory=dict)
    wrist_from_tcp: dict[str, np.ndarray | None] = field(default_factory=dict)


def resample_tracking(observations, fps, max_gap_s):
    """Keep the episode clock at dataset FPS and leave gaps explicitly invalid."""
    from .dataset.gripper_calibration import interpolate_pose, interval
    from .dataset.session import nearest_index

    times = np.asarray([frame.timestamp_s for frame in observations], dtype=float)
    count = int(np.floor((times[-1] - times[0]) * fps + 1e-8)) + 1
    grid = times[0] + np.arange(count) / fps
    indices = [nearest_index(times, stamp) for stamp in grid]
    output = []
    for stamp, idx in zip(grid, indices, strict=True):
        current = observations[idx]
        try:
            a, b, alpha = interval(times, stamp, max_gap_s)
        except ValueError:
            missing = dict.fromkeys(current.valid)
            output.append(replace(current, timestamp_s=float(stamp), robot_from_tcp=missing,
                                  valid=dict.fromkeys(missing, False), confidence=dict.fromkeys(missing, 0.0),
                                  state=dict.fromkeys(missing, TrackingState.TRACKING_LOST), jaw_cad_deg={},
                                  table_from_tcp=missing, wrist_from_tcp=missing, mocopi_bones={}))
            continue
        first, second = observations[a], observations[b]
        targets = {}
        for side, transform in first.robot_from_tcp.items():
            following = second.robot_from_tcp.get(side)
            targets[side] = interpolate_pose(transform, following, alpha) if transform is not None and following is not None else None
        valid = {side: first.valid[side] and second.valid[side] and target is not None for side, target in targets.items()}
        output.append(replace(
            current, timestamp_s=float(stamp), robot_from_tcp=targets, valid=valid,
            jaw_cad_deg={side: (1 - alpha) * first.jaw_cad_deg[side] + alpha * second.jaw_cad_deg[side]
                         for side in first.jaw_cad_deg.keys() & second.jaw_cad_deg.keys()},
        ))
    return output, indices


def run_tracking_pipeline(
    mode: str,
    timestamps_s: np.ndarray,
    *,
    active_sides: tuple[str, ...] = ("left", "right"),
    tcp_offset_mode: str = "cad",
    filter_mode: str = "eskf",
    tcp_trees: dict[str, GripperFrameTree] | None = None,
    # Vision / AprilTag inputs
    head_images: list[np.ndarray] | None = None,
    precomputed_detections: list[list[TagDetection]] | None = None,
    intrinsics: CameraIntrinsics | None = None,
    extrinsic: HeadCameraExtrinsic | None = None,
    base_registration: RobotBaseRegistration | None = None,
    board: MarkerBoardConfig | None = None,
    jaw_cad_deg_series: dict[str, list[float | None]] | None = None,
    # IMU inputs
    imu_samples_by_side: dict[str, list[GripperImuSample]] | None = None,
    imu_calibrations: dict[str, ImuCalibration] | None = None,
    # Legacy mocopi inputs
    mocopi_bones_series: list[dict[str, np.ndarray]] | None = None,
    mocopi_calibration: dict[str, Any] | None = None,
    table_from_mocopi: np.ndarray | None = None,
    eskf_config: EskfConfig | None = None,
) -> list[FrameTrackingObservation]:
    """Compute Robot-Base TCP trajectories for any Tracking Mode A-E and Filter/Offset mode."""
    if mode not in TRACKING_MODES:
        raise ValueError(f"Unsupported tracking mode: {mode}")
    if tcp_offset_mode not in TCP_OFFSET_MODES:
        raise ValueError(f"Unsupported tcp_offset_mode: {tcp_offset_mode}")
    if filter_mode not in FILTER_MODES:
        raise ValueError(f"Unsupported filter_mode: {filter_mode}")

    stamps = np.asarray(timestamps_s, dtype=float)
    n = len(stamps)
    if stamps.ndim != 1 or n == 0 or not np.isfinite(stamps).all() or np.any(np.diff(stamps) <= 0):
        raise ValueError("Tracking requires finite, strictly increasing frame timestamps")
    if len(set(active_sides)) != len(active_sides) or not active_sides or not set(active_sides) <= {"left", "right"}:
        raise ValueError("Select one or both distinct gripper sides")
    if mocopi_bones_series is not None and len(mocopi_bones_series) != n:
        raise ValueError("Mocopi frames must be aligned to tracking timestamps")
    if table_from_mocopi is not None:
        table_from_mocopi = validate_pose(table_from_mocopi)
    mocopi_mode = mode in ("mode_a_mocopi", "mode_b_mocopi_imu")
    if mocopi_mode and tcp_offset_mode not in ("existing_pivot", "cad", "zero_offset"):
        raise ValueError("The selected TCP calibration uses a gripper marker board. Choose Mode C, D or E")
    if not mocopi_mode and tcp_offset_mode == "existing_pivot":
        raise ValueError("Existing Pivot uses mocopi wrist poses. Choose Mode A or B")

    trees = dict(tcp_trees or {})
    for s in active_sides:
        if tcp_offset_mode == "zero_offset":
            trees[s] = build_tcp_tree(s, "zero_offset")
        if s not in trees:
            if tcp_offset_mode in ("optical_pivot", "manual", "marker"):
                raise ValueError(f"Select a {tcp_offset_mode} TCP calibration for the {s} gripper")
            trees[s] = build_tcp_tree(
                s,
                "cad",
                board=board,
                body_from_imu=imu_calibrations[s].body_from_imu if (imu_calibrations and s in imu_calibrations) else None,
            )

    # Mode A: Existing mocopi
    if mode == "mode_a_mocopi":
        if mocopi_bones_series is None or mocopi_calibration is None:
            raise ValueError("Mode A requires mocopi_bones_series and mocopi_calibration")
        if tcp_offset_mode == "zero_offset":
            from .dataset.root_cause_audit import build_offset_comparison_calibration

            mocopi_calibration = build_offset_comparison_calibration(mocopi_calibration, "zero_offset")
        first_bones = next((bones for bones in mocopi_bones_series if bones), None)
        if first_bones is None:
            raise ValueError("No synchronized mocopi frames are available")
        anchor0 = bundle.neutral_anchor(mocopi_calibration, first_bones)
        out: list[FrameTrackingObservation] = []
        for k in range(n):
            bones = mocopi_bones_series[k]
            missing = set(mocopi_calibration["sides"]) - {s for s, name in BONES.items() if name in bones}
            targets = {} if missing else bundle.absolute_targets(bones, mocopi_calibration, anchor=anchor0)
            out.append(
                FrameTrackingObservation(
                    timestamp_s=float(stamps[k]),
                    robot_from_tcp={s: targets.get(s) for s in active_sides},
                    world_from_body=dict.fromkeys(active_sides),
                    apriltag_body=dict.fromkeys(active_sides),
                    imu_prediction_body=dict.fromkeys(active_sides),
                    mocopi_raw_wrist={s: bones.get(BONES[s]) for s in active_sides},
                    confidence={s: float(s in targets) for s in active_sides},
                    state={s: TrackingState.TRACKING_VALID if s in targets else TrackingState.TRACKING_LOST
                           for s in active_sides},
                    valid={s: s in targets for s in active_sides},
                    reprojection_rmse_px=dict.fromkeys(active_sides),
                    visible_marker_ids={s: [] for s in active_sides},
                    mocopi_bones=bones,
                    jaw_cad_deg={
                        s: float(jaw_cad_deg_series[s][k])
                        for s in active_sides
                        if jaw_cad_deg_series and s in jaw_cad_deg_series and jaw_cad_deg_series[s][k] is not None
                    },
                )
            )
        return out

    # Mode B: mocopi position + Gripper IMU orientation
    if mode == "mode_b_mocopi_imu":
        if mocopi_bones_series is None or imu_samples_by_side is None:
            raise ValueError("Mode B requires synchronized mocopi and gripper IMU streams")
        if base_registration is None or table_from_mocopi is None or not all(
            imu_calibrations and s in imu_calibrations and imu_calibrations[s].valid
            and "table_from_imu_reference_rotation" in imu_calibrations[s].metrics
            and "wrist_from_body" in imu_calibrations[s].metrics for s in active_sides
        ):
            raise ValueError("Mode B needs a shared World and independently calibrated IMU World and wrist-to-body transforms")
        from .sync import interpolate_imu_at

        r_base_table = base_registration.robot_from_world
        out = []
        for k in range(n):
            t_k = float(stamps[k])
            bones = mocopi_bones_series[k]
            r_tcp: dict[str, np.ndarray | None] = {}
            valid_map: dict[str, bool] = {}
            state_map: dict[str, TrackingState] = {}
            for s in active_sides:
                cal_imu = imu_calibrations[s]
                try:
                    imu_s = interpolate_imu_at(imu_samples_by_side.get(s, []), t_k,
                                               clock_offset_s=cal_imu.camera_to_imu_offset_s)
                    if imu_s.orientation_xyzw is None or BONES[s] not in bones:
                        raise ValueError("Missing synchronized IMU orientation or mocopi wrist")
                    table_wrist = table_from_mocopi @ bones[BONES[s]]
                    if tcp_offset_mode == "zero_offset":
                        r_tcp[s] = validate_pose(r_base_table @ table_wrist)
                    else:
                        table_body = table_wrist @ validate_pose(cal_imu.metrics["wrist_from_body"])
                        table_body[:3, :3] = (
                            np.asarray(cal_imu.metrics["table_from_imu_reference_rotation"], dtype=float)
                            @ Rotation.from_quat(imu_s.orientation_xyzw).as_matrix()
                            @ cal_imu.body_from_imu[:3, :3].T
                        )
                        r_tcp[s] = validate_pose(r_base_table @ trees[s].world_tcp_from_body(table_body))
                    valid_map[s] = True
                    state_map[s] = TrackingState.TRACKING_VALID
                except ValueError:
                    r_tcp[s] = None
                    valid_map[s] = False
                    state_map[s] = TrackingState.TRACKING_LOST
            out.append(
                FrameTrackingObservation(
                    timestamp_s=t_k,
                    robot_from_tcp=r_tcp,
                    world_from_body=dict.fromkeys(active_sides),
                    apriltag_body=dict.fromkeys(active_sides),
                    imu_prediction_body=dict.fromkeys(active_sides),
                    mocopi_raw_wrist={s: bones.get(BONES[s]) for s in active_sides},
                    confidence={s: 0.7 if valid_map[s] else 0.0 for s in active_sides},
                    state=state_map,
                    valid=valid_map,
                    reprojection_rmse_px=dict.fromkeys(active_sides),
                    visible_marker_ids={s: [] for s in active_sides},
                    mocopi_bones=bones,
                    jaw_cad_deg={
                        s: float(jaw_cad_deg_series[s][k])
                        for s in active_sides
                        if jaw_cad_deg_series and s in jaw_cad_deg_series and jaw_cad_deg_series[s][k] is not None
                    },
                )
            )
        return out

    # Modes C, D, E: AprilTag-anchored shared Table World!
    if intrinsics is None or extrinsic is None or base_registration is None or board is None:
        raise ValueError("Modes C/D/E require intrinsics, extrinsic, base_registration, and board config")
    validate_vision_profile(intrinsics, extrinsic, board)
    if mode == "mode_e_apriltag_imu_mocopi" and (table_from_mocopi is None or mocopi_bones_series is None):
        raise ValueError("Mode E requires synchronized mocopi posture and a validated Table ← mocopi World registration")
    if precomputed_detections is None:
        if head_images is None or len(head_images) != n:
            raise ValueError("Provide head_images matching timestamps_s (or precomputed_detections)")
        detector = AprilTagDetector(board.family)
        dets_per_frame = []
        for img in head_images:
            if img.shape[1::-1] != intrinsics.resolution:
                raise ValueError(f"Head camera frames must match calibrated resolution {intrinsics.resolution}")
            dets_per_frame.append(detector.detect(img))
    else:
        dets_per_frame = precomputed_detections

    use_imu = mode in ("mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi")
    if use_imu:
        if imu_samples_by_side is None:
            raise ValueError(f"{mode} requires imu_samples_by_side")
        for s in active_sides:
            cal_imu = imu_calibrations.get(s) if imu_calibrations else None
            if cal_imu is None or not cal_imu.valid or cal_imu.side != s:
                raise ValueError(f"Select a validated {s} optical-to-IMU rotation and time calibration")
            off_s = cal_imu.camera_to_imu_offset_s
            sync_chk = validate_camera_imu_sync(stamps, imu_samples_by_side.get(s, []), clock_offset_s=off_s)
            if not sync_chk["passes"]:
                raise ValueError(f"{s} Camera-IMU sync check failed: {sync_chk['reason']}")

    # Run per-frame AprilTag pose estimation (with optional temporal init from previous frame)
    tag_estimates: dict[str, list[MultiMarkerEstimate]] = {s: [] for s in active_sides}
    cam_monitors: list[dict[str, Any]] = []
    prev_cam_body: dict[str, np.ndarray | None] = dict.fromkeys(active_sides)
    camera_moved = False

    for k in range(n):
        dets = dets_per_frame[k]
        monitor = monitor_camera_movement(dets, extrinsic, intrinsics, board)
        camera_moved |= monitor["camera_moved"]
        if camera_moved:
            monitor.update(camera_moved=True, extrinsic_valid=False, status="CAMERA_MOVED_RECALIBRATION_REQUIRED")
        cam_monitors.append(monitor)
        for s in active_sides:
            jaw_deg = jaw_cad_deg_series[s][k] if jaw_cad_deg_series and s in jaw_cad_deg_series else None
            est = estimate_target_pose(
                s,
                dets,
                board,
                intrinsics.camera_matrix,
                intrinsics.distortion_coefficients,
                world_from_cam=extrinsic.world_from_cam,
                previous_cam_from_body=prev_cam_body[s],
                jaw_cad_deg=jaw_deg,
            )
            if est.detected and est.cam_from_body is not None:
                prev_cam_body[s] = est.cam_from_body
            tag_estimates[s].append(est)

    # Sensor fusion (Modes D/E, or Mode C if filtered)
    fused_by_side: dict[str, list[FusedPoseState]] = {}
    imu_pred_only_by_side: dict[str, list[np.ndarray | None]] = {s: [None] * n for s in active_sides}

    for s in active_sides:
        cal_imu = imu_calibrations.get(s) if imu_calibrations else None
        raw_imu = imu_samples_by_side.get(s, []) if (use_imu and imu_samples_by_side) else []
        if cal_imu is not None and raw_imu:
            shifted_imu = [
                GripperImuSample.from_dict({**row.to_dict(), "timestamp_s": row.timestamp_s + cal_imu.camera_to_imu_offset_s})
                for row in raw_imu
            ]
        else:
            shifted_imu = list(raw_imu)
        shifted_imu.sort(key=lambda item: item.timestamp_s)

        if mode == "mode_c_apriltag" and filter_mode == "raw":
            states: list[FusedPoseState] = []
            for k, est in enumerate(tag_estimates[s]):
                st = TrackingState.TRACKING_VALID if est.detected else TrackingState.OCCLUDED
                if est.detected and (est.single_marker_ambiguous or est.confidence < 0.45):
                    st = TrackingState.LOW_CONFIDENCE
                states.append(
                    FusedPoseState(
                        timestamp_s=float(stamps[k]),
                        side=s,
                        world_from_body=est.world_from_body,
                        velocity_mps=np.zeros(3),
                        gyro_bias_rads=np.zeros(3),
                        accel_bias_mps2=np.zeros(3),
                        covariance_6x6=np.eye(6) * (0.002 if est.detected else 1.0),
                        confidence=est.confidence,
                        state=st,
                        valid=est.detected,
                        reprojection_rmse_px=est.reprojection_rmse_px,
                        visible_marker_ids=est.visible_marker_ids,
                        mode="apriltag_raw",
                    )
                )
            fused_by_side[s] = states
        elif filter_mode == "offline_smoother":
            fused_by_side[s] = smooth_episode_trajectory(
                s, stamps, tag_estimates[s], shifted_imu, imu_calibration=cal_imu, config=eskf_config
            )
        else:
            # Causal ESKF (works with IMU in D/E, or temporal smoothing in C)
            eskf = GripperESKF(s, imu_calibration=cal_imu, config=eskf_config)
            imu_idx = 0
            states = []
            for k in range(n):
                t_k = float(stamps[k])
                while imu_idx < len(shifted_imu) and shifted_imu[imu_idx].timestamp_s <= t_k:
                    eskf.predict_imu(shifted_imu[imu_idx])
                    imu_idx += 1
                if eskf.initialized:
                    imu_pred_only_by_side[s][k] = pose(eskf.p.copy(), Rotation.from_matrix(eskf.r).as_quat())
                states.append(eskf.update_apriltag(tag_estimates[s][k], t_k))
            fused_by_side[s] = states

    # Map shared Table World Body -> Robot Base TCP via rigid SE(3) registration + GripperFrameTree
    t_robot_world = base_registration.robot_from_world
    observations: list[FrameTrackingObservation] = []
    for k in range(n):
        t_k = float(stamps[k])
        r_tcp: dict[str, np.ndarray | None] = {}
        w_body: dict[str, np.ndarray | None] = {}
        at_body: dict[str, np.ndarray | None] = {}
        imu_p: dict[str, np.ndarray | None] = {}
        conf_map: dict[str, float] = {}
        st_map: dict[str, TrackingState] = {}
        val_map: dict[str, bool] = {}
        rep_map: dict[str, float | None] = {}
        vis_map: dict[str, list[int]] = {}
        raw_wrist: dict[str, np.ndarray | None] = {}
        table_tcp = dict.fromkeys(active_sides)
        table_wrist = dict.fromkeys(active_sides)
        wrist_tcp = dict.fromkeys(active_sides)
        bones = mocopi_bones_series[k] if mocopi_bones_series is not None else {}
        table_bones = {key: table_from_mocopi @ bone for key, bone in bones.items()} if table_from_mocopi is not None else {}

        for s in active_sides:
            fst = fused_by_side[s][k]
            est = tag_estimates[s][k]
            w_body[s] = fst.world_from_body
            at_body[s] = est.world_from_body
            imu_p[s] = imu_pred_only_by_side[s][k]
            conf_map[s] = fst.confidence
            st_map[s] = fst.state
            val_map[s] = fst.valid and not cam_monitors[k].get("camera_moved", False)
            if cam_monitors[k].get("camera_moved", False):
                st_map[s] = TrackingState.TRACKING_LOST
            rep_map[s] = fst.reprojection_rmse_px
            vis_map[s] = fst.visible_marker_ids
            if val_map[s] and fst.world_from_body is not None:
                world_tcp = trees[s].world_tcp_from_body(fst.world_from_body)
                table_tcp[s] = world_tcp
                r_tcp[s] = validate_pose(t_robot_world @ world_tcp)
            else:
                r_tcp[s] = None
            raw_wrist[s] = bones.get(BONES[s])
            table_wrist[s] = table_bones.get(BONES[s])
            if table_wrist[s] is not None and table_tcp[s] is not None:
                wrist_tcp[s] = inverse(table_wrist[s]) @ table_tcp[s]

        observations.append(
            FrameTrackingObservation(
                timestamp_s=t_k,
                robot_from_tcp=r_tcp,
                world_from_body=w_body,
                apriltag_body=at_body,
                imu_prediction_body=imu_p,
                mocopi_raw_wrist=raw_wrist,
                confidence=conf_map,
                state=st_map,
                valid=val_map,
                reprojection_rmse_px=rep_map,
                visible_marker_ids=vis_map,
                camera_monitor=cam_monitors[k],
                mocopi_bones={key: t_robot_world @ bone for key, bone in table_bones.items()}
                if mode == "mode_e_apriltag_imu_mocopi" else {},
                jaw_cad_deg={
                    s: float(jaw_cad_deg_series[s][k])
                    for s in active_sides
                    if jaw_cad_deg_series and s in jaw_cad_deg_series and jaw_cad_deg_series[s][k] is not None
                },
                table_from_tcp=table_tcp,
                table_from_wrist=table_wrist,
                wrist_from_tcp=wrist_tcp,
            )
        )
    return observations
