"""Offline unit tests for Phase 1 root-cause audit and zero-offset isolation."""

import numpy as np
from scipy.spatial.transform import Rotation
from telegrip.mocopi.dataset.root_cause_audit import (
    OFFSET_MODES,
    build_offset_comparison_calibration,
    compute_tcp_with_offset_mode,
    compute_trajectory_metrics,
    direction_agreement,
)


def _synthetic_bones(n=40):
    rows = []
    for i in range(n):
        t = i / max(n - 1, 1)
        # Rotate wrist smoothly while translating in world +Y/-X
        rot_l = Rotation.from_euler("xyz", [10 * t, 25 * t, -20 * t], degrees=True).as_matrix()
        rot_r = Rotation.from_euler("xyz", [-10 * t, 20 * t, 25 * t], degrees=True).as_matrix()
        tf_l = np.eye(4)
        tf_l[:3, :3] = rot_l
        tf_l[:3, 3] = [0.20 + 0.15 * t, 0.20 - 0.12 * t, 0.95 + 0.03 * np.sin(np.pi * t)]
        tf_r = np.eye(4)
        tf_r[:3, :3] = rot_r
        tf_r[:3, 3] = [0.20 + 0.12 * t, -0.20 + 0.15 * t, 0.95 + 0.04 * np.sin(np.pi * t)]
        sh_l = np.eye(4)
        sh_l[:3, 3] = [0.0, 0.20, 1.35]
        sh_r = np.eye(4)
        sh_r[:3, 3] = [0.0, -0.20, 1.35]
        rows.append({"12": sh_l, "16": sh_r, "14": tf_l, "18": tf_r})
    return rows


def _base_calibration():
    return {
        "method": "with_camera_table",
        "registration": {"mode": "neutral_pose", "pose_preset": "forward_cam_up"},
        "robot_from_world": np.eye(4).tolist(),
        "sides": {
            "left": {
                "tcp_to_contact_m": [0.033, 0.080, -0.017],
                "source_from_tcp": np.block(
                    [[np.eye(3), np.array([[-0.09], [-0.20], [0.01]])], [np.zeros((1, 3)), np.ones((1, 1))]]
                ).tolist(),
                "pivot": {
                    "mode": "pivot",
                    "offset_m": [-0.04, -0.15, -0.03],
                },
            },
            "right": {
                "tcp_to_contact_m": [-0.033, 0.080, -0.017],
                "source_from_tcp": np.block(
                    [[np.eye(3), np.array([[-0.06], [0.14], [-0.09]])], [np.zeros((1, 3)), np.ones((1, 1))]]
                ).tolist(),
                "pivot": {
                    "mode": "pivot",
                    "offset_m": [-0.01, 0.11, -0.03],
                },
            },
        },
    }


def test_zero_offset_mode_guarantees_no_hidden_translation_leak():
    base = _base_calibration()
    zero = build_offset_comparison_calibration(base, "zero_offset")
    for side in ("left", "right"):
        prof = zero["sides"][side]
        assert prof["tcp_to_contact_m"] == [0.0, 0.0, 0.0]
        assert prof["pivot"]["offset_m"] == [0.0, 0.0, 0.0]
        assert prof["pivot"]["wrist_to_tcp_in_tcp_m"] == [0.0, 0.0, 0.0]
        assert np.allclose(np.asarray(prof["source_from_tcp"])[:3, 3], 0.0)

    bones = _synthetic_bones()
    res = compute_tcp_with_offset_mode(bones, base, "zero_offset", shared_world_frame=True)
    assert res["diagnostic_only"] is True
    assert res["rw_left_right_offset_mm"] == 0.0
    for side in ("left", "right"):
        assert np.allclose(res["sides"][side]["tf_translation_mm"], 0.0)
        # With zero offset and pure rigid world frame, TCP span must equal world-rotated wrist span!
        wrist_pts = np.asarray([b["14" if side == "left" else "18"][:3, 3] for b in bones])
        wrist_metrics = compute_trajectory_metrics(wrist_pts)
        tcp_metrics = res["sides"][side]["trajectory_metrics"]
        assert np.isclose(tcp_metrics["path_length_3d_mm"], wrist_metrics["path_length_3d_mm"], atol=1e-5)
        assert np.isclose(tcp_metrics["max_pairwise_xy_mm"], wrist_metrics["max_pairwise_xy_mm"], atol=1e-5)


def test_all_five_offset_modes_and_direction_agreement():
    base = _base_calibration()
    bones = _synthetic_bones()
    offsets = {"left": [0.003, 0.02, 0.01], "right": [-0.003, 0.02, 0.01]}
    results = {mode: compute_tcp_with_offset_mode(
        bones, base, mode, cad_wrist_to_tcp_m=offsets, measured_wrist_to_tcp_m=offsets,
        marker_wrist_to_tcp_m=offsets,
    ) for mode in OFFSET_MODES}
    assert set(results) == set(OFFSET_MODES)
    # Existing bogus 20cm pivot diverges sharply from zero_offset wrist motion
    assert results["existing_pivot"]["sides"]["left"]["tf_translation_mm"] != [0.0, 0.0, 0.0]
    pts_a = np.asarray([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    pts_b = np.asarray([[0.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [-2.0, 0.0, 0.0]])
    agr = direction_agreement(pts_a, pts_b)
    assert np.isclose(agr["xy"]["mean_cosine"], -1.0)
    assert np.isclose(agr["xy"]["reversed_fraction"], 1.0)
