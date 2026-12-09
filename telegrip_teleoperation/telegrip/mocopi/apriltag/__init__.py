"""AprilTag tracking package for HumanGripper and shared Table World."""

from .board_config import (
    BOARD_SCHEMA,
    CAD_REVISION,
    MarkerBoardConfig,
    MarkerSpec,
    build_default_cad_marker_config,
    marker_corners_local,
    marker_frame_from_normal,
    marker_pixel_budget,
)
from .detector import (
    AprilTagDetector,
    SingleTagPnP,
    TagDetection,
    draw_detections_overlay,
    reprojection_rmse,
    solve_single_tag_pnp,
)
from .generator import (
    generate_charuco_assets,
    generate_printable_pack,
    render_tag36h11_bitgrid,
    save_marker_png,
    save_marker_svg,
)
from .pose_estimator import MultiMarkerEstimate, estimate_target_pose

__all__ = [
    "BOARD_SCHEMA",
    "CAD_REVISION",
    "AprilTagDetector",
    "MarkerBoardConfig",
    "MarkerSpec",
    "MultiMarkerEstimate",
    "SingleTagPnP",
    "TagDetection",
    "build_default_cad_marker_config",
    "draw_detections_overlay",
    "estimate_target_pose",
    "generate_charuco_assets",
    "generate_printable_pack",
    "marker_corners_local",
    "marker_frame_from_normal",
    "marker_pixel_budget",
    "render_tag36h11_bitgrid",
    "reprojection_rmse",
    "save_marker_png",
    "save_marker_svg",
    "solve_single_tag_pnp",
]
