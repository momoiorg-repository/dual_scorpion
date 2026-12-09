"""Actual-size printable AprilTag (tag36h11) & ChArUco PNG/SVG/PDF generator + placement guide."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape

import cv2
import matplotlib
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from PIL import Image

from .board_config import MarkerBoardConfig, build_default_cad_marker_config, marker_pixel_budget

matplotlib.use("Agg")

MM_PER_INCH = 25.4
A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0


def render_tag36h11_bitgrid(marker_id: int, family: str = "tag36h11") -> np.ndarray:
    """Return the bits within a marker's black border."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, f"DICT_APRILTAG_{family.removeprefix('tag')}"))
    raw = cv2.aruco.generateImageMarker(dictionary, int(marker_id), 10 * (dictionary.markerSize + 2), borderBits=1)
    cells = raw[5::10, 5::10]
    return (cells > 127).astype(np.uint8) * 255


def save_marker_png(
    marker_id: int,
    size_m: float,
    output_path: str | Path,
    *,
    dpi: int = 300,
    quiet_cells: int = 1,
    include_cut_border: bool = True,
    family: str = "tag36h11",
) -> Path:
    """Save an actual-size PNG where the outer black tag border equals ``size_m`` at ``dpi``."""
    grid = render_tag36h11_bitgrid(marker_id, family)
    n_cells = grid.shape[0]
    size_mm = size_m * 1000.0
    px_per_mm = dpi / MM_PER_INCH
    tag_px = max(80, int(round(size_mm * px_per_mm)))
    # Make cell size exact integer multiple for crisp edges
    cell_px = max(8, int(round(tag_px / n_cells)))
    exact_tag_px = cell_px * n_cells
    effective_dpi = exact_tag_px / (size_mm / MM_PER_INCH)
    quiet_px = cell_px * quiet_cells
    full_px = exact_tag_px + 2 * quiet_px

    canvas = np.full((full_px, full_px), 255, dtype=np.uint8)
    tag_img = np.kron(grid, np.ones((cell_px, cell_px), dtype=np.uint8))
    canvas[quiet_px : quiet_px + exact_tag_px, quiet_px : quiet_px + exact_tag_px] = tag_img
    if include_cut_border:
        canvas[0, :] = 190
        canvas[-1, :] = 190
        canvas[:, 0] = 190
        canvas[:, -1] = 190

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(canvas, mode="L").save(out, dpi=(effective_dpi, effective_dpi))
    return out


def save_marker_svg(
    marker_id: int,
    size_m: float,
    output_path: str | Path,
    *,
    quiet_cells: int = 1,
    label: str = "",
    family: str = "tag36h11",
) -> Path:
    """Save a crisp vector SVG with physical millimeter dimensions."""
    grid = render_tag36h11_bitgrid(marker_id, family)
    n_cells = grid.shape[0]
    size_mm = size_m * 1000.0
    cell_mm = size_mm / n_cells
    quiet_mm = quiet_cells * cell_mm
    total_mm = size_mm + 2 * quiet_mm
    footer_mm = 7.0 if label else 0.0

    rects = []
    for r in range(n_cells):
        for c in range(n_cells):
            if grid[r, c] == 0:
                x = quiet_mm + c * cell_mm
                y = quiet_mm + r * cell_mm
                rects.append(
                    f'<rect x="{x:.4f}" y="{y:.4f}" width="{cell_mm + 0.001:.4f}" height="{cell_mm + 0.001:.4f}" fill="#000000"/>'
                )

    svg = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{total_mm:.3f}mm" height="{total_mm + footer_mm:.3f}mm" viewBox="0 0 {total_mm:.3f} {total_mm + footer_mm:.3f}">',
        f'  <rect x="0" y="0" width="{total_mm:.3f}" height="{total_mm + footer_mm:.3f}" fill="#ffffff"/>',
        f'  <rect x="0.1" y="0.1" width="{total_mm - 0.2:.3f}" height="{total_mm - 0.2:.3f}" fill="none" stroke="#bbbbbb" stroke-width="0.2" stroke-dasharray="1.5,1.5"/>',
        *["  " + line for line in rects],
    ]
    if label:
        svg.append(
            f'  <text x="{total_mm / 2:.3f}" y="{total_mm + 4.8:.3f}" font-family="sans-serif" font-size="3.2" text-anchor="middle" fill="#222222">{escape(label)}</text>'
        )
    svg.append("</svg>\n")
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(svg), encoding="utf-8")
    return out


def _draw_tag_in_mm_axes(ax, x_mm: float, y_mm: float, size_mm: float, marker_id: int, title: str, family: str) -> None:
    """Draw an exact-dimension black-bordered tag36h11 marker at (x_mm, y_mm) in an A4 mm-axis figure."""
    grid = render_tag36h11_bitgrid(marker_id, family)
    n = grid.shape[0]
    cell = size_mm / n
    quiet = cell
    # Outer cut guide (outside white quiet zone)
    ax.add_patch(
        Rectangle(
            (x_mm - quiet, y_mm - quiet),
            size_mm + 2 * quiet,
            size_mm + 2 * quiet,
            fill=True,
            facecolor="#ffffff",
            edgecolor="#9ca3af",
            linestyle="--",
            linewidth=0.6,
        )
    )
    # Render black cells (note matplotlib y goes upward, grid row 0 is top!)
    for r in range(n):
        for c in range(n):
            if grid[r, c] == 0:
                ax.add_patch(
                    Rectangle(
                        (x_mm + c * cell, y_mm + (n - 1 - r) * cell),
                        cell,
                        cell,
                        facecolor="#000000",
                        edgecolor="none",
                    )
                )
    # Center crosshair outside border for ruler alignment
    cx, cy = x_mm + 0.5 * size_mm, y_mm + 0.5 * size_mm
    ax.plot([x_mm - quiet - 3, x_mm - quiet - 0.5], [cy, cy], color="#ef4444", linewidth=0.5)
    ax.plot([x_mm + size_mm + quiet + 0.5, x_mm + size_mm + quiet + 3], [cy, cy], color="#ef4444", linewidth=0.5)
    ax.plot([cx, cx], [y_mm - quiet - 3, y_mm - quiet - 0.5], color="#ef4444", linewidth=0.5)
    ax.plot([cx, cx], [y_mm + size_mm + quiet + 0.5, y_mm + size_mm + quiet + 3], color="#ef4444", linewidth=0.5)
    ax.text(
        cx,
        y_mm - quiet - 4.5,
        f"ID {marker_id} · {size_mm:.1f} mm ({title})",
        ha="center",
        va="top",
        fontsize=7.5,
        color="#111827",
    )


def _draw_100mm_ruler(ax, x_mm: float, y_mm: float) -> None:
    ax.plot([x_mm, x_mm + 100.0], [y_mm, y_mm], color="#000000", linewidth=1.2)
    for mm in range(101):
        h = 5.0 if mm % 10 == 0 else 3.2 if mm % 5 == 0 else 1.8
        ax.plot([x_mm + mm, x_mm + mm], [y_mm, y_mm + h], color="#000000", linewidth=0.7 if mm % 5 == 0 else 0.4)
        if mm % 10 == 0:
            ax.text(x_mm + mm, y_mm + 6.2, f"{mm}", ha="center", va="bottom", fontsize=7)
    ax.text(
        x_mm + 50.0,
        y_mm - 3.5,
        "100.0 mm Calibration Ruler — Verify with a physical ruler after printing (DO NOT SCALE / 100% Actual Size)",
        ha="center",
        va="top",
        fontsize=8,
        fontweight="bold",
        color="#b91c1c",
    )


def _a4_axes(*, landscape: bool = False):
    w, h = (A4_HEIGHT_MM, A4_WIDTH_MM) if landscape else (A4_WIDTH_MM, A4_HEIGHT_MM)
    fig = Figure(figsize=(w / MM_PER_INCH, h / MM_PER_INCH))
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, w)
    ax.set_ylim(0.0, h)
    ax.set_axis_off()
    return fig, ax


def generate_charuco_assets(
    output_dir: str | Path,
    *,
    squares_x: int = 7,
    squares_y: int = 5,
    square_length_m: float = 0.030,
    marker_length_m: float = 0.022,
    dpi: int = 300,
) -> dict[str, str]:
    """Generate actual-size printable ChArUco calibration board PNG/SVG/PDF."""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    board = cv2.aruco.CharucoBoard((squares_x, squares_y), square_length_m, marker_length_m, dictionary)
    w_mm = squares_x * square_length_m * 1000.0
    h_mm = squares_y * square_length_m * 1000.0
    px_per_mm = dpi / MM_PER_INCH
    img_w = int(round(w_mm * px_per_mm))
    img_h = int(round(h_mm * px_per_mm))
    board_img = board.generateImage((img_w, img_h), marginSize=0, borderBits=1)

    png_path = out / "charuco_7x5_30mm_tag36h11.png"
    Image.fromarray(board_img, mode="L").save(png_path, dpi=(dpi, dpi))

    pdf_path = out / "charuco_7x5_30mm_tag36h11_a4.pdf"
    with PdfPages(pdf_path) as pdf:
        fig, ax = _a4_axes(landscape=True)
        ax.text(
            15.0,
            197.0,
            f"Dual Scorpion ChArUco Camera Calibration Board ({squares_x}x{squares_y}, square={square_length_m*1000:.0f}mm, marker={marker_length_m*1000:.0f}mm, tag36h11)",
            fontsize=10,
            fontweight="bold",
        )
        ax.text(
            15.0,
            190.0,
            "Print at 100% Actual Size (No Scaling). Mount on a rigid flat surface and verify with the 100 mm ruler below.",
            fontsize=8.5,
            color="#b91c1c",
        )
        _draw_100mm_ruler(ax, 15.0, 173.0)
        left = (A4_HEIGHT_MM - w_mm) * 0.5
        bottom = 10.0
        ax.imshow(board_img, cmap="gray", extent=(left, left + w_mm, bottom, bottom + h_mm), origin="upper")
        pdf.savefig(fig, dpi=dpi)

    return {
        "charuco_png": str(png_path),
        "charuco_pdf": str(pdf_path),
        "squares": [squares_x, squares_y],
        "square_m": square_length_m,
        "marker_m": marker_length_m,
    }


def _draw_placement_diagram(ax, board: MarkerBoardConfig) -> None:
    """Draw a schematic placement guide for Left/Right HumanGripper and Table World."""
    ax.text(105.0, 200.0, "Marker Placement & Coordinate Diagram", ha="center", fontsize=11, fontweight="bold")
    # Table diagram (top-down)
    ax.add_patch(Rectangle((40.0, 115.0), 130.0, 72.0, facecolor="#f8fafc", edgecolor="#334155", linewidth=1.2))
    ax.text(105.0, 181.0, "Table World (+X Right, +Y Forward, +Z Up)", ha="center", fontsize=8.5, fontweight="bold")
    table = board.markers_for("world")
    positions = np.array([m.body_from_marker[:2, 3] for m in table], dtype=float).reshape(-1, 2)
    if table:
        center = (positions.max(axis=0) + positions.min(axis=0)) / 2
        extent = np.maximum(np.ptp(positions, axis=0), 1e-8)
        positions = [105.0, 147.5] + (positions - center) * min(106.0 / extent[0], 41.0 / extent[1])
    for marker, (px, py) in zip(table, positions, strict=True):
        ax.add_patch(Rectangle((px - 5, py - 5), 10, 10, facecolor="#111827"))
        ax.text(px, py - 8.5, f"ID {marker.marker_id}", ha="center", fontsize=7)
    ax.annotate("", xy=(125, 148), xytext=(105, 148), arrowprops={"arrowstyle": "->", "color": "#dc2626", "lw": 1.5})
    ax.annotate("", xy=(105, 166), xytext=(105, 148), arrowprops={"arrowstyle": "->", "color": "#16a34a", "lw": 1.5})
    ax.text(127, 147, "+X", color="#dc2626", fontsize=7.5, fontweight="bold")
    ax.text(105, 168, "+Y", color="#16a34a", ha="center", fontsize=7.5, fontweight="bold")
    ax.text(105, 140, "X/Y directions", ha="center", fontsize=7, color="#475569")

    # Left & Right HumanGripper schematic
    for x0, side in ((25.0, "left"), (118.0, "right")):
        ax.add_patch(Rectangle((x0, 22.0), 67.0, 82.0, facecolor="#f1f5f9", edgecolor="#475569", linewidth=1.0))
        ax.text(x0 + 33.5, 98.0, f"{side.title()} HumanGripper", ha="center", fontsize=8.5, fontweight="bold")
        for idx, marker in enumerate(board.markers_for(side, include_moving=True)):
            placement = marker.placement_label.removeprefix(f"{side} ").split(" (", 1)[0]
            line = f"ID {marker.marker_id}: {placement}"
            ax.text(x0 + 3.0, 86.0 - idx * 12.0, line, fontsize=6.6, color="#1e293b")


def generate_printable_pack(
    board: MarkerBoardConfig | None = None,
    output_dir: str | Path = "assets/apriltags",
    *,
    dpi: int = 300,
) -> dict[str, Any]:
    """Generate all individual PNG/SVG markers, ChArUco board, placement guide, and actual-size A4 PDF."""
    board = board or build_default_cad_marker_config()
    board.validate()
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    png_dir = out / "png"
    svg_dir = out / "svg"
    png_dir.mkdir(exist_ok=True)
    svg_dir.mkdir(exist_ok=True)

    active_markers = [marker for marker in board.markers if marker.enabled]
    manifest_rows = []
    for m in active_markers:
        size_mm = m.size_m * 1000.0
        tag_name = f"{m.family}_id{m.marker_id:03d}_{m.target}_{size_mm:.0f}mm"
        p_png = save_marker_png(m.marker_id, m.size_m, png_dir / f"{tag_name}.png", dpi=dpi, family=m.family)
        p_svg = save_marker_svg(
            m.marker_id,
            m.size_m,
            svg_dir / f"{tag_name}.svg",
            label=f"ID {m.marker_id} · {m.target} · {size_mm:.0f}mm",
            family=m.family,
        )
        budget_640 = marker_pixel_budget(m.size_m, 758.0, 0.55)
        budget_1280 = marker_pixel_budget(m.size_m, 1516.0, 0.55)
        manifest_rows.append(
            {
                "marker_id": m.marker_id,
                "family": m.family,
                "target": m.target,
                "rigidity": m.rigidity,
                "black_border_size_mm": round(size_mm, 2),
                "placement_label": m.placement_label,
                "png": str(p_png),
                "svg": str(p_svg),
                "pixel_budget_640x480_at_0.55m": budget_640,
                "pixel_budget_1280x720_at_0.55m": budget_1280,
            }
        )

    pdf_path = out / "dual_scorpion_apriltag_sheet_a4.pdf"
    with PdfPages(pdf_path) as pdf:
        # Page 1: Ruler, print instructions, inventory table, placement diagram
        fig, ax = _a4_axes()
        ax.text(105.0, 286.0, f"Dual Scorpion HumanGripper — Actual-Size AprilTag Sheet ({board.family})", ha="center", fontsize=12, fontweight="bold")
        ax.text(105.0, 278.0, "PRINT AT 100% ACTUAL SIZE (Disable 'Fit to Page' / 'Shrink to Printable Area').", ha="center", fontsize=9, fontweight="bold", color="#b91c1c")
        ax.text(105.0, 272.0, "Size definition = OUTER BLACK SQUARE BORDER (not including white quiet zone or dashed cut line).", ha="center", fontsize=8, color="#1f2937")
        _draw_100mm_ruler(ax, 55.0, 255.0)
        # Table summary
        ax.text(15.0, 240.0, "ID / Target / Rigidity / Black Border Size (mm) / Recommended Placement", fontsize=8, fontweight="bold")
        for idx, row in enumerate(manifest_rows[:12]):
            y = 233.0 - idx * 5.2
            ax.text(
                15.0,
                y,
                f"ID {row['marker_id']:3d} | {row['target']:5s} | {row['rigidity']:13s} | {row['black_border_size_mm']:5.1f} mm | {row['placement_label']}",
                fontsize=6.8,
                family="monospace",
            )
        _draw_placement_diagram(ax, board)
        pdf.savefig(fig, dpi=dpi)

        # Page 2: Enabled gripper markers
        fig, ax = _a4_axes()
        ax.text(105.0, 286.0, "Page 2: Left & Right HumanGripper AprilTags (100% Scale)", ha="center", fontsize=11, fontweight="bold")
        _draw_100mm_ruler(ax, 55.0, 268.0)
        gripper_markers = [m for m in active_markers if m.target in ("left", "right")]
        gx, gy = 25.0, 210.0
        row_h = 0.0
        for m in gripper_markers:
            smm = m.size_m * 1000.0
            if gx + smm + 18.0 > A4_WIDTH_MM - 15.0:
                gx = 25.0
                gy -= row_h + 24.0
                row_h = 0.0
            _draw_tag_in_mm_axes(ax, gx, gy, smm, m.marker_id, f"{m.target} {m.rigidity}", m.family)
            gx += smm + 26.0
            row_h = max(row_h, smm)
        pdf.savefig(fig, dpi=dpi)

        # Pages 3+: Table World markers, four per A4 page for the standard marker size
        world_markers = board.markers_for("world")
        for page_start in range(0, len(world_markers), 4):
            chunk = world_markers[page_start : page_start + 4]
            fig, ax = _a4_axes()
            ax.text(105.0, 286.0, "Table World Reference AprilTags (100% Scale)", ha="center", fontsize=11, fontweight="bold")
            _draw_100mm_ruler(ax, 55.0, 268.0)
            coords = [(25.0, 175.0), (118.0, 175.0), (25.0, 65.0), (118.0, 65.0)]
            for m, (x_mm, y_mm) in zip(chunk, coords, strict=False):
                _draw_tag_in_mm_axes(ax, x_mm, y_mm, m.size_m * 1000.0, m.marker_id, m.placement_label, m.family)
            pdf.savefig(fig, dpi=dpi)

    charuco_info = generate_charuco_assets(out, dpi=dpi)
    board_path = board.save(out / "apriltag_board_default.yaml")
    manifest = {
        "board_config": str(board_path),
        "pdf": str(pdf_path),
        "charuco": charuco_info,
        "markers": manifest_rows,
        "print_instructions": [
            "Print PDF at 100% scale (Actual Size, Do Not Scale / Fit to Page OFF).",
            "Measure the 100.0 mm ruler with a physical millimeter ruler; error must be < 0.5 mm.",
            "Measure the black square outer border of each cut marker and verify it matches the configured size_m.",
            "Leave at least 1 cell white border (quiet zone) around every marker.",
        ],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return manifest
