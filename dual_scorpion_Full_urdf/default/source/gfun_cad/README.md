# G-Fun S-series frame, SGF-0265 connector, and fixed-angle C270 cradle

Fusion `scorpion` v28, based on the original `v17` assembly. The per-body STL inputs here use millimetres in native `base_link` coordinates. The editable 19 mm S-series frame sketches and extrusions are in Fusion (`GFun_frame`), while `base`, `Joint0_mount_R`, `Joint0_mount_L`, and all articulated arm, motor, gripper, and wrist-camera parts retain their exact original geometry, origins, and transforms. The C270 mount (`C270_frame_mount` + `C270_head_cap` + `C270_clamp_cap`) clamps onto the Ø19 mm crossbar and cradles the unmodified Logicool C270 camera pod directly at a fixed downward pitch of **68.16°**.

## Frame and connector fit

| Item | Source | Dimension or result |
| --- | --- | --- |
| Frame profile (`SGF-0044` / `SGF-0045` / `GFF-400`) | SUS Green Frame S catalog (p. 104) & G-Fun drawing | Ø19 mm outer, Ø16 mm inner bore, 4-groove S-series profile, 0.20 kg/m |
| Frame lengths | Assembly specification | 450 mm upright (`SGF-0044`, 0.090 kg) and 300 mm crossbar (`SGF-0045`, 0.060 kg) |
| Connector (`SGF-0265` / `GFJ-211`) | G-Fun SGF-0265 drawing | S-series 19 mm inner connector, 32.3 mm overall, 31.8 mm saddle-to-shoulder, 16.3 mm expanding plug, M5 × 12 screw + M5 nut, 19 g |
| `base` socket (unmodified) | Fusion & STEP | Ø19.4 mm bore with 2 anti-rotation keys (Z = 5.885..46.017 mm); 0.000 mm³ radial overlap at −1° rotation; 874.49 mm³ axial overlap below socket floor (Z = −5.835..+5.885 mm) |
| `Joint0_mount_R` / `L` sockets (unmodified) | Fusion & STEP | Ø19.6 mm bore with 2 anti-rotation keys (X = ±100.15..±139.41 mm); 1.72 mm³ key-edge touch on right mount; 1581.41 mm³ axial overlap beyond left socket floor (X = −160.59..−139.41 mm) |
| `SGF-0265` vs frame | Fusion boolean evaluation | 0.000 mm³ overlap on both upright and crossbar (with 0.055 mm expanding-plug radial relief) |

Note: An earlier draft referenced `SGF-0004` (28 mm N-series), which does not match `SGF-0265` (S-series Ø19 mm) or the Ø19.4 mm / Ø19.6 mm sockets on `base` and `Joint0_mount_R`/`L`. Using the S-series Ø19 mm profile (`SGF-0044` / `SGF-0045` / `GFF-400`) matches the connector and socket cross-sections cleanly without modifying any protected part. Small radii, internal jaw contact curves, and fastener mass splits remain engineering estimates. [SGF-0044](https://store.g-fun.jp/item/detail.php?ItemNo=SGF-0044) · [SGF-0265](https://store.g-fun.jp/item/detail.php?ItemNo=SGF-0265)

## Fixed-angle C270 direct-capsule cradle

Instead of relying on the C270's loose monitor-bezel clip, the mount holds the **72.91 × 28.0 × 21.0 mm** camera capsule (`C270_housing`) directly in a fixed **68.16°** U-yoke cradle with **no disassembly required**:

- **Crossbar saddle (`C270_frame_mount` + `C270_clamp_cap`)**: Clamps onto the Ø19 mm `SGF_0045_crossbar` at X = 24.0–48.0 mm (clearing `SGF-0265` at X ≤ 8.61 mm by 15.4 mm), with 0.15 mm radial bore clearance, two anti-rotation ribs at 44°/134°, 0.50 mm split gap, two Ø3.4 mm M3 bolt holes, top SHCS counterbores with ≥ 88 mm vertical tool clearance, and bottom M3 hex nut pockets.
- **U-yoke cradle & upper clamping cap (`C270_head_cap`)**: Left and right outer cradle wings (`X = −33.5..−11.5 mm` and `+35.5..+59.5 mm`) engage the rounded `R = 8 mm` capsule ends (`0.25 mm` pocket clearance, outer front corner retaining lips clear of the central `47 mm` window for lens, LED, and mic) and lock from above via `C270_head_cap` with two external M3 wing bolts (`X = −28.5` / `+54.5 mm`, 1.0 mm clamping gap, captive M3 hex nut pockets). The wide `47 mm` open central bay clears both `C270_clip` (`X = −2..+30 mm`) and the rear USB cable cleanly into a rear stem cable-tie lug (`0.000 mm³` CAD overlap across all parts).
- **Camera pose & FOV**: Lens fixed at `(0, 17, 584) mm` in `base_link`, pitched **68.16°** downward toward `(0, 225, 65) mm` (Logicool C270 55° diagonal FOV; 1280 × 720 16:9 HFOV 48.81°, VFOV 28.63°, framing tabletop `Y ≈ 97–462 mm` with 93.6% sampled tabletop gripper coverage and +12.3° crossbar clearance). Hardware fit, printed clamp torque, vibration, and optical calibration remain unverified on physical hardware. [Logicool C270](https://www.logicool.co.jp/ja-jp/shop/p/c270-hd-webcam)

The 3D-printable STL files (`C270_frame_mount.stl`, `C270_clamp_cap.stl`, `C270_head_cap.stl`) are in [the options folder](../../../../dual_scorpion_3d_printer_parts/option/), checked as single closed shells with 0 non-manifold edges in [print_validation.json](print_validation.json). Corresponding STEP exports are in [STEP/follower](../../../../STEP/follower/).

## Regenerate from the Fusion meshes

From `dual_scorpion_Full_urdf`, run:

```sh
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy default/source/gfun_cad/rebuild.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py --check
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py --check
```
