# G-Fun S-series frame, SGF-0265 connector, and indexed C270 mount

Fusion `scorpion` v25, based on the original `v17` assembly. The per-body STL inputs here use millimetres in native `base_link` coordinates. The editable 19 mm S-series frame sketches and extrusions are in Fusion (`GFun_frame`), while `base`, `Joint0_mount_R`, `Joint0_mount_L`, and all articulated arm, motor, gripper, and wrist-camera parts retain their exact original geometry, origins, and transforms. The C270 fork and indexed clip perch follow `PRINT_Head_C270_Mast` and `ALT_PRINT_C270_Clip_Perch_Head` in `semi_scorpion` v103, paired with a compact 19 mm crossbar saddle and lower clamp cap.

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

## C270 mount

The compact two-piece saddle (`C270_frame_mount` + `C270_clamp_cap`) clamps onto the Ø19 mm `SGF_0045_crossbar` at X = 24.0–48.0 mm (clearing `SGF-0265` at X ≤ 8.61 mm by 15.4 mm for hex wrench and USB cable access). Two internal anti-rotation ribs engage the crossbar's upper grooves with 0.15 mm radial bore clearance, a 0.50 mm clamping split gap, two Ø3.4 mm M3 bolt holes, top SHCS counterbores, and bottom M3 hex nut pockets. Local cheek reliefs on the upper fork clear the `C270_indexed_perch` across `-15°`, `0°`, and `+15°` index positions with 0.000 mm³ CAD overlap.

The webcam housing and stock clip represent the Logicool C270 (72.91 × 31.91 × 66.64 mm with clip, 75 g lumped mass, 55° diagonal FOV, 1280 × 720 at 30 fps, 1.5 m USB cable). At nominal `0°`, the lens is at (0, 17, 584) mm in `base_link`, pitched 68.16° downward toward (0, 225, 65) mm (16:9 HFOV 48.81°, VFOV 28.63°), framing both grippers and wrists across `neutral`, `reach`, `retract`, and `fusion_current` poses. Hardware fit, printed clamp torque, cable strain relief, vibration, and optical calibration remain unverified on physical hardware. [Logicool C270](https://www.logicool.co.jp/ja-jp/shop/p/c270-hd-webcam)

The 3D-printable STL files (`C270_frame_mount.stl`, `C270_clamp_cap.stl`, `C270_indexed_perch.stl`) are in [the options folder](../../../../dual_scorpion_3d_printer_parts/option/), checked as single closed shells with 0 non-manifold edges in [print_validation.json](print_validation.json). Corresponding STEP exports are in [STEP/follower](../../../../STEP/follower/).

## Regenerate from the Fusion meshes

From `dual_scorpion_Full_urdf`, run:

```sh
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy default/source/gfun_cad/rebuild.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py --check
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py --check
```
