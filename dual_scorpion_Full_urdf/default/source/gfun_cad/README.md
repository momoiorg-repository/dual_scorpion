# G-Fun S-series frame, SGF-0265 connector, and 1-piece snap-on C270 hinge mount

Fusion `scorpion` v30, based on the original `v17` assembly. The per-body STL inputs here use millimetres in native `base_link` coordinates. The editable 19 mm S-series frame sketches and extrusions are in Fusion (`GFun_frame`), while `base`, `Joint0_mount_R`, `Joint0_mount_L`, and all articulated arm, motor, gripper, and wrist-camera parts retain their exact original geometry, origins, and transforms. The C270 mount is a **single 3D-printed piece (`C270_frame_mount`)** that snaps directly onto the center of the Ø19 mm crossbar without screws and engages the real C270's rear `7.6 mm` hinge barrel after removing the stock monitor clip.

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

## 1-piece screwless snap-on C270 hinge mount

- **Center screwless crossbar snap clamp (`X = −21.0..+21.0 mm`)**: Two compliant 236° C-jaws (`X = −21.0..−11.5 mm` and `+9.5..+21.0 mm`, `9.58 mm` bore radius, `3.2 mm` wall thickness, `16.92 mm` chamfered bottom opening) straddle `SGF-0265` cleanly over the top of `SGF_0045_crossbar` and snap straight down onto the Ø19 mm tube without bolts or nuts. Dual internal groove keys at 44°/134° prevent rotation.
- **Centered C270 housing (`72.91 × 31.91 × 20.3 mm` head) & direct `8.4 mm` hinge clevis (`X = −8.0..+8.0 mm`)**: Photo-calibrated from official Logicool C270 orthographic front/side images and hardware teardown references, with the camera head centered at `X = 0`, the front recessed bezel + circular lens aperture at `X = +17.0 mm` (viewer's left when facing the lens), a `36 mm` rear groove containing the `7.6 mm` wide / `Ø7.8 mm` center hinge barrel, and the USB cable boot exiting at `X = −22.5 mm` behind the `logi` side. After prying the two side caps and pushing out the stock hinge pin to detach the monitor clip, the C270's center hinge barrel slides straight into the `8.4 mm` clevis slot (`3.8 mm` thick ears, `Ø3.25 mm` through-bore with M3 hex nut pocket and screw-head recess) — **both the original C270 hinge pin + small retaining screw and a standard M3 × 20 mm screw + nut** fit cleanly.
- **Fixed 68.16° angle lock & USB routing**: A contoured rear cradle + upper slot shelf behind the rear dome locks the camera housing at **68.16°** downward pitch while keeping the `-X` USB cable exit (`X = −22.5 mm`) completely unobstructed and routing down into a side C-clip on the pillar. All CAD overlaps (`C270_housing`, crossbar, upright, `SGF-0265`) measure `0.000 mm³`.
- **Camera pose & FOV**: Optical frame fixed at the physical lens position `(17, 17, 584) mm` in `base_link`, pitched **68.16°** downward toward `(17, 225, 65) mm` (Logicool C270 55° diagonal FOV; 1280 × 720 16:9 HFOV 48.81°, VFOV 28.63°, framing the tabletop gripper workspace with +12.3° crossbar clearance). Hardware fit, snap-fit fatigue/print layer orientation, vibration, and optical calibration remain unverified on physical hardware. [Logicool C270](https://www.logicool.co.jp/ja-jp/shop/p/c270-hd-webcam)

The single 3D-printable STL file (`C270_frame_mount.stl`) is in [the options folder](../../../../dual_scorpion_3d_printer_parts/option/), checked as a single closed shell with 0 non-manifold edges in [print_validation.json](print_validation.json). Corresponding STEP exports are in [STEP/follower](../../../../STEP/follower/).

## Regenerate from the Fusion meshes

From `dual_scorpion_Full_urdf`, run:

```sh
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy default/source/gfun_cad/rebuild.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py --check
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py --check
```
