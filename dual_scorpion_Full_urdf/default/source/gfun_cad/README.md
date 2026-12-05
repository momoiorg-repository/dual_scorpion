# G-Fun frame and indexed C270 fit study

Fusion `scorpion` v22, based on the live v17 assembly. The per-body STL inputs here use millimetres in the native `base_link` coordinates. The editable SGF-0004 sketches and extrusions are in Fusion. The archived simulated arm geometry keeps its original source and transforms. The C270 fork and clip perch reference the solid geometry of `PRINT_Head_C270_Mast` and `ALT_PRINT_C270_Clip_Perch_Head` in `semi_scorpion` v103. The mast and saddle were adapted for the Scorpion crossbar.

## Frame and connector fit

| Item | Source | Dimension or result |
| --- | --- | --- |
| SGF-0004 envelope | G-Fun drawing | 28 × 28 mm, 29.4 mm at the marked diagonal, Ø23 mm at the inner arc |
| SGF-0004 length | Assembly specification | 450 mm upright and 300 mm crossbar |
| SGF-0265 | G-Fun drawing | S-series. 19 mm saddle, 32.3 mm overall, M5 × 12 fastener |
| `base` socket | Fusion and existing STEP | About 19.3 mm across the main cavity at Z = 20 mm |
| Shoulder seats | Fusion | Ø24.10 mm outside the insertion boss and Ø19.40 mm inside the bore, on the same axis used by the existing crossbar |
| Base and shoulder intersections | Fusion boolean evaluation | Base/upright 5369.4 mm³, right shoulder/crossbar 776.8 mm³, left shoulder/crossbar 1717.9 mm³ |

The full-size SGF-0004 rail intersects the protected solids in this CAD assembly. At X = ±120 mm, the rail wraps around the shoulder boss. Its Ø23 mm inner arc intrudes about 0.55 mm radially into the Ø24.10 mm boss. Sampled rotation about the frame axis still leaves an overlap. At the left end the crossbar extends over the shoulder's closed section past X = −146.66 mm. The base socket surrounds the modeled rail at Z = 20 mm. These results describe this Fusion and STEP geometry. The existing assembly was reported to fit the physical rail. The fit documented here therefore remains unresolved. See [the exact overlap readback](fit_readback.json), [measured faces](mounting_faces.json) and [sampled sections](section_fit.json).

The extrusion profile was traced from the official drawing with the external dimensions calibrated. Small radii, the split jaw's hidden surfaces, screw clearances and individual fastener masses are estimates. The specified S-series jaw does not establish retention in the modeled N-series bore. [SGF-0004 drawing](https://store.g-fun.jp/products/img/SGF-0004_03.jpg) · [SGF-0265 drawing](https://store.g-fun.jp/products/img/SGF-0265_03.jpg)

## C270

The two-part saddle closes around the crossbar using two 3.4 mm mounting holes and M3 nut pockets. The upper saddle carries a fork and a removable indexed clip perch with a separate pivot and index hole. The nominal indexed position is clear in CAD. The adjacent ±15° positions collide with the adapted fork, so this build supports the nominal lock position. See [the angle sweep](index_position_fit.json). The webcam housing and its stock clip are proxy solids. The specification gives a 72.91 × 31.91 × 66.64 mm envelope with clip, 75 g mass, 55° diagonal field of view and up to 1280 × 720 at 30 fps. Cable length is 1.5 m. Cable exit geometry, connector clearance, clip preload, printed strength and vibration remain to be checked on hardware. [Logicool C270](https://www.logicool.co.jp/ja-jp/shop/p/c270-hd-webcam)

The nominal lens is at (0, 17, 584) mm in `base_link`, aimed down 68.16° toward (0, 225, 65) mm. At 16:9, the horizontal and vertical nominal fields of view are 48.81° and 28.63°. The tabletop plane was extended from the base seating face. The footprint spans approximately Y = 97–464 mm and widens from 540 to 664 mm. Both grippers were visible in four sampled MuJoCo poses. Full workspace coverage and the effective FOV in cropped 4:3 modes remain unknown. See [frustum measurements](frustum.json).

The printed pieces are `C270_frame_mount.stl`, `C270_clamp_cap.stl` and `C270_indexed_perch.stl` in [the options folder](../../../../dual_scorpion_3d_printer_parts/option/). The oriented meshes place the saddle split face and the side of the perch on the build plate. Inspect support placement under the saddle opening and mast overhang, and clear the 3.4 mm bores before assembly. STL topology and dimensions were checked using [the mesh readback](print_validation.json). The STEP assembly and camera parts are under [STEP/follower](../../../../STEP/follower/).

## Regenerate from the Fusion meshes

From the directory `dual_scorpion_Full_urdf`, run these commands in sequence.

```sh
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy default/source/gfun_cad/rebuild.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py
uv run --no-project default/urdf/variants/wrist_cameras/export_variants.py --check
uv run --no-project --with usd-core==26.5 --with trimesh==5.2.2 --with scipy with_camera/build_models.py --check
```

The standard description carries the common fixed structure. The camera descriptions use the same structure and add `c270_link`, `c270_optical_frame` and the fixed connections. The nominal physical blocks use mass from the Fusion readback and inertia integrated from the exported meshes. Convex hulls approximate the outer envelope for simulation contacts. Fusion solids are the source for insertion and fit checks.
