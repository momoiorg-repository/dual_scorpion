Dual_scorpion is the so-101 based integrated dual arm robot.
It is the independent fork of the so-101 design repository, and
is optimized for dual arm operation.
We added 2 DoF to the arm
created clavicle rod, spine and base.

dual_scorpion (CLI types `dual_scorpion_follower` and `dual_scorpion_leader`) extends the original SO-101 arm into a 7-DOF + gripper bimanual platform. The repository bundles printable parts, servo bring-up utilities, Hugging Face dataset hooks, and scripts for teleoperation, logging, and replay.

![Dual Scorpion — Physical Robot](assets/images/DS_v3.png)

**References**
- Original SO-101 repository (Hugging Face LeRobot): https://github.com/huggingface/lerobot
- SO-101 hardware/software documentation on the Hugging Face Hub®: https://huggingface.co/docs/lerobot/so101
- Project overview video (YouTube): https://www.youtube.com/watch?v=a1u_bPGSeXs
- Hugging Face® is a registered trademark of Hugging Face, Inc.

## Meta Quest arm teleoperation

The isolated Telegrip WebXR add-on and its local/remote Quest setup guide are
in [`telegrip_teleoperation/`](telegrip_teleoperation/README.md). That folder
contains arm teleoperation only and reuses this repository's existing Dual
Scorpion follower driver.

## mocopi demonstration datasets

The in-progress head-camera and mocopi demonstration capture workflow is documented
in [MOCOPI_DATASET_GUIDE.md](MOCOPI_DATASET_GUIDE.md). Capture stores real camera
and motion measurements without a robot connection, IK, or gripper measurements.
Raw sessions can be evaluated for timing and converted into local LeRobot datasets;
their actions describe measured human hand poses, not robot joint commands. The
dataset can be replayed in the updated native MuJoCo model with tracking metrics.
Rerun can inspect the recorded video, converted actions, timing offsets, and
selection ranges; selected ranges can be exported as a new non-destructive dataset.
`build-robot` performs the Full-MJCF retargeting, 7-DoF IK, MuJoCo validation,
and robot-joint dataset export in one command while retaining both datasets.
Its joint limits and physical motor mapping are unverified, so plans from this
model are restricted to simulation; the previous per-arm URDFs remain optional.
Operator-declared obstacle boxes can be added to the native-model collision
check through a small YAML scene file; their dimensions must be measured and
are never inferred automatically.
Reviewed plans can produce a separate 14-joint LeRobot dataset labelled as
kinematic simulation, paired with the recorded human head-camera video.
Optionally, the head-camera SLAM stream aligns the head and both arms while
preserving the original mocopi poses and timestamps.
Validated seven-joint plans can also be replayed through the existing follower
driver, with encoder-based metrics and optional comparison to externally measured
TCP points. An optional simulated orientation-error limit can reject plans before
connecting to the robot; physical playback has not yet been verified.
Recorded follower feedback can also be exported separately as an evaluation
dataset with measured read times; this export does not assume any robot cameras.
The guide also compares these human-pose records with the reference leader-operated
dataset and explains their different cameras, state and action semantics.
Quantitative metrics for every stage, their units and limits, and the CSV
comparison table and dependency-free SVG plots are defined in
[docs/MOCOPI_EVALUATION.md](docs/MOCOPI_EVALUATION.md).
For controlled retargeting experiments, `replay-sim --ik-mode` can select the
unchanged `default` path, position-only, hand 6-DoF, or hand 6-DoF plus
upper-arm guidance. `ik-compare` runs the same episode under all modes and
writes per-mode plans, per-frame metrics, summary CSV/JSON, a fairness check,
300 dpi PNG/SVG figures, and a factual comparison report. Omitting `--ik-mode`
keeps the previous mocopi behaviour and its numerical output.
Full-CAD 14-joint datasets support read-only verification with `replay-dataset --check-start`
and offline export with `export-ft-dataset`. The midpoint mapping supplies assumed signs and
offsets for preview. Hardware replay requires all 14 sign/zero measurements, measured physical
joint ranges, matching left/right bus calibration, and a measured table and obstacle scene.
Read-only verification preserves torque and reports TCP height, link height, joint limits and
collisions along each initial move, plus checks the interpolated dataset. Replay uses a 0.5°
command step limit, 5°/s default, and encoder feedback to stop on faults. See the
[Full-CAD replay guide](MOCOPI_DATASET_GUIDE.md#full-cadの14関節データを実機で再生する).

## Universal robot policy inference

`robot-policy` runs a checkpoint on a local GPU or authenticated gRPC worker
and validates the returned joint chunk on the robot host. The CLI defaults
to dry-run. Use the same NPZ observation and prediction format for offline
exchange with Colab.

```bash
uv sync --locked
uv run --no-sync robot-policy run --config config/robot_policy/mock.yaml
```

Dual Scorpion, π0.5, and Isaac-GR00T N1.7 setup instructions and hardware-free
tests are in the [Universal Robot Policy guide](docs/robot_policy/README.md).

## Contents

- [Universal robot policy inference](#universal-robot-policy-inference)
- [Highlights](#highlights)
- [Quickstart](#quickstart)
- [Upstream Versions](#upstream-versions)
- [LeLab](#lelab)
- [Parts for Dual Scorpion Leader and Follower](#parts-for-dual-scorpion-leader-and-follower)
- [Hardware Bring-Up](#hardware-bring-up)
- [Configuration](#configuration)
- [Runtime Workflows](#runtime-workflows)
- [3D Printed Parts](#3d-printed-parts)
- [Contributing](#contributing)
- [License](#license)

## Highlights
- Dual 7-DOF follower arms with matching leader arms for real-time bimanual control.
- CLI workflows (`lerobot-*`) cover motor setup, calibration, teleoperation, recording, and replay.
- Hugging Face integration stores demonstrations, policies, and evaluation runs.
- `dual_scorpion_3d_printer_parts/` ships STL files for both follower and leader builds.

## Quickstart

### Requirements
- Linux or macOS host with Python 3.12+.
- `uv` and a recent `git`.
- Feetech/BX servo buses (through the `[feetech]` extra).

### Install
```bash
git clone https://github.com/momoiorg-repository/dual_scorpion.git
cd dual_scorpion
uv sync --locked --package lerobot --package dual-scorpion-telegrip --extra dual_scorpion
```

### Optional: authenticate with Hugging Face
```bash
hf auth login
export HF_USER=<your-hf-username>
```

## Upstream Versions

| Component | Version | Upstream Commit |
|---|---|---|
| LeRobot | [v0.7.0](https://github.com/huggingface/lerobot/releases/tag/v0.7.0) | `410c095eacc0011d998a73383eb94abed2715af0` |
| LeLab | [0.1.0, main](https://github.com/huggingface/leLab/tree/1894ab5ba1a73f8ecea4400426c272739494d104) | `1894ab5ba1a73f8ecea4400426c272739494d104` |

LeRobot v0.7.0 is the release used by this LeLab revision. The `lelab/`
sources are tracked directly, with their own Apache 2.0 license. The uv
workspace uses the same editable `src/lerobot` for LeLab and the CLI.

## LeLab

Install with Python 3.12 or newer and Node.js 22.12 or newer. From the
repository root, on Linux x86-64 for CPU verification, run:

```bash
uv sync --locked --all-packages --extra dual_scorpion --extra lelab --extra cpu
git lfs pull --include="dual_scorpion_Full_urdf/default/urdf/meshes/visual/*.stl,dual_scorpion_Full_urdf/default/urdf/meshes/wrist_cameras/*.stl"
npm --prefix lelab/frontend ci --ignore-scripts
npm --prefix lelab/frontend run build
uv run --no-sync lelab --no-open
```

Open [LeLab on localhost](http://localhost:8000). Create or select a robot,
open its configuration, and choose **Dual Scorpion**. Configure separate left
and right ports for the physical Leader and Follower, then select the
calibration for each pair. The same app supports SO-101. The dataset browser
and training UI accept compatible LeRobot v3.0 datasets.

Dual Scorpion uses the [300 mm model with wrist cameras](dual_scorpion_Full_urdf/with_camera/README.md)
in LeLab and in the default mocopi simulation.

The [Japanese LeLab guide](docs/LELAB_INTEGRATION.md) covers calibration,
teleoperation, dataset compatibility, training, rollout,
and local and GitHub Actions tests. The normal integration workflow uses
CPU tests and hardware mocks.

## Parts for Dual Scorpion Leader and Follower

This list is for building the Dual Scorpion setup, including both the Leader and Follower arms.

For this version, all motors are standardized as **STS3215 Servo 7.4V, 19kg·cm, 1:345 gear ratio**.

- Leader: `(7 + 1) × 2 = 16 motors`
- Follower: `(7 + 1) × 2 = 16 motors`
- Total: `(7 + 1) × 4 = 32 motors`

The body frame is assembled using metal frames and connectors.
Cameras are not included in this parts list.

> * It is also possible to use the 12V version of the servo, depending on your design, power supply, and torque requirements.

| Part | Amount | Unit Cost (US) | Buy US | Unit Cost (JPY) | Buy JP |
| --- | ---: | ---: | --- | ---: | --- |
| STS3215 Servo 7.4V, 19kg·cm, 1:345 gear | 32 | $13.89 | [Alibaba](https://www.alibaba.com/product-detail/Top-Seller-Low-Cost-Feetech-STS3215_1600999461525.html) | ￥2,980 | [Akizuki Denshi](https://akizukidenshi.com/catalog/g/g116312/) |
| Motor Control Board | 4 | $10.6 | [Amazon US](https://www.amazon.com/Waveshare-Integrates-Control-Circuit-Supports/dp/B0CTMM4LWK/) | ￥980 | [Akizuki Denshi](https://akizukidenshi.com/catalog/g/g131227/) |

### Frame Parts

In Japan, these frame parts were purchased at a local home center, but they are also available online.

| Japan Part | Buy JP | US Equivalent | Reference |
| --- | --- | --- | --- |
| SGF-0004 | [G-Fun Japan](https://store.g-fun.jp/item/detail.php?ItemNo=SGF-0004) | GFF-000 | [SUS America GFF-000](https://www.susamericainc.com/products/detail.php?item_no=GFF-000) |
| SGF-0265 | [G-Fun Japan](https://store.g-fun.jp/item/detail.php?ItemNo=SGF-0265) | GFJ-200 | [SUS America GFJ-200](https://www.susamericainc.com/products/detail.php?item_no=GFJ-200) |

### Approximate Dimensions

For the current setup, the approximate dimensions are:

- Body/frame rod height: about 60 cm

You can choose the upper crossbar length to suit your preferred shoulder spacing.
The included URDF uses a **300 mm (30 cm)** upper crossbar, which is the recommended length.

### Notes

- This BOM focuses on the motors, motor control boards, and body frame parts.
- Camera parts are intentionally omitted from this list.
- The current Dual Scorpion setup uses only **STS3215 7.4V 19kg·cm 1:345** servos for consistency.
- The 12V version can also be used, but the power supply and wiring should be selected accordingly.

## Hardware Bring-Up
1. **Print & assemble** the follower and leader parts from `dual_scorpion_3d_printer_parts/`.
2. **Wire servos** to their controllers, mirroring IDs between left and right buses.
3. **Probe USB ports** (`lerobot-find-port`) to map `/dev/tty*` or `COM*` devices.

### Set Motor IDs
The wizard flashes IDs in this order: RIGHT gripper → joint6 … joint0, then LEFT gripper → joint6 … joint0.

- **Both arms (normal)**  
  ```bash
  lerobot-setup-motors \
    --robot.type=dual_scorpion_follower \
    --robot.left_arm_port=/dev/tty.usbmodemLEFT \
    --robot.right_arm_port=/dev/tty.usbmodemRIGHT
  ```

- **Left arm only** (right side ignored; dummy port OK)  
  ```bash
  lerobot-setup-motors \
    --robot.type=dual_scorpion_follower \
    --robot.left_arm_port=/dev/tty.usbmodem5A680111991 \
    --robot.right_arm_port=/dev/null \
    --arm left
  ```

- **Right arm only**  
  ```bash
  lerobot-setup-motors \
    --robot.type=dual_scorpion_follower \
    --robot.right_arm_port=/dev/tty.usbmodemRIGHT \
    --robot.left_arm_port=/dev/null \
    --arm right
  ```

Notes:
- `--arm` accepts `left`, `right`, or `both` (default).
- Keep both port flags; the unused side can point to `/dev/null` (macOS/Linux) or `NUL` (Windows).
- If `--arm` doesn’t show up in `--help`, ensure you’re using the project venv binary: `source .venv/bin/activate && rehash`.

### Calibrate Encoders
```bash
lerobot-calibrate \
  --robot.type=dual_scorpion_follower \
  --robot.left_arm_port=/dev/tty.usbmodemLEFT \
  --robot.right_arm_port=/dev/tty.usbmodemRIGHT \
  --robot.use_degrees=true
```
Follow the prompts to sweep every joint. Calibration artifacts are cached locally and reused by the runtime.

To redo only one joint while keeping the rest of an existing calibration JSON, pass `--joints`.
For Dual Scorpion, `joint5` is accepted as an alias for the internal `joint5` key (motor ID 6).

```bash
lerobot-calibrate \
  --robot.type=dual_scorpion_follower \
  --robot.left_arm_port=/dev/tty.usbmodemLEFT \
  --robot.right_arm_port=/dev/tty.usbmodemRIGHT \
  --robot.id=scorpion_follower_parallel_gripper \
  --robot.use_degrees=true \
  --joints=joint5

lerobot-calibrate \
  --teleop.type=dual_scorpion_leader \
  --teleop.left_arm_port=/dev/tty.usbmodemLEFT \
  --teleop.right_arm_port=/dev/tty.usbmodemRIGHT \
  --teleop.id=scorpion_leader_parallel_gripper \
  --teleop.use_degrees=true \
  --joints=joint5
```

Use `--joints=right_joint5` or `--joints=left_joint5` if only one arm should be updated.
Only the selected JSON entries are updated, but the selected arm's motors are unlocked during the
procedure so the joint can be moved by hand. The live table still shows every joint on that arm; selected
rows are marked with `*`.

### Motor Direction Configuration

Dual Scorpion supports motor direction inversion using the `drive_mode` parameter in each motor's calibration JSON entry:

- `drive_mode=0`: Normal direction
- `drive_mode=1`: Reversed direction

Each motor can be configured independently. Direction inversion is supported in degree-based control (`use_degrees=true`) as well as normalized position modes. Choose settings for the individual robot and its calibration.

## Configuration
All follower parameters live in `src/lerobot/robots/dual_scorpion_follower/config_dual_scorpion_follower.py`. Every `lerobot-*` CLI accepts the same keys via `--robot.*` flags, or you can instantiate the config directly:

```python
from lerobot.robots.dual_scorpion_follower import DualScorpionFollowerConfig

config = DualScorpionFollowerConfig(
    right_arm_port="/dev/tty.usbmodemRIGHT",
    left_arm_port="/dev/tty.usbmodemLEFT",
    disable_torque_on_disconnect=True,
    max_relative_target=12,
    cameras={
        "top": {
            "type": "opencv",
            "index_or_path": 0,
            "width": 640,
            "height": 480,
            "fps": 30,
        },
    },
    use_degrees=True,
)
```

Key fields:
- `right_arm_port` / `left_arm_port` – serial device assigned to each servo daisy-chain.
- `disable_torque_on_disconnect` – drop torque when the driver exits (protects hardware at rest).
- `max_relative_target` – per-joint clamp that keeps relative commands within a safe offset (can be scalar or a dict keyed by names such as `right_joint0`).
- `cameras` – optional `dict[str, CameraConfig]` used for streaming or logging.
- `use_degrees` – choose between degrees and normalized joint units.

## Runtime Workflows

### Teleoperate
```bash
lerobot-teleoperate \
  --robot.type=dual_scorpion_follower \
  --robot.left_arm_port=/dev/tty.usbmodemFOLLOWER_L \
  --robot.right_arm_port=/dev/tty.usbmodemFOLLOWER_R \
  --teleop.type=dual_scorpion_leader \
  --teleop.left_arm_port=/dev/tty.usbmodemLEADER_L \
  --teleop.right_arm_port=/dev/tty.usbmodemLEADER_R \
  --display_data=true
```
The leader mirrors joint commands to the follower while streaming configured cameras.

### Record Datasets
```bash
lerobot-record \
  --robot.type=dual_scorpion_follower \
  --robot.left_arm_port=/dev/tty.usbmodemFOLLOWER_L \
  --robot.right_arm_port=/dev/tty.usbmodemFOLLOWER_R \
  --teleop.type=dual_scorpion_leader \
  --teleop.left_arm_port=/dev/tty.usbmodemLEADER_L \
  --teleop.right_arm_port=/dev/tty.usbmodemLEADER_R \
  --robot.id=scorpion_follower \
  --teleop.id=scorpion_leader \
  --dataset.repo_id=${HF_USER}/dual_scorpion_demo \
  --dataset.single_task="Pick and place" \
  --dataset.num_episodes=10
```
Samples are written locally and pushed to the Hugging Face Hub when `HF_USER` is set.

### Replay Policies or Datasets
```bash
lerobot-replay \
  --robot.type=dual_scorpion_follower \
  --robot.left_arm_port=/dev/tty.usbmodemFOLLOWER_L \
  --robot.right_arm_port=/dev/tty.usbmodemFOLLOWER_R \
  --dataset.repo_id=${HF_USER}/dual_scorpion_demo \
  --dataset.episode=0
```

## 3D Printed Parts
`dual_scorpion_3d_printer_parts/` hosts the STL sets for both follower and leader builds (base plates, spine, clavicle rods, wrists, grippers, etc.).

## Acknowledgments
Dual_scorpion is designed based on the design of so-101. The development team of so-101 agreed to create a derivative model, and we are deeply grateful to them.
- Built on the SO-101 open-hardware design from the Hugging Face LeRobot project (https://github.com/huggingface/lerobot).
- Documentation and calibration guidance reference the official SO-101 guide on the Hugging Face Hub® (https://huggingface.co/docs/lerobot/so101).
- This derivative work remains under the Apache License 2.0 in alignment with the upstream project’s licensing.

## Contributing
Issues and PRs are encouraged—especially around documentation gaps, new teleop tooling, and CAD improvements. Please open an issue before large hardware or API changes so we can coordinate on interfaces.

## License
Apache License 2.0 (see `LICENSE`). Use the assets freely within the terms, and consider sharing back improvements to benefit other dual_scorpion builders.

**Author:** CHEN JUNGMING (陳俊銘)

## Mocopi と HumanGripper の物体操作データ

Leader を使わない Cube 実験では、LeLab の **Recording → Mocopi, HumanGripper or MuJoCo recording → 統合スタジオ** を開きます。固定 Head Camera と筐体 AprilTag だけの Mode C から始め、同じ生データで IK や校正を比較できます。左右の WT901BLECL を登録すると視覚慣性融合を利用でき、Mode E では共通座標に登録した mocopi を腕の姿勢に使います。[光学収録と評価の操作手順](docs/human_gripper_optical_tracking.md)

現在の With Camera モデルでは、G-Fun フレーム、SGF-0265 接続部、C270 用マウントと衝突形状が更新されています。旧 Cube 収録の生データ、IK ターゲット、Dataset FK を比較した結果は [検証報告](docs/human_gripper_tracking_validation.md) にまとめています。[モデルと生成元](dual_scorpion_Full_urdf/README.md)

ワークスペースのインストール後、仮想環境を有効にすると `mocopi-dataset --help` と `mocopi-track --help` を直接実行できます。左右の単体モーターには `lerobot-setup-motors` と `lerobot-calibrate` を使います。

### With Camera 版の片腕 Cube Quick Start

[治具不要の19ステップと引数付きコマンド](docs/human_gripper_quickstart.md)を順に実行します。机の縁とテープを使い、`human-gripper-table-cad` で固定指の接触点を確認し、`human-gripper-table-wizard` で独立検証付きの校正を行います。With Camera 版の固定 TCP と接触点を別々に扱います。

1. 仮想環境を有効にし、`mocopi-track --help` と `mocopi-dataset --help` を確認する。
2. スマホの Mocopi 標準校正と `human-gripper-calibrate` で片腕を校正する。
3. `human-gripper-check-calibration` と `human-gripper-evaluate-rigidity` で独立測定の誤差を確認する。
4. `capture --human-gripper` で収録し、`human-gripper-sync-report` で時刻品質を確認する。
5. `human-gripper-build --side left --ik-mode collision-aware` で16チャンネルに変換する。
6. `verify --dataset` で再読込する。
7. `lelab --no-open` で画像と左右関節・開閉を表示する。
8. `human-gripper-compare-ik` で従来4方式と衝突回避を比較する。
9. `human-gripper-simulate-cube` で机、Cube、指の接触と持ち上げ・配置を確認する。
10. `human-gripper-preflight` でモーター対応・速度・タイミング・補間中の接触を確認する。
11. 現場で許可と停止手段を確認後、`human-gripper-replay-real` で再生する。
12. 実測結果を CSV に記録し、`human-gripper-evaluate-trials` で成功数・試行数を集計する。

- [固定 TCP と左右グリッパーの校正](docs/human_gripper_calibration.md)
- [絶対 TCP 収録、LeRobot 変換、LeLab、MuJoCo 再生](docs/mocopi_pipeline.md)
- [IK 方式の一括比較](docs/ik_comparison.md)
- [実機再生のオフライン事前検証と Cube 評価](docs/real_robot_evaluation.md)
- [実収録の再解析と統合の検証結果](docs/human_gripper_integration_report.md)
- [衝突回避・30 Hz 同期・片腕 Cube の検証結果](docs/human_gripper_followup_report.md)
- [With Camera と治具不要校正の検証結果](docs/human_gripper_table_report.md)

### LeLab から連続収録する

`lelab` の **Recording → Mocopi, HumanGripper or MuJoCo recording** で収録方式を選びます。100エピソードの設定、基準点検証、撮り直しと再開、単一 LeRobot Dataset への変換、動画・16チャンネルのレビューは [LeLab 収録ガイド](docs/lelab_human_gripper_recording.md) を参照してください。

Mocopi と HumanGripper の **Physical cameras → 映像でカメラを選ぶ** では、プレビューから Head と左右 Wrist を割り当て、3台同時テストで実効FPSと同期を確認できます。[カメラ設定と同期品質の見方](docs/lelab_human_gripper_recording.md#物理カメラの設定と同時テスト)
