# mocopiと頭カメラのデータを記録する

この作業では、頭に装着したC270の映像と、mocopiの頭・左右の腕の姿勢を記録します。
記録した素材は、LeRobot形式へ変換して、同期や動作範囲を数値で評価できます。
MuJoCoでの再生と、検証した関節計画を実機へ再生する機能を用意しています。
実機での動作はまだ未検証です。

手首のmocopi姿勢は記録します。グリッパーの開閉量や実ロボットの関節角は記録しません。
記録時にロボットへ接続したり、IKを計算したりしません。人が作業するときは、実機の腕が届く
範囲に貼ったテープを目印にしてください。テープの位置はPCへ自動入力されません。

## 準備

既存の [MOCOPI_START_GUIDE.md](MOCOPI_START_GUIDE.md) の手順1・3に従って環境とmocopiを準備します。
スマホ側は「上半身集中」を選び、ANKLE/LとANKLE/Rを左右の二の腕に装着して校正してください。
HEADは頭、WRIST/L・WRIST/Rは左右の手首、HIPは腰です。
C270は頭に固定し、PCにUSB接続します。

```bash
cd /home/syun/open_pj/dual_scorpion
export PATH="$HOME/.local/bin:$PATH"
export VIRTUAL_ENV="$PWD/.venv"
export PYTHONPATH="$PWD/telegrip_teleoperation${PYTHONPATH:+:$PYTHONPATH}"
uv run --no-sync --active python -m telegrip.mocopi camera-list
```

`camera-list` の映像取得用デバイスを選んでください。USBの接続順で番号は変わります。

## まず機器なしで試す

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset capture \
  --fake --output outputs/mocopi/sessions/fake-001 --duration 0.8 --task 'コップを移動する' \
  --reference-id workbench-session-A
```

`--fake` は合成画像と合成姿勢を作ります。保存先は毎回、新しいフォルダ名にしてください。
続けて、機器に接続せずに評価・変換・MuJoCo再生と計画の検証まで試せます。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset evaluate \
  --input outputs/mocopi/sessions/fake-001 --output outputs/mocopi/reports/fake-001.json
uv run --no-sync --active python -m telegrip.mocopi.dataset convert \
  --input outputs/mocopi/sessions/fake-001 --output outputs/mocopi/datasets/fake-001 \
  --repo-id local/mocopi-fake --fps 30
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-sim \
  --dataset outputs/mocopi/datasets/fake-001 --episode 0 --headless --fast --slowdown 3 \
  --plan outputs/mocopi/plans/fake-001.json --report outputs/mocopi/reports/fake-001-sim.json
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-real \
  --plan outputs/mocopi/plans/fake-001.json --allow-synthetic
```

最後のコマンドは計画の検証のみで、実機に接続しません。合成データの数値は実測結果ではありません。
MuJoCoと記録映像を画面で見るときは、新しい計画・レポート名を指定し、`--headless --fast` を外します。
依存関係は最初の `uv sync --locked --all-packages --extra dual_scorpion` に含まれるため、
変換前に追加インストールは不要です。

## C270とmocopiで記録する

作業を終えたあとの「録画を止めるための動作」まで学習データに入れたくない場合は、
`--trim-end` を指定します。`--duration 35` は最大35秒、`--trim-end 5` は
終了処理用の5秒バッファです。作業が終わったらターミナルで **q** を押してください。
評価・LeRobot変換・MuJoCo再生には **q を押した時点まで** のデータだけを使い、
その後の5秒は録画されますが学習対象から除外されます。生ファイルは残ります。
スマホやカメラはすぐに止めず、コマンドが終了してから `SEND` を停止してください。
`q` を押さなければ最大35秒で自動終了します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset capture \
  --camera /dev/video2 --output outputs/mocopi/sessions/episode-001 \
  --duration 35 --trim-end 5 --task 'コップを移動する' --reference-id workbench-session-A
```

`/dev/video2` はカメラ一覧の結果に合わせて変更します。コマンドの起動後、スマホのSENDを
一度停止して再開します。mocopiのフレーム受信後に記録が始まり、`q` または最大秒数で終了します。
保存先を変えて、作業ごとに繰り返します。途中でカメラ等が故障した場合は `session.json` が
`aborted` になり、正常な記録として扱いません。
`Ctrl+C` は緊急停止です。正常に確定したい場合は必ず `q` を使ってください。
コマンド起動直後の `Waiting for skdf` は、スマホ側の骨格定義を受信する前のパケットを
待っている状態です。この待機パケットは `mocopi_waiting_for_skdf_packets` として別カウントし、
骨格定義後の壊れたパケットのみを `mocopi_bad_packets` として扱います。
`--reference-id` は、そのmocopiの基準座標と校正が同じ間に付ける任意の名前です。
複数回の記録をまとめる場合は同じ名前を指定し、スマホの再校正や座標のリセット後は別の名前にしてください。
これは人が指定する識別子で、基準座標の一致を自動的に保証するものではありません。

| ファイル | 内容 |
| --- | --- |
| `images/*.jpg` | 頭カメラからの画像 |
| `camera.jsonl` | 各画像のPC上での取得時刻とファイル名 |
| `mocopi.jsonl` | 各mocopiフレームのPC受信時刻と頭・両腕を含む骨の姿勢 |
| `session.json` | 成功状態、作業名、カメラ設定、座標系、データの由来 |

このコマンドはmocopiの頭姿勢を保存します。vSLAMで頭を補正する記録は次の手順です。
カメラ時刻は画像を読み終えたPC時刻、mocopi時刻はUDPを受信したPC時刻であり、
カメラの露光時刻やセンサーの送信時刻そのものではありません。遅延の実測と評価が必要です。
画像には周囲の人や部屋が映ります。`outputs/` はGitの対象外です。

### 頭カメラのvSLAMを使って記録する

[MOCOPI_START_GUIDE.md](MOCOPI_START_GUIDE.md) の手順4〜6に従ってC270のレンズ校正、
stella_vslamの導入、頭とカメラの校正を済ませます。ターミナルAのROS bridgeに
`--dataset-image-port 12354` を追加して起動します。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
uv run --no-sync --active python -m telegrip.mocopi.ros_bridge \
  --config config/mocopi/tracking.yaml --camera /dev/video2 --dataset-image-port 12354
```

ターミナルBでstella_vslamを起動し、Aに `SLAM=OK` が出たことを確認します。
頭とカメラの校正が済んでいなければ、同じ地図で先に `calibrate-head` を実行します。
A・Bを動かしたまま、手順1の環境設定をしたターミナルCで記録します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset capture \
  --head-source slam --image-port 12354 --output outputs/mocopi/sessions/episode-slam-001 \
  --duration 35 --trim-end 5 --task 'コップを移動する' --reference-id workbench-session-A
```

画像はAからPC内部のローカル通信で受け取ります。mocopiのSENDを停止→再開すると、
mocopiと有効なSLAM姿勢の受信を待ってから記録します。カメラを2回開く必要はありません。
`slam.jsonl` にSLAMカメラ姿勢・追跡状態を、`head_calibration.yaml` に頭への変換を保存します。
レンズ補正済みの画像を保存し、レンズ校正値も記録フォルダへコピーします。
異なるSLAM地図やカメラ校正を検出した場合は停止します。
カメラ・mocopi・SLAM間で同期できない部分やSLAM追跡喪失部分は、変換時に除外します。
実機のC270・mocopi・SLAMを組み合わせた動作は、まだ未検証です。

機器なしでこの経路を試すには `--fake --head-source slam` を指定します。

## 記録を定量評価する

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset evaluate \
  --input outputs/mocopi/sessions/episode-001 \
  --output outputs/mocopi/reports/episode-001.json
```

画像・mocopiそれぞれの実効FPS、時刻差の平均・95パーセンタイル・最大値、許容差を超えた画像数、
変換に使えるフレーム数、左右の手の移動範囲・移動距離・速度が出ます。
SLAM使用時は追跡喪失数、画像とSLAMの時刻差、bridgeからの画像連番で分かる欠落数も出ます。
時刻差は**PC側で測った差**であり、露光・無線遅延や位置精度の実測値ではありません。

テープで囲った範囲をレポートの `hands_coordinate_frame` と同じ座標系で実測できた場合は、
別途YAMLに左右の範囲を記入し、
`--workspace 設定ファイル.yaml` を追加すると、手が範囲外だったフレーム数も出せます。
書式は [workspace.example.yaml](config/mocopi/workspace.example.yaml) を参照してください。
例の数値は実際のテープ位置ではありません。範囲は自動推定せず、未指定なら範囲外判定を省きます。

複数のレポートを1つのCSV比較表にまとめるには、次のコマンドを使います。品質・MuJoCo評価・
実機評価・比較のレポートを混在でき、値のないセルは空になります。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset metrics-csv \
  --input outputs/mocopi/reports/episode-001.json \
  --input outputs/mocopi/reports/episode-001-sim.json \
  --output outputs/mocopi/reports/metrics-table.csv
```

各指標の計算式・単位・入力・評価条件・限界と、内部整合性の評価と外部Ground Truthを
必要とする評価の区別は [MOCOPI_EVALUATION.md](docs/MOCOPI_EVALUATION.md) にまとめています。

CSVの列名を使って、同じJSONレポートからSVGの比較グラフも作れます。Matplotlibなどの
追加依存は不要です。値がないレポートは空欄にせず `missing` と表示します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset metrics-plot \
  --input outputs/mocopi/reports/episode-001.json \
  --input outputs/mocopi/reports/episode-001-sim.json \
  --metric camera_fps \
  --metric tracking.left.position_m.max \
  --output outputs/mocopi/reports/metrics.svg
```

SVGには元レポートのパス・選択した指標名がメタデータとして埋め込まれます。数値は
平滑化・補間せず、JSONの値をそのまま描画します。

## 長時間・ノイズのストレス確認（機器なし）

機器を使わずに、長時間記録と同期乱れへの耐性を確認できます。このテストは
**論理時間で120秒・5 FPS**の合成セッションを作り、カメラとmocopiの受信時刻に
±12 msのジッタを与え、30秒・60秒・90秒付近にそれぞれ4フレーム連続のmocopi
ドロップを挿入します。品質評価・LeRobot変換・データセット検証・エピソード境界まで
確認するため、実際に120秒待つ必要はありません。

```bash
cd /home/syun/open_pj/dual_scorpion
env -u PYTHONPATH -u LD_LIBRARY_PATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  .venv/bin/python -m pytest tests/teleoperators/test_mocopi_stress.py -q
```

この結果は合成データに対するパイプライン確認であり、実機のmocopi・C270・SLAMの
レイテンシや精度の実測値ではありません。ドロップ区間は圧縮されず、4つのエピソードに
分割されることを確認します。

## LeRobot形式へ変換する

初期設定で `uv sync --locked --all-packages --extra dual_scorpion` を使っていれば、
LeRobotのdataset依存はすでに含まれています。

複数の作業を一つのデータセットにまとめる場合は `--input` を繰り返します。
同じ `--reference-id` を付けた記録を指定します。SLAM使用時は頭の校正値も同じ必要があります。
一致を検証できない過去の記録をまとめる場合は、座標のずれを確認したうえで
`--allow-unverified-reference` を指定できます。mocopi頭姿勢とSLAM補正頭姿勢の記録は別々に変換します。
出力先は新しいフォルダを指定します。既存フォルダには上書きしません。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset convert \
  --input outputs/mocopi/sessions/episode-001 \
  --output outputs/mocopi/datasets/demo-001 \
  --repo-id local/mocopi-demo --fps 30
```

画像と姿勢の記録時刻に最も近い値を固定FPSへ対応付けます。既定の許容差は0.08秒で、
同期できない部分は除外してエピソードを分割します。除外数と重複フレーム数は
出力先の `meta/mocopi_dataset.json` に保存します。実際の記録時刻も各フレームに残します。
LeRobot側の動画はH.264で圧縮されます。元のJPEG画像も記録フォルダに残ります。

| LeRobotの項目 | 内容 |
| --- | --- |
| `observation.images.head` | 頭カメラの動画 |
| `observation.state` | 頭、左右の肩・肘・手の位置と回転（49値） |
| `observation.mocopi.raw_state` | 補正前のmocopi姿勢（49値） |
| `action` | 次フレームに観測された左右の人間の手の位置と回転（14値） |
| `observation.capture.*` | 画像・mocopi・固定FPSそれぞれの時刻、画像とmocopiのフレーム番号 |
| `observation.slam.camera_pose` | SLAM使用時のみ、SLAM地図上のカメラ姿勢 |

状態とactionの位置はメートル、回転は `qx, qy, qz, qw` の順です。状態の座標系は、
mocopiのみの場合はmocopi座標系、SLAM使用時は校正済みの世界座標系です。
`observation.slam.camera_pose` の位置は単眼SLAMの尺度未補正の地図単位で、メートルではありません。
尺度と頭・カメラの対応、元のカメラ校正値は `meta/mocopi_dataset.json` に記録します。
`action` は**人間の手の次の姿勢**であり、実ロボットの関節角やモーター指令ではありません。
URDFは記録・変換に使わず、後のロボット再生時に選びます。グリッパーの項目はありません。
`--fake` の記録と実機で取得した記録は、誤って混ぜないよう通常は同じ変換に指定できません。

### 参考のLeader操作データとの違い

参考にした [dual_scorpion_oc_polish_the_bowl1](https://huggingface.co/datasets/syun88/dual_scorpion_oc_polish_the_bowl1)
の公開メタデータは、LeRobot v2.1、30 FPS、100エピソードです。
今回生成するデータも動画・エピソード・タスクを持つLeRobot形式ですが、記録対象が異なります。

| 項目 | 参考データ | 今回のmocopiデータ |
| --- | --- | --- |
| 形式 | LeRobot v2.1 | このリポジトリのLeRobot v3 |
| 動画 | `top`・`right`・`left` の3映像 | 人の頭の `head` 映像 |
| 状態 | 左右の実機関節とグリッパーの16値 | 頭・両腕のmocopi姿勢49値 |
| action | 左右の実機関節とグリッパーの16値 | 次の左右の人間の手の姿勢14値 |

数値の意味やカメラが違うため、参考データと今回のデータを同じ入出力としてそのまま混ぜたり、
既存の実機関節角を出力するpolicyへ直接置き換えたりはできません。
ロボット関節の計画は、次のMuJoCo再生時にURDFとIKを使って別途生成します。
参照データと同じグリッパー値を推測して埋めることはしません。
実機側のカメラの数・名前・設置位置は将来変更できるものとし、頭カメラ映像との対応を決め打ちしません。
MuJoCo再生時に表示する記録映像は人の頭カメラで、実機のカメラ映像の新規記録は含みません。

## MuJoCoで記録を再生し、動作を評価する

変換後のデータを詳しく確認するにはRerunを使います。頭カメラ映像、現在の姿勢、
変換後のAction、Actionと次フレーム姿勢の誤差、取得時刻を同じタイムラインに表示します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset rerun \
  --dataset outputs/mocopi/datasets/demo-001 \
  --episode 0
```

Rerunの表示:

- `Recorded video`: 記録した頭カメラ映像
- `Observation and next Action`: 灰色が現在の骨格、赤・水色がActionの左右手、緑が次フレームの実測手
- `Action, timing, and selection`: 現在位置とAction、位置・回転誤差、時刻ずれ
- `Frame details`: episode、local frame、dataset index、Action座標、誤差

タイムラインは `episode_time`、`frame`、`local_frame` で移動できます。
保存して後から開く場合は `.rrd` を書き出します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset rerun \
  --dataset outputs/mocopi/datasets/demo-001 \
  --episode 0 \
  --save outputs/mocopi/rerun/demo-001.rrd \
  --no-spawn
```

Rerunで残す `local_frame` の開始・終了を確認したら、範囲選択を作ります。
`END` は含まず、`START` から `END-1` までを出力します。複数範囲は `--range` を繰り返します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset select \
  --dataset outputs/mocopi/datasets/demo-001 \
  --range 0:10:200 \
  --output outputs/mocopi/edits/demo-001.json
```

選択範囲をRerun上で確認できます。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset rerun \
  --dataset outputs/mocopi/datasets/demo-001 \
  --episode 0 \
  --selection outputs/mocopi/edits/demo-001.json
```

選択した範囲だけをコピーした新しいデータセットを作成します。保存先は新しいフォルダにします。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset apply-edit \
  --selection outputs/mocopi/edits/demo-001.json \
  --output outputs/mocopi/datasets/demo-001-edited \
  --repo-id local/mocopi-demo-edited

uv run --no-sync --active python -m telegrip.mocopi.dataset verify \
  --dataset outputs/mocopi/datasets/demo-001-edited
```

`apply-edit` は範囲選択を新しいエピソードとして書き出します。
元のデータ、選択JSON、編集後データがすべて残るため、やり直しも安全です。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-sim \
  --dataset outputs/mocopi/datasets/demo-001 --episode 0 \
  --plan outputs/mocopi/plans/episode-001.json \
  --report outputs/mocopi/reports/episode-001-sim.json
```

記録した頭カメラ映像とMuJoCo画面が開きます。エピソード0の最初の人の姿勢を、
Retarget専用のロボット初期姿勢へ相対対応付けし、各フレームの手・上腕をIKで再生します。
表示なしで数値だけ確認するときは `--headless --fast` を追加します。

レポートには左右の目標手先とFK結果の位置・回転誤差、関節の1更新あたりの動き、
IK失敗、手の目標が制限されたフレーム数が入ります。
新CADモデルでは、MuJoCoの接触判定を使い `collision_check` に接触数・接触があった
フレーム数・最大めり込み深さ・接触したボディ組合せも出します。この判定は同梱MJCFの
床、親子関係にないロボットリンク同士、および後述のYAMLで明示指定した箱形状を対象とします。
テーブル、人、工具などは自動計測されないため、実寸法を入力しない限りこの結果だけで
実機の衝突安全性を保証しません。
接触があった計画、または接触結果のない旧いFull CAD計画は `replay-real` と
`convert-joints` で拒否されます。
`feasibility` に「IK失敗0・位置誤差≤許容値・関節ステップ≤上限」の判定と、その根拠となる
最大値、判定基準の文が入ります。新CADモデルでは「モデル上の衝突0」も判定に加わります。
これは運動学上のプレビュー判定で、実機の安全を保証するものではありません。
既定の新CADモデルは関節限界が未測定のため、可動範囲までの余裕は `null` です。
このモデルのIKには到達可能範囲への圧縮段がないため、`workspace_clamped_frames` も
`null`（未評価）になり、`workspace_clamp_measured: false` と表示します。
到達できない動作はIK失敗または位置誤差として現れます。
これはシミュレーション上の比較で、実機の追従誤差や衝突の有無を測ったものではありません。
手首の回転も使う作業では、左右の `tracking.*.orientation_deg` を確認してください。
後述の実機計画の自動検証は手先の位置誤差に上限を設け、回転誤差の上限も必要に応じて指定できます。
計画JSONにはグリッパーを含まない左右7関節ずつの角度を記録します。
位置誤差が大きい場合は、再生をゆっくりにして計画し直せます。例えば `--slowdown 3` は
各記録フレームを3更新保持し、再生時間を3倍にします。出力ファイルは新しい名前にしてください。

既定は [手首カメラ付きのMuJoCoモデル](dual_scorpion_Full_urdf/with_camera/mujoco/scorpion.xml) を使い、左はCADの `L`、右は `R` です。
左右の `joint0`〜`joint6` を使用し、グリッパーの `joint7` は固定します。計算上の±180度の
範囲は仮値で、実機の可動範囲ではありません。別のMJCFを使う場合は `--mujoco-model 新しい.xml`
を指定し、計画と評価結果にそのXMLのSHA-256を保存します。

標準の Full MuJoCo モデルは横パイプ 300 mm 版で、左右の手首カメラを含みます。左右の肩位置と手先の基準姿勢は、
読み込んだ MJCF の順運動学から求めます。旧モデルの SHA-256 を記録した関節角プランは、
元の mocopi データから新モデルで再生成してください。関節データセットも `build-robot` で新しい出力先に生成します。

実機向けの関節ステップ上限は `robot.max_joint_step_deg`（既定0.5度）です。
シミュレーションでは、15fpsなど記録フレーム間の移動が大きい場合に同じ制限を使うと
「位置には届くが1フレームでは追いつけない」だけでIK失敗になるため、プレビュー専用の
`robot.preview_max_joint_step_deg`（既定20度）を使います。これは表示用の追従量で、
実機の安全上限ではありません。`--preview-max-step-deg` で一時的に変更できます。
計画JSONとレポートには実機上限とプレビュー上限の両方を保存します。
机回避用のホーム姿勢は `robot.start_pose`（既定`work`）として保持し、Retarget/IKの開始姿勢は
`robot.retarget_start_pose`（既定`neutral`、全関節0度）として分離しています。ホーム姿勢の
`joint0`/`joint3`の曲げを人間の初期姿勢へ流用しません。比較時は `--start-pose neutral`、
`work`、`backwards`、`config` を指定でき、IK開始姿勢とホーム姿勢の両方を計画JSON・
評価レポート・関節角データセットのメタデータに保存します。

旧モデルを使うには `--sim-model legacy` を指定します。旧モデルのURDFを更新した場合は
`--left-urdf 新しい左腕.urdf --right-urdf 新しい右腕.urdf` を追加します。
旧モデルでは左右URDFのSHA-256を保存します。既存実装に合わせて関節名
`joint0`〜`joint6`、`gripper`、手先リンク名 `tcp_link` が必要です。
新しいURDFに外観が含まれない場合、リンク間を簡略な線で表示します。
同梱のassembly CAD外観が見つからない環境でも、簡略表示で姿勢を確認できます。

### 作業環境の障害物を明示指定する

テーブル・治具・作業領域の枠などを衝突評価へ入れる場合は、寸法を実測してYAMLに記入し、
`replay-sim --obstacles` で指定します。書式の例は
[config/mocopi/obstacles.example.yaml](config/mocopi/obstacles.example.yaml) です。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-sim \
  --dataset outputs/mocopi/datasets/demo-001 --episode 0 --headless --fast \
  --obstacles config/mocopi/obstacles.example.yaml \
  --plan outputs/mocopi/plans/e1-obstacles.json \
  --report outputs/mocopi/reports/e1-obstacles-sim.json
```

YAMLでは各箱の `center_m`・`half_size_m`・任意の `rotation_deg` を、
ロボット/MJCF座標系・メートル単位で指定します。`name` は接触レポートの内訳に使います。
障害物は自動計測や推定をせず、入力されたジオメトリだけを評価します。
計画JSONには正規化した障害物定義・SHA-256・個数を保存し、評価レポートにも同じハッシュと
障害物名を保存します。`replay-real` と `convert-joints` は計画の関節角から接触を再計算し、
保存された障害物ハッシュ・接触数・最大めり込みと一致しない場合や接触がある場合は拒否します。
旧URDF (`--sim-model legacy`) ではこのオプションを使えません。

### 計画から関節角のLeRobotデータを作る

人の姿勢を保存した元データはそのまま残し、MuJoCoで確認した計画から、別のデータセットを作れます。
通常は、Retargeting・FullモデルIK・MuJoCo検証・生成・再検証をまとめて行う
`build-robot` を使います。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset build-robot \
  --dataset outputs/mocopi/datasets/episode-001-fps15-sync16 \
  --episode 0 \
  --output outputs/mocopi/datasets/episode-001-robot \
  --repo-id local/mocopi-episode-001-robot \
  --plan-dir outputs/mocopi/plans/build-robot-episode-001 \
  --report-dir outputs/mocopi/reports/build-robot-episode-001
```

IK失敗またはモデル上の自己接触が残る場合は、ロボット用データセットを作らず、
失敗したエピソード・フレームをレポートに残して終了します。
手首姿勢の誤差が30度を超えるフレームは削除せず、`observation.robot.warning` と
`meta/mocopi_joint_dataset.json` の警告範囲に記録します。品質状態が警告の場合は
`verify` も `status: warning` を返し、構造検証の成功と姿勢品質の成功を混同しません。

生成したロボット用データセットはRerunで確認できます。人間用データセットと
自動判定され、目標TCPとMuJoCo実測TCP、関節角、姿勢誤差、警告フラグ、
camera/mocopi時刻を表示します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset rerun \
  --dataset outputs/mocopi/datasets/episode-001-robot \
  --episode 0
```

3D表示では赤・水色が目標TCP、緑・黄色がMuJoCoで計算した実測TCPです。

現在の初期位置合わせは、ロボットの初期TCPを基準に人間の相対移動を写す方式です。
人間の据付位置からロボットbaseへの物理変換は未計測のため、絶対的な初期位置を一致させた
とは主張しません。左右方向はFullモデルの`l_link`/`r_link`配置に合わせ、人間の前・左・上を
ロボット`+Y`・`-X`・`+Z`へ写します。`translation_scale`は設定値を使い、実測比が異なっても
自動変更しません。検証値は`meta/mocopi_joint_dataset.json`の`retarget_validation`に保存します。

計画と変換を分けて実行する場合は、先ほどの `replay-sim` で計画を生成した後、
次を実行します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset convert-joints \
  --dataset outputs/mocopi/datasets/demo-001 \
  --plan outputs/mocopi/plans/episode-001.json \
  --output outputs/mocopi/datasets/demo-001-joints --repo-id local/mocopi-joints
```

複数エピソードをまとめるには、それぞれ `replay-sim --episode 番号` で計画を作り、
`--plan` を繰り返して指定します。異なるモデルの計画や、合成・実際の人の記録を混在できません。
別のMJCFまたは旧URDFを使った場合は `--mujoco-model` または `--left-urdf` / `--right-urdf` を変換時にも指定します。
IK失敗や制限があった計画、位置誤差が既定の25 mmを超える計画は変換できません。
必要なら `--max-sim-orientation-error-deg` で回転誤差の上限も指定できます。
計画には元データとモデルのハッシュを保存し、変換時に照合します。古い計画に元データの
ハッシュがない場合は、`replay-sim` から計画を作り直してください。大きなデータでは照合に時間がかかります。

| 項目 | 関節角データの内容 |
| --- | --- |
| `observation.state` | そのフレームのシミュレーション上の左右7関節角、合計14値 |
| `action` | 次のフレームのシミュレーション上の左右7関節角、合計14値 |
| `observation.images.head` | 対応する人の頭カメラ映像 |
| `observation.mocopi.state` / `raw_state` | 対応する補正後・補正前の人の姿勢 |
| `observation.sim.frame` | 計画フレーム番号と元の人の記録フレーム番号 |
| `observation.robot.tcp_pose` | MuJoCo FKで求めた左右TCP位置・姿勢（14値、xyzw） |
| `observation.robot.target_pose` | Retargeting後の左右TCP目標位置・姿勢（14値、xyzw） |
| `observation.robot.error` | 左右TCPの位置誤差(m)・姿勢誤差(deg) |
| `observation.robot.status` | 左右のIK成功率、workspace/retarget制限フラグ |
| `observation.robot.collision` | モデル上の接触数・最大めり込み |
| `observation.robot.warning` | 左右の姿勢誤差30度超えフラグ |
| `observation.capture.*` | 元のカメラ・mocopi取得時刻とフレームID |

関節の並びは右 `joint0`〜`joint6`、次に左 `joint0`〜`joint6` で、単位は度です。
グリッパー値は含みません。`--slowdown` を使った計画では、元の人の画像・姿勢が複数フレームに
繰り返され、画像は再度H.264で保存されます。エピソード末尾は次の関節角がないため除外します。

これらの関節角は**モデルとIKによる運動学上の計画**であり、実機のエンコーダー観測ではありません。
映像も実機カメラではなく、記録時の人の頭カメラです。実機での学習・制御に使う前に、
関節の原点・回転方向・単位、実機側のカメラ配置と観測の対応、実際の追従結果を確認する必要があります。
由来は出力の `meta/mocopi_joint_dataset.json` に保存されます。このメタデータには
元データ・Plan・検証レポート・MJCFのハッシュ、Retarget設定、IK設定、左右対応、
軸相関、実測された移動量比、TCPリンク、姿勢警告範囲、検証状態を保存します。
人間データセットの `action` は次フレームのWRIST姿勢のままであり、ロボットデータセットの
`action` は次フレームの14関節角です。両者を同じ意味として扱いません。

### IKモードを切り替えて研究用に比較する

`replay-sim` と `build-robot` は `--ik-mode` を受け付けます。**指定しない場合は
`default`** で、従来のMocopi処理（手首位置・回転に加えて肩・肘・上腕の姿勢を利用、
`retarget.arm_posture: upper-arm`、`arm_posture_gain: 0.8`、
`orientation_enabled: true`）を変更しません。`--ik-mode default` も引数なしと同じ結果に
なります。

| モード | IKの内容 |
| --- | --- |
| `default` | 既存のMocopi IK経路。従来の計画・関節軌道・データセット出力を維持 |
| `position-only` | 手先位置3DoFのみ。手首回転はIK目標に使わない |
| `hand-6dof` | 手先位置・回転6DoFのみ |
| `hand-6dof-upper-arm` | 手先6DoFを優先し、冗長自由度で上腕・肘姿勢を補助目標として調整 |

```bash
# 既存どおり（引数なし）
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-sim \
  --dataset outputs/mocopi/datasets/episode-001-fps15-sync16 --episode 0 \
  --headless --fast --preview-max-step-deg 20 \
  --plan outputs/mocopi/plans/e1-default.json \
  --report outputs/mocopi/reports/e1-default-sim.json

# 研究用6DoF条件
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-sim \
  --dataset outputs/mocopi/datasets/episode-001-fps15-sync16 --episode 0 \
  --headless --fast --preview-max-step-deg 20 --ik-mode hand-6dof \
  --plan outputs/mocopi/plans/e1-hand6dof.json \
  --report outputs/mocopi/reports/e1-hand6dof-sim.json
```

`--arm-posture` は従来との互換性のために残しています。`position-only` と `hand-6dof` は
`hand-only`、`hand-6dof-upper-arm` は `upper-arm` と組み合わせてください。矛盾する指定は
推測で解釈せず、エラーになります。研究用6DoFモードの回転許容値は
`--orientation-tolerance-deg`（既定15度、`robot.ik_orientation_tolerance_deg`）です。
許容値を超えたフレームは成功として保存せず、HOLD・失敗種別として記録します。

同じエピソードを全モードで実行し、卒論用のCSV・JSON・グラフ・レポートをまとめて作るには
`ik-compare` を使います。出力先は新規フォルダに限り、元の人間用データセットは変更しません。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset ik-compare \
  --dataset outputs/mocopi/datasets/episode-001-fps15-sync16 \
  --episode 0 \
  --output outputs/ik_comparison/experiment_001 \
  --preview-max-step-deg 20
```

実測したテーブルなどの箱形状を全モードへ同じ条件で入れる場合は、`replay-sim` と同じ
`--obstacles config/mocopi/obstacles.example.yaml` を `ik-compare` にも追加します。

主比較は `hand-6dof` と `hand-6dof-upper-arm` です。両者は同じTCP目標、関節限界、
許容誤差、初期関節姿勢、プレビュー運動制限を使い、上腕・肘の補助目標の有無だけを変えます。
`ik-compare` はこの条件一致を `comparison/fairness_check.json` と `metadata.json` に記録します。
既存 `default` の「上腕姿勢指定時の初回IKと位置フォールバック」はそのまま残し、
研究用B/Cには適用しません。

```text
outputs/ik_comparison/experiment_001/
  metadata.json
  default/                  plan.json, report.json, evaluation.json, per_frame.csv, joint_trajectory.csv
  position_only/
  hand_6dof/
  hand_6dof_upper_arm/
  comparison/
    summary.csv
    summary.json
    per_frame_comparison.csv
    fairness_check.json
    report.md
    graphs/                 PNG (300 dpi) と SVG
```

グラフはTCP位置・回転誤差、肩→肘方向、Swivel角、左右14関節の軌道、関節速度・加速度、
成功率・HOLD・フォールバック、衝突、統計比較を含みます。各指標のMean・Median・標準偏差・
RMSE・P95・最大・最小・欠損数・評価フレーム数は `summary.csv` と `summary.json` に入ります。
MuJoCoの画面録画や新しいGUIは追加していません。必要な映像はユーザー側で録画してください。
実行したIKモードはコンソールと各 `plan.json` / `report.json` / `evaluation.json` に表示されます。
指標の定義と限界は [docs/MOCOPI_EVALUATION.md](docs/MOCOPI_EVALUATION.md) のIK比較の節を
参照してください。
デフォルト経路の数値回帰は
[tests/teleoperators/test_mocopi_ik_modes.py](tests/teleoperators/test_mocopi_ik_modes.py) で
確認します。手元に変更前のv12計画と実収録データがある場合は、全関節角の完全一致も検証します。

### Full CADの14関節データを実機で再生する

`episode-001-robot-*` のようなFull CADモデルの関節角データセットは、これまで
シミュレーション専用でした。`replay-dataset` は、**実機で検証済みの関節マッピング**
がある場合に限り、既存のFollower安全制限を使って再生します。新しいIKは使いません。

この節のコマンドは、カレントディレクトリをリポジトリ直下にして実行します。環境の
`PYTHONPATH` が別のworktreeを指している場合は、`PYTHONPATH=telegrip_teleoperation` を
先頭に付けて、このリポジトリのソースを使用してください。

#### 0. ホーム姿勢についての前提

次の4つは別物として扱います。どれか1つから他を推測してはいけません。

| 名前 | 意味 |
|---|---|
| MuJoCo Model Zero | MJCF/URDFの関節角0。モデルの組み立て姿勢 |
| Real Robot Calibration Zero | LeRobot較正の`(range_min + range_max) / 2`。モーター角0 |
| Real Robot Current Pose | 今のエンコーダー読み取り |
| Dataset Initial Pose | データセット先頭フレームのモデル関節角 |

マッピングは `motor_deg = sign × model_deg + offset_deg` です。`offset_deg` は Full CAD の
モデル角 0° に対応する実機モーター角です。逆に、較正ゼロに対応するモデル角は
`-offset_deg / sign` です。Feetech の角度換算には較正範囲の中点、エンコーダー分解能、
`drive_mode` を使います。

Full CAD MJCF とレガシーの腕別 URDF ではロボット座標系、関節フレーム、関節軸および
TCP が異なります。例えば右 `joint3` の局所軸は MJCF でほぼ −X、URDF で +X です。
Full CAD のヒンジは `limited="false"` です。較正の半範囲やレガシー URDF の範囲から、
この実機の機械端・手首・配線に対する安全範囲は確定できません。

左右の USB を確認し、以下の例を実際の `/dev/serial/by-id/` パスに置き換えてください。
このパスは USB 挿抜後の `ttyACM` 番号に依存しません。

```bash
ls -l /dev/serial/by-id/
export RIGHT_FOLLOWER_PORT=/dev/serial/by-id/your-right-follower
export LEFT_FOLLOWER_PORT=/dev/serial/by-id/your-left-follower
```

`--check-start` は両バスの ID・オフセット・範囲を較正 JSON の両側と照合し、
同一ポート、逆接続、左右を一意に識別できない場合を検出します。

#### 1. 関節ごとの情報を読む（モーターを動かさず・トルク状態を変えない）

最初に、モデル・較正・データセットから確定できる項目だけを表示します。
`inspect-dataset-mapping` はFollowerを構築して較正JSONを読みますが、接続もトルク変更も
指令も行いません。`--check-start` を付けた場合だけ現在角度を読み取ります。この際、
接続前にトルクが有効なら有効のまま、無効なら無効のまま終了し（異常終了時も同じ）、
`enable_torque()` / `disable_torque()` は呼びません。

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset inspect-dataset-mapping \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --episode 0 \
  --robot-id dual_scorpion_follower_2026_1026 \
  --output outputs/mocopi/reports/episode-001-joint-inspection.json
```

現在姿勢も確認したい場合（読み取り専用・トルク不変）:

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset inspect-dataset-mapping \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --episode 0 \
  --robot-id dual_scorpion_follower_2026_1026 \
  --right-port "$RIGHT_FOLLOWER_PORT" \
  --left-port "$LEFT_FOLLOWER_PORT" \
  --check-start \
  --output outputs/mocopi/reports/episode-001-joint-inspection.json
```

出力には左右7関節ずつ、次が入ります。

- データセット内の関節順序と`motor_id`
- MJCFの関節名・親子リンク・CAD基準幾何（回転軸・正方向回転の効果）
- モデルゼロ（0度）と較正ゼロ（モーター0度）
- 較正範囲`[min, max]`（度）と、マッピング後のモデル角換算
- `sign` / `offset_deg` / `verification_method` / `verification_evidence` / 関節ごとの`verified`
- 左右の対応（同じindexの関節名、モーターID、軸の関係）

マッピング未作成の場合、`sign`と`offset_deg`は`null`、`unverified_joints`に14関節が
並びます。これは正常です。符号とゼロ位置のオフセットは実機での測定・根拠に基づいてのみ確定できます。

#### 2. 実機の関節対応を1関節ずつ独立検証する（全身姿勢合わせ不要）

`verify-dataset-mapping`の既定`--mode joint-wise`は、**全身14関節を同時にデータセット姿勢へ
合わせる必要がありません**（`--reference-frame`はjoint-wiseモードでは禁止されています）。
1関節ずつ順番に、腕を支えながら正負の方向テストと既知の基準角度（CAD基準合わせ、90度スコヤ、
水平器、分度器、治具などで実測できる角度）を確認します。

トルク解除前には必ず「腕を手で支えて落下しないこと」の明示確認（`y`）を求めます。
拒否した場合はトルクを変更せず中止します。コマンド実行中はモーターを駆動しません。

全関節を対話形式で順番に検証するコマンド例：

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset verify-dataset-mapping \
  --mode joint-wise \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --episode 0 \
  --output outputs/mocopi/reports/episode-001-mapping-measured.yaml \
  --robot-id dual_scorpion_follower_2026_1026 \
  --right-port "$RIGHT_FOLLOWER_PORT" \
  --left-port "$LEFT_FOLLOWER_PORT" \
  --sign-test-deg 10 \
  --report outputs/mocopi/reports/episode-001-mapping-verification.json
```

`--mode calibration` は、較正の中点と CAD のゼロを一致させ、既定の符号と
`offset_deg = 0` を使う `calibration_assumed` マッピングを生成します。用途は Dry-run
での数値検証と、`--allow-without-replay-report` を付けたオフライン FT 変換です。
旧形式の `lerobot_calibration_midpoint` は `verified: true` と記録されていても同じ状態です。
実機では、14 関節の符号とオフセットを実測した `physically_verified` マッピングが必要です。

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset verify-dataset-mapping \
  --mode calibration \
  --overwrite \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --episode 0 \
  --robot-id dual_scorpion_follower_2026_1026 \
  --output config/mocopi/hardware/dual_scorpion_follower_2026_1026-mapping.yaml
```

特定の関節だけ手動で検証し、未測定関節を`verified: false`のまま一時保存するコマンド例：

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset verify-dataset-mapping \
  --mode joint-wise \
  --arm right \
  --joints right_joint3 \
  --existing-mapping config/mocopi/hardware/dual_scorpion_follower_2026_1026-mapping.yaml \
  --allow-partial \
  --output config/mocopi/hardware/dual_scorpion_follower_2026_1026-mapping-v2.yaml \
  --robot-id dual_scorpion_follower_2026_1026 \
  --right-port "$RIGHT_FOLLOWER_PORT"
```

実機で1関節ごとに記録した測定ファイル（方向テスト＋既知モデル角・根拠）から検証・生成することもできます：

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset verify-dataset-mapping \
  --mode joint-wise \
  --measurements config/mocopi/hardware/measured_joints.yaml \
  --existing-mapping config/mocopi/hardware/dual_scorpion_follower_2026_1026-mapping.yaml \
  --allow-partial \
  --output outputs/mocopi/reports/episode-001-mapping-measured.yaml \
  --robot-id dual_scorpion_follower_2026_1026
```

各関節の手順は次のとおりです（**全関節を MID へ揃える操作も他関節の同時姿勢合わせも不要**です）。

0. トルク解除前の明示確認（腕を支える）に `y` で応答する。
1. 1点基準で `offset_deg` を求める場合はサーボホーン直結（減速比1:1）であるか確認する。
   減速比が未知・非直結の場合は、机に干渉しない範囲で各関節2点以上のモデル角度（例: `'0, 45'` や `'0, 90'`）を実測して傾きも検証する。
2. 机上や可動端付近にある関節（例: `joint5` 等）は無理に両側へ振る必要はない。テスト方法選択時に **`+` または `-`（動かせる片側1方向のみ）** を選ぶか、両側が空いていれば Enter（`both`）を選び、対象関節**だけ**を `10度`（`--sign-test-deg`）以上動かしてEnter。他の関節が5度を超えて動いた場合は失敗とする（`--max-other-joint-delta-deg`）。
3. その関節の既知のモデル角度（例: `0`、`90`、または2点以上 `'0, 45'`）と測定根拠を入力し、その角度に合わせた状態でEnter（他関節は机に置いたまま等でよい）。
4. 未測定のまま残す場合は `'skip'` または `'unmeasured'` を入力する。ツールが推測で `offset_deg` を埋めることはしない（`verified: false`, `offset_deg: null`）。

`--mode poses` は3〜5種類の全身姿勢から最小二乗フィットを行う従来方式です（すべての全身姿勢を
安全に再現できる場合のみ使用）。

`--allow-partial` は測定済み関節を保存します。次の回はその出力を `--existing-mapping`
に指定し、新しい出力先を使います。較正・モデルのハッシュが一致する測定記録を引き継ぎます。
測定 YAML は `joints` 配下に `right_joint5` などの関節名で記録します。各関節で、
測定方法と基準を `measurement_basis` に、対応する実測角を `model_angles_deg` と
`motor_angles_deg` の同じ順序で記録してください。1 点の場合は、別途 `direction_test`
と `direct_drive_confirmed: true` が必要です。

次の場合は `--allow-partial` が必要です。実行には全関節の実測完了が必要です。

- 方向テストで必要量動いていない、または両方向試験で反転しない
- `motor_id` や MJCF `model_joint` が一致しない
- 基準角度が未測定、または測定根拠が記載されていない
- 1関節でも`verified: false`が残る

#### 3. 現在姿勢と軌道を読み取り専用で確認する

`--check-start` はモーターバスの照合とエンコーダーの読み取りを行います。初期移行の各ステップについて
TCP の World Z、両腕の各リンクの最小 Z、自己・アーム間・床の接触、角度制限を JSON に記録します。
`lift-first` は最初に `joint3` と `joint5` を揃えます。手先の上下は姿勢によって決まるため、World Z の
記録で確認してください。`auto` は直線経路を先に評価します。データセット本体も実行と同じ補間で検査します。

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset replay-dataset \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --episode 0 \
  --mapping config/mocopi/hardware/dual_scorpion_follower_2026_1026-mapping.yaml \
  --robot-id dual_scorpion_follower_2026_1026 \
  --right-port "$RIGHT_FOLLOWER_PORT" \
  --left-port "$LEFT_FOLLOWER_PORT" \
  --max-joint-speed-deg-s 5 \
  --initial-move-strategy lift-first \
  --check-start \
  --report "outputs/mocopi/reports/episode-001-preflight-$(date +%Y%m%d-%H%M%S).json"
```

実行準備には次の実測が必要です。

- Full CAD の親子リンクを基準に左右各7関節の対応角を記録します。支持した腕上で、機械端から離れた
  連続区間の2点以上を測ると符号とゼロ差を同時に求められます。移動を伴う計測は現場で腕を支持し、
  トルク操作の可否を決められる操作者が担当してください。
- 各関節の使用範囲を較正済みのモーター角で測り、左右の `joint_limits_deg.min` / `.max` に
  `joint0..6` の順で書きます。手首や配線に余裕がある範囲とその測定方法を
  `joint_limits_evidence` に記録します。配線を含む実機の通過空間を、移行と本編の両方で確認します。
- `dual_scorpion.agent.scene.v1` 形式で、
  机の天板上面の高さ・四隅（または中心、幅、奥行き、向き）・厚み、45 cm 支持棒の中心・軸方向・直径、
  および Full CAD の原点・軸との位置関係を記録します。占有物がある場合は寸法と位置を追記します。
  計測精度と実機形状のばらつきをカバーする `collision_margin_m` を記録してください。
  Full CAD の衝突メッシュを用い、支持棒は外接箱で扱います。
  [実測シーンの形式](SCORPION_REAL_AGENT_HARNESS.md#measured-table-and-45-cm-support-stick-scene)
- 固定する左右グリッパーの Full CAD `joint7` 角と実機の生エンコーダー値を、シーン YAML の
  `replay_gripper_poses.left` / `.right` に `model_deg`、`encoder_count`、`measurement_basis` として
  記録します。生値はローカル設定で下記の `raw_position` を確認できます。再生中も読み取りで固定姿勢を確認します。

```bash
for arm in left right; do
  uv run --no-sync --active python -m telegrip.mocopi.agent \
    --config config/mocopi/agent.local.yaml gripper-state --arm "$arm"
done
```

実測済みのマッピングに切り替え、同じ Dry-run に `--scene-geometry <実測シーンYAML>` を足します。
`initial_transition.modeled_safe` はサンプルしたモデル内の結果です。
`initial_transition.safe` と `preflight.ready` は実測シーン、実測の関節対応、関節範囲などの条件も含みます。
レポートの `preflight.blockers` と `trajectory_geometry` を確認し、机との距離が出ることを確認してください。
測定または姿勢が変わったら、現姿勢から新しいレポートを生成します。

#### 4. 操作者の監督下で再生する

`preflight.ready: true` は開始誤差が 2° 以内であることを含みます。
監督下で、同じ実測ファイルとポートを指定し、`--check-start` を `--execute` に置き換えます。
実行用には新しい `--report` パスを指定します。ソフトウェアは指令前に現姿勢で再検証します。
2° を超える初期移行を行う場合、`preflight.ready_with_initial_move: true` と全ステップを操作者が
確認し、開始姿勢からの移行を別途明示的に許可したときに `--allow-initial-move` を付けます。

指令間隔は 5°/s（既定値）と 0.5°/指令の上限で補間されます。必要なトルク有効化の前に、
現在位置を保持目標として書き込み、実機の目標レジスターを読み返して照合します。エンコーダーの遅延、
追従誤差、関節制限、モデル上のクリアランス違反を検出すると再生が止まります。
動作開始後の中止では新鮮なエンコーダー値が得られた場合に HOLD を試みます。
レポートで `hold_sent` または `hold_error` を確認してください。
左腕172〜173フレームの手先回転誤差警告はレポートに記録されます。

#### 5. 実機検証済みマッピングを変換データへ適用し FT 用データセットを生成する（`export-ft-dataset`）

実機再生（`episode-001-hardware-replay.json` の `status: "complete"`）で動作確認した後、
元の変換データセット（`q_model` 14次元・非改変）の `observation.state` / `action` に対し、
検証済みマッピング `q_motor = sign * q_model + offset_deg` を適用して実機モーター座標系の
LeRobot v3 FT データセットを新規出力できます（既定では16次元 `right_joint0..6 + right_gripper(0.0) + left_joint0..6 + left_gripper(0.0)`、`--arm-only` で14次元）。

```bash
PYTHONPATH=telegrip_teleoperation uv run --no-sync --active python -m telegrip.mocopi.dataset export-ft-dataset \
  --dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --mapping outputs/mocopi/reports/episode-001-mapping-measured.yaml \
  --replay-report outputs/mocopi/reports/episode-001-hardware-replay.json \
  --output outputs/mocopi/datasets/episode-001-ft-motor16 \
  --repo-id local/mocopi-episode-001-ft-motor16 \
  --image-key observation.images.head
```

- グリッパー値は物理収録されていないため一定値（`--gripper-value 0.0`）として補完され、`meta/mocopi_ft_dataset.json` に `gripper_synthesized_constant: true` として明記されます。
- `--replay-report` なしの事前テスト出力は `--allow-without-replay-report` を明示した場合のみ許可されます。

#### 未検証として残る項目

- Full CAD MJCFの関節限界は未測定。±180度はプレビュー用で、実機限界ではない。
- 机・周辺設備などのクリアランスは `--scene-geometry` に記録した実測形状に対して評価します。
- 実機TCPの物理的な絶対精度は外部計測していない。レポートのTCP誤差はモーター角と
  モデルFKからの推定。
- joint-wiseマッピングの`sign`と`offset`は操作者の確認に基づく。`scale`は直接駆動の
  1:1を前提とし、外部計測ではない。
- 実機の機械的ストッパーと較正範囲の一致は確認していない。較正範囲はLeRobotの
  `range_min`/`range_max`であり、物理限界の測定値ではない。

## データセットを読み込み・検証する

生成したデータセットは、学習や共有の前に読み込みと整合性の確認ができます。
人の姿勢データと関節角データのどちらも指定でき、種類は `meta/` の内容から自動で判定します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset verify \
  --dataset outputs/mocopi/datasets/demo-001
uv run --no-sync --active python -m telegrip.mocopi.dataset verify \
  --dataset outputs/mocopi/datasets/demo-001-joints \
  --output outputs/mocopi/reports/demo-001-joints-verify.json
```

LeRobotの通常APIで読み込み、metaのスキーマ、エピソード数、状態とactionの寸法、
グリッパー項目がないこと、頭カメラ映像が実際にデコードできること、時刻がエピソード格子に
一致することを確認します。`action` が次のフレームの人の手の姿勢（関節角データでは次の
関節角）に一致することも、フレームを抜き出して検算します。新CADモデルで生成した関節角
データが実機再生可能と主張している場合は失敗として報告します。
失敗があると終了コード1で終了し、`errors` に失敗したチェック名が並びます。
これは学習前の機械的な読み込み確認で、mocopiや実機の測定精度を評価するものではありません。
人の姿勢データでは、カメラ・mocopi・固定FPS格子の保存時刻が有限であること、
エピソード内の格子時間差がLeRobotのtimestampと一致すること、カメラとmocopiの時刻差が
`meta/mocopi_dataset.json` の `max_sync_s` 以内であること、カメラ/mocopiのフレーム番号が
エピソード内で降っていないことも確認します。レポートには格子誤差とカメラ/mocopi時刻差の
最大値が出ます。
指標の定義は [MOCOPI_EVALUATION.md](docs/MOCOPI_EVALUATION.md) を参照してください。

## 実機の再生計画を検証する

まずMuJoCoで映像と腕の動き、生成された計画とレポートを確認し、次を実行します。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-real \
  --plan outputs/mocopi/plans/episode-001.json
```

このコマンドはモーターを接続せず、モデルのハッシュ、関節の更新速度、
シミュレーション上の目標との差を検証します。新CADモデルは関節限界が未測定のため、
数値の仮範囲内でのシミュレーション確認のみで、`hardware_replay_allowed: false` と表示します。
記録が `--fake` の場合は、検証時に
`--allow-synthetic` が必要です。位置誤差の既定上限は25mmです。超えた場合は、
MuJoCoの再生で `--slowdown 3` などを指定して計画を作り直してください。
別のURDFを使った計画では、検証にも同じ `--left-urdf` / `--right-urdf` を指定します。
左右のシミュレーション上の回転誤差も出力されます。例えば作業上の許容値が20度なら、
検証と実機実行のそれぞれに `--max-sim-orientation-error-deg 20` を追加すると、
どちらかの腕のいずれかのフレームで超えた計画を拒否します。既定では回転の上限は設定しません。
この角度はURDF上の値であり、実機の手首角度の外部計測値ではありません。

## 実機で再生する

**新CADモデルの計画は実機へ再生できません。** 実機の関節限界・原点・回転方向とCADの対応を
確認するまで `--execute` は拒否します。以下は旧URDFモデルを実機と照合できた場合の手順で、
新モデルの安全性を示すものではありません。

実機の左右ポート、校正済みrobot ID、使用したURDF、モーター回転方向を先に確認します。
記録時のテープ範囲は自動検出されず、再生計画は衝突判定を行いません。
人・障害物との距離、可動範囲、緊急停止手段を確認し、近くで停止できる状態で実行してください。
本機能は実機未検証です。通常の [AGENT_GUIDE.md](AGENT_GUIDE.md) に従って先に実機を校正してください。

```bash
export RIGHT_FOLLOWER_PORT=/dev/ttyACM0  # 実際の右腕ポートへ変更
export LEFT_FOLLOWER_PORT=/dev/ttyACM1   # 実際の左腕ポートへ変更
export ROBOT_ID=my_robot                 # 実際の校正IDへ変更
uv run --no-sync --active python -m telegrip.mocopi.dataset replay-real \
  --plan outputs/mocopi/plans/episode-001.json --execute \
  --left-port "$LEFT_FOLLOWER_PORT" --right-port "$RIGHT_FOLLOWER_PORT" --robot-id "$ROBOT_ID" \
  --report outputs/mocopi/reports/episode-001-real.json
```

実行時は既存の校正ファイルとモーター側の設定を照合し、関節の現在位置が計画の開始位置から
各2度以内であることを確認します。位置モードの左右 `joint0`〜`joint6` だけを使用し、
グリッパーの読み取り・指令は行いません。関節の指令差は1更新0.5度・毎秒15度以内です。
計画から5度を超えて遅れた場合は停止し、取得できた範囲のレポートを保存します。
終了時は実機の現在位置を保持する指令を出し、トルクは有効のまま接続を閉じます。
途中停止は **Ctrl+C** です。通信が失われた場合はソフトから停止指令を届けられないことがあります。

レポートの `measured_fps` と `tracking` に、実際の関節角と目標の差、URDFとエンコーダーから
計算した手先位置・向きの差が出ます。後者は独立した外部計測ではなく、
URDFの誤差やたわみを含む実際の手先位置精度を直接測った値ではありません。

### 実機の関節フィードバックをLeRobot形式で確認する

実機再生後に保存した計画とレポートから、関節の読み取りと送信指令を別のデータセットにできます。
このコマンドは保存済みファイルを読むだけで、ロボットに接続しません。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset convert-real \
  --run outputs/mocopi/plans/episode-001.json outputs/mocopi/reports/episode-001-real.json \
  --output outputs/mocopi/datasets/episode-001-feedback --repo-id local/mocopi-feedback
```

複数の再生結果をまとめる場合は `--run 計画.json レポート.json` を繰り返します。
計画とレポートのハッシュ、URDF、左右の関節数、読み取り順序と時刻を照合します。
途中停止した再生も、2フレーム以上の読み取りがあれば保存された部分を変換し、状態を記録します。

| 項目 | 実機フィードバックデータの内容 |
| --- | --- |
| `observation.state` | このフレームで読み取った左右の関節角14値 |
| `action` | 次のフレームでソフトが送信した左右の関節指令14値 |
| `observation.planned.state` / `action` | 対応する現在・次のシミュレーション計画の関節角 |
| `observation.execution.time` | 現在・次の読み取り後のPC経過時刻と、計画上の時刻 |
| `observation.execution.frame` | 現在・次の計画フレーム番号と、元の人の記録フレーム番号 |

右7関節、左7関節の順で単位は度です。最後の読み取りには次の送信指令がないため除外します。
LeRobot標準の `timestamp` と `fps` は計画上の等間隔値です。実際の読み取り間隔は一定とは限らず、
上記の `observation.execution.time` と `meta/mocopi_real_feedback_dataset.json` の間隔統計を確認してください。
時刻は左右のエンコーダーを順に読み取った**後**のPC時刻で、指令の送信時刻や各モーターの同時刻の計測値ではありません。
このデータは再生の評価用で、等間隔の実機学習データとして使う場合は時刻のずれを別途扱う必要があります。

映像は含めません。人の頭カメラ映像は元の記録にあり、実機再生と同時に撮影した映像ではないため、
実機カメラの観測として混ぜません。実機側カメラの名前や設置位置も決め打ちしていません。

## 実機とシミュレーションを比較する

同じ計画、実機レポート、URDFを使って、左右の関節角の差と、エンコーダーの角度から
URDFで計算した手先とシミュレーション上の手先との差を集計します。
途中停止したレポートも、記録された範囲を比較できます。

```bash
uv run --no-sync --active python -m telegrip.mocopi.dataset compare-real \
  --plan outputs/mocopi/plans/episode-001.json \
  --report outputs/mocopi/reports/episode-001-real.json \
  --output outputs/mocopi/reports/episode-001-comparison.json
```

URDFを変更して計画した場合は、ここでも同じ `--left-urdf` / `--right-urdf` を指定します。
計画とレポートが一致しない場合やURDFが異なる場合は比較を中止します。
`tracking` の各項目に平均・95パーセンタイル・最大値が入ります。
`tcp_sim_vs_encoder_fk_m` は、同じURDFから求めたシミュレーションとエンコーダーによる推定値の差です。
この値だけでは、実機のたわみやURDF形状の誤差は分かりません。

実際の手先を外部から計測できる場合は、次の形式のCSVを作り、上のコマンドに
`--reference-csv outputs/mocopi/reports/tcp-measurements.csv` を追加します。

```csv
frame,side,x_m,y_m,z_m
```

ヘッダーの下に、計測した点ごとに `frame`（実機レポートの `frames` 内の番号）、
`side`（`left` または `right`）、`x_m,y_m,z_m`（メートル）を記入します。
値はそのフレームのエンコーダー読み取りと同じ時点の、URDFの `tcp_link` に対応する実機上の点です。
座標系は選択した左右URDFの共通の原点・軸に合わせてください。定規や外部カメラの座標を
使うときは、事前にこの座標系へ変換する必要があります。時点や座標を合わせられない測定値は、
そのまま比較しないでください。点の計測では手先の回転精度は評価できません。

追加後の `external_reference.measurements` には、外部計測点と目標の距離
`target_error_m`、外部計測点とエンコーダー＋URDF推定位置の距離 `fk_model_error_m` を出します。
フレーム番号ごとに計測した値を記入するため、停止位置だけの計測なら停止時点に対応する
フレームの評価になります。実際の計測値がまだない場合はCSVを指定せず、推定値だけを確認できます。
