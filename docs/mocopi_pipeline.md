# Mocopi と HumanGripper の収集・変換

```mermaid
flowchart TD
    A[UDP Skeleton] --> D[同一 PC 単調時計]
    B[左右エンコーダの生値] --> D
    C[頭部 C270 と任意の左右 UVC] --> D
    D --> E[追跡時刻に補間した共通 World Pose]
    E --> F[校正済み固定 TCP と Base 登録]
    F --> G[Full CAD IK と左右開閉角]
    G --> H[LeRobot v3 16チャンネル]
    H --> I[LeLab と MuJoCo]
    G --> J[実機用オフライン事前検証]
    J --> K[現場での評価]
```

## 実行

治具不要の **With Camera 版**は [片腕 Quick Start](human_gripper_quickstart.md) を使います。校正の `method` が `with_camera_table` の場合、Reference Check JSON の最上位に `"point_kind": "contact"` を入れます。各点の `robot_point_m` は固定指外角が当たる Base XYZ です。変換のチェックは `p_base_contact = T_base_tcp @ p_tcp_contact` を比較し、IK は `T_base_tcp` を目標にします。Dataset・Plan・Cube 検証・事前検証には With Camera モデルの識別情報が引き継がれます。従来の手動／専用治具レシピと Reference Check は従来どおり固定 TCP の座標を取ります。

まず [固定 TCP の校正](human_gripper_calibration.md) を完了し、[収録ポートのひな型](../config/mocopi/human_gripper_capture.example.yaml) をコピーして両側のコントローラー、モーターファイル、センサー ID、マウント ID を指定します。録画開始後、既知の非共線な3点へ TCP を当てて時刻と点の Base 座標を記録し、その後にタスクを始めます。各点を取得できる秒数とタスク開始・終了秒は、セッション基準の `timestamp_s` で記録します。

```bash
source .venv/bin/activate
mocopi-dataset capture --duration 45 --task "Pick and place the cube" \
  --reference-id workbench-epoch-A --human-gripper config/mocopi/human_gripper_capture.local.yaml \
  --output outputs/mocopi/sessions/hg-cube-01
mocopi-dataset human-gripper-build \
  --input outputs/mocopi/sessions/hg-cube-01 --calibration outputs/mocopi/hg-calibration.json \
  --reference-check outputs/mocopi/hg-cube-01-reference.json \
  --start-s 12 --end-s 22 --obstacles config/mocopi/bench.local.yaml \
  --output outputs/mocopi/datasets/hg-cube-01 --repo-id local/hg-cube-01 \
  --report-dir outputs/mocopi/reports/hg-cube-01
mocopi-dataset verify --dataset outputs/mocopi/datasets/hg-cube-01
mocopi-dataset human-gripper-replay-sim \
  --plan outputs/mocopi/reports/hg-cube-01/hand-6dof.plan.json
lelab --no-open
```

秒数は実際のタスクに合わせます。`bench.local.yaml` は既存の [障害物設定例](../config/mocopi/obstacles.example.yaml) に従い実測したテーブル等を記述します。参照チェック JSON は `mocopi_sha256` に当日の `mocopi.jsonl` の SHA-256、`points` に `{ "side": "left", "timestamp_s": 8.0, "robot_point_m": [x, y, z] }` 形式で実測点を3点以上入れます。`human-gripper-pose-at` は時刻の照合と SHA-256 の出力に使えます。参照計測を収録範囲に残し、`--start-s` と `--end-s` でタスクだけを変換します。

変換では `T_base_TCP = T_base_world @ T_world_wrist @ T_wrist_TCP` を1回適用します。従来の人体リターゲットの `translation_scale: 0.8` や初期位置アンカーはこの TCP 軌跡には使いません。上腕モードの姿勢補助には、既存の身体構造差を扱う補助タスクを使います。位置は線形補間、Quaternion は最短回転の SLERP、エンコーダは隣接値の線形補間、映像は最近傍のフレームで同期します。時間は PC で受信・取得した時刻です。カメラ露光時刻を使う場合は機材固有の遅延を別に測定してください。スケルトン、SLAM またはエンコーダに長い欠落や大きな不連続がある場合は変換を中断します。

同期元のサンプル番号と時刻、World 座標、開閉角、目標 TCP、FK、接触と失敗を `*.plan.json` に残します。Dataset の `observation.state` は同時刻の MuJoCo 関節値、`action` は次フレームの関節目標で、両方とも右7関節・右グリッパー・左7関節・左グリッパーの CAD 度です。カメラ映像は収録の実画像です。メタデータに校正 ID と合成 State の出所を保存します。ACT や VLA に使用する前に目的の画像キーとモデルの入出力次元を確認してください。実機へ出力する場合は実測した関節・グリッパーの変換と状態の単位一致が必要です。

LeLab で開くには [LeLab のローカルデータ読み込み](LELAB_INTEGRATION.md) に従って別名でキャッシュの `local/` に配置します。エピソードで `action` と `observation.state` を切り替え、時刻・単位と各チャンネルの凡例を確認できます。従来 Mocopi の収録、`convert`、`build-robot` は [MOCOPI_DATASET_GUIDE.md](../MOCOPI_DATASET_GUIDE.md) の経路を使います。

## 30 Hz の同期品質

`human-gripper-sync-report` は旧 raw も読み、指定区間の出力時刻ごとにカメラ最近傍、Pose と開閉の補間区間、欠損を数えます。30 Hz の変換では全カメラの P95 18.33 ms、最大26.67 ms、隣接取得間隔60 ms、再利用率10%を上限とし、Mocopi・SLAM・開閉は `--max-sync-s` を超える補間区間を拒否します。開閉の読取遅延の上限も検査します。出力フォルダーの `sync.json` を確認してください。短い欠測を含む場合でも長い区間の間引きや静止画の無制限再利用は行いません。

HumanGripper 付きの head 収録では JPEG エンコードと保存を別スレッドに移しました。保存が8フレーム分以上滞留した場合は、その収録を中断して取り直します。OpenCV の取得完了時刻と Mocopi UDP の PC 受信時刻を使うため、露光から受信までの遅延は同じ時計で測った外部イベントで別に測定します。30 fps 設定でも実効レートが足りない場合は照明、露出、USB 帯域やカメラの対応モードを順に確認し、同じタスク区間で品質を再測定します。

片腕モードは `--side left|right` と `--park-deg` を使います。Dataset の16関節スキーマは維持し、駐機側の角度を固定します。開閉センサーの `observation.gripper.*` に保存するのは収録した側だけです。[片腕 Quick Start](human_gripper_quickstart.md)

## LeLab でのエピソード収録・評価

[LeLab の Mocopi / HumanGripper / MuJoCo 収録](lelab_human_gripper_recording.md) に、校正結果の選択、基準点の記録、複数エピソード収録、Resume、変換、レビュー、IK 比較と仮想 Cube 評価の操作をまとめています。
