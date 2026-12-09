# Dual Scorpion HumanGripper 改修・検証報告

## Git と CI

`dev_mocopi_convert_dataset` を `git pull --ff-only` で更新した。Pull 前は `bae1a09c63510f0eea1b473f28a0e874f518b634`、Pull 後は `c9f12383ea27cce178e689d26134964825a0f008`。取り込みは3コミットで、着手時の未コミットファイルとローカル設定も作業ツリーに残っている。修正はローカルにある。

Remote の Python job は `test_full_model_maps_cad_sides_and_fixes_gripper` で失敗した。旧テストがカメラを2台と数えていたところ、With Camera MJCF に固定 C270 が加わり3台になった。現在は3台の名前、C270 の 1280×720、固定ボディへの取り付けを検査する。ワークフローの変更検出に AprilTag アセットと Tracking のテストを含め、`mocopi` extra に Bleak をロックした。OpenCV の既存 headless ビルドの ArUco API と CPU 版の MuJoCo を使う。通常の CI は合成画像・ファイル・モックを使って検証する。[失敗した Actions job](https://github.com/momoiorg-repository/dual_scorpion/actions/runs/47668748118/job/146142746614) [Workflow](../.github/workflows/lerobot-lelab.yml)

独立した Python 3.12 環境で CPU、test、grpcio-dep、pi、lelab-test、mocopi の lock を同期し、`uv pip check` が通った。ワークフローの LeRobot/Scorpion 検査は 538 passed、5 skipped。skip の内訳は CUDA が必要な4件と、ローカル Policy Dataset 指定が必要な1件。LeLab は 454 passed。Node 22.23.4 の型チェック、lint、Vitest 84件、production build が通った。Remote の修正後 job は未実行。

## With Camera モデルと Mapping

12月6〜7日の3コミットで、G-Fun Sシリーズの Ø19 mm 支柱とクロスバー（SGF-0044/0045）、SGF-0265 内部コネクタ、固定 C270 のスナップオンマウント、STEP、STL、Visual/Collision Mesh、URDF、MJCF、Isaac USD、Gazebo Jetty SDF が同期された。C270 の CAD 光学フレームは `base_link` で `(17, 17, 584) mm`、俯角は 68.16°。校正・収録では実測した Table World と固定カメラの外部姿勢を使う。[CAD と組み付け寸法](../dual_scorpion_Full_urdf/default/source/gfun_cad/README.md)

| 現行生成物 | SHA-256 |
| --- | --- |
| With Camera MJCF | `52fb9de4d9e684c567441e1ccba8cb26b68878d5b16ab805e296ed430cdec460` |
| With Camera URDF | `12cf653f94e47d53307354becf8b5d962e89b7fd5c49570f0e718831b55fee5f` |
| With Camera ROS URDF | `1d0c625d5da1be974f54fb560fc9153a1d96ebf508c9c88cefa84bf0fdafb27b` |
| Isaac USD stage | `fc2d0ea8a9850511734a6bafafa64a3b3458a5fee95f059e7bb939014ce78d5c` |

生成元の `SHA256SUMS`、ROS2 Jazzy の `check_urdf`、URDF と ROS URDF と MuJoCo の左右 TCP FK の一致を確認した。Isaac 同梱 USD ライブラリで3カメラの stage を読み込んだ。Isaac の制御と物理、Genesis の再計算、Jetty の実行は未検証。手元の Gazebo Harmonic 8.15 は Jetty の SDF 1.12 を読み込めなかった。[モデル配布と生成元](../dual_scorpion_Full_urdf/README.md)

Pull 前後で16個の関節要素が同一だった。Verified Mapping、関節順・符号・オフセット、Motor Zero、Leader/Follower 変換は従来値を使用する。過去の記録を現在のモデルで表示する際は、既知の旧ハッシュと現在のハッシュの組に限定して、LeLab の運動学ビューを許可する。通常の光学 IK、MuJoCo、LeLab の表示には現行 With Camera を使い、実機用 Mapping と校正の照合は現在のモデル ID で行う。

## 旧録画の原因分析

`hg-dual_Pick_and_place_the_cube_2_all.tar.gz` は gzip と tar の検査を通過し、7,710メンバーを列挙できた。解析に関連するキャッシュ済み63メンバーはアーカイブの内容と照合した。6テイクのうち、既存 Dataset が採用した 0001・0002・0005 と、その Plan および16ch Parquet を比較した。旧収録の光学・BLE・外部真値の列は未収録。

以下の水平範囲は XY 外接矩形の対角長。旧 World は従来校正で、今回の Table World とは別の参照である。LeLab の保存関節から読む FK は Dataset FK 列に対応する。

| 旧テイク | フレーム | アーム | Native Wrist mm | 旧 World Wrist mm | 旧 Pivot TCP / IK Target mm | IK FK mm | Dataset FK mm | 位置 / 姿勢 IK RMSE |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 0001 | 422 | 右 | 333.5 | 335.5 | 215.9 | 208.9 | 208.6 | 2.15 mm / 2.04° |
| 0002 | 370 | 右 | 285.8 | 288.3 | 200.8 | 200.3 | 200.1 | 0.29 mm / 1.52° |
| 0005 | 407 | 右 | 334.1 | 309.4 | 186.9 | 186.5 | 186.5 | 0.42 mm / 2.15° |
| 0005 | 407 | 左 | 172.8 | 163.1 | 115.8 | 115.5 | 115.5 | 0.29 mm / 2.37° |

0005 の右腕は、旧 World Wrist から既存 Pivot TCP へ進んだ時点で X 範囲が 265.7 → 84.7 mm、3D 軌跡長が 940.5 → 667.0 mm、水平最大2点間距離が 293.9 → 166.7 mm に変化した。Wrist と旧 Pivot TCP の水平フレーム間移動は、比較できた376点中6.1%で反対向きだった。要因は手首回転に従って回る旧固定オフセットで、IK に届く前の軌跡を変えていた。左右別々の Neutral Anchor も相対位置を変え、同テイクの初期位置補正の左右差は118.3 mmだった。

診断用 Zero Offset で固定オフセットと左右別の開始位置補正を除くと、0005 右腕の水平範囲は309.4 mmになった。旧テイクでは実物の固定指 TCP を独立に測っていないため、この値は手首から導出した比較値である。旧 IK には右腕最大 600°/s、最大 19,625°/s² の変化もあり、関節連続性は別途改善対象とした。

現行 With Camera MJCF で3本を運動学再生し、計1,199フレームの保存済み FK との差は位置・姿勢とも0、モデル内の衝突フレーム数も0だった。LeLab はこれらの既存 Dataset の16ch を読み込んだ。各テイクの速度、加速度、躍度、左右相対距離、方向およびオフセット比較は監査 JSON に含む。[軌跡範囲グラフ](../outputs/mocopi/reports/cube-tracking-c9f12383/recorded-xy-span.png) [0001](../outputs/mocopi/reports/cube-tracking-c9f12383/attempt-0001.json) [0002](../outputs/mocopi/reports/cube-tracking-c9f12383/attempt-0002.json) [0005](../outputs/mocopi/reports/cube-tracking-c9f12383/attempt-0005.json) [MuJoCo 再生](../outputs/mocopi/reports/cube-tracking-c9f12383/latest-mujoco-replay.json)

LeRobot の Dataset ローダーは、旧3エピソードの1,196サンプルと、合成光学テイクの10サンプルを読み込んだ。いずれも30 FPSで、先頭の state と action は各16要素。旧データは Head と左右 Wrist、合成テイクは Head の映像を復号できた。再生計画と学習用サンプルのフレーム数には、各エピソード末尾の next-action がない分だけ差がある。

## 実装と検証の範囲

| 領域 | 実装・ソフトウェア検証 | 実測待ち・運用上の制約 |
| --- | --- | --- |
| mocopi と既存 Pivot | 従来の Mode A、UDP、校正、録画互換を維持。Zero Offset では旧 Pivot と Neutral Anchor の平行移動を除いた。旧 Cube で差を再現した。 | 光学と同時に測った Twin テイクは未収録。 |
| AprilTag と Table World | サブピクセル、歪み補正、IPPE、共同 PnP、外れ値、タグ幅・角度・再投影・信頼度、固定カメラ移動検出。左右筐体タグの相対姿勢を別スイープで検証。指先タグ0・1・4・5を既定で無効化し、印刷物から外した。合成画像の既知水平移動200 mmを誤差3 mm未満で復元した。 | C270 における検出率と机寸法、貼付位置を実測する。側面28 mm黒枠は設定の初期値。 |
| Optical Pivot と TCP 軸 | `Rᵢd+tᵢ=c` で固定接触点を推定し、ランク・条件数・姿勢広がり・残差・不確かさを記録。治具軸から姿勢を求め、接触点、固定 TCP、可動指軸を区別して独立データで検証。 | 左右の治具と実測の TCP 座標内接触点が必要。 |
| 共通 World と姿勢転写 | 同一物理参照点を使った `Table World ← Mocopi World` と `Robot Base ← Table World`。SE(3)、m、XYZW。合成データで登録と `inv(T_table_wrist) · T_table_tcp` の時系列を検証。Mode E は登録済みの肩・肘方向を姿勢制約へ渡す。 | 実記録での Wrist-to-TCP 変動、再現性、誤差原因の切り分けは独立参照を伴う同時収録が必要。Mode B の独立 Wrist/IMU World 校正を取得する専用 UI は未提供。 |
| WT901BLECL | 左右 BLE 割当、再接続、通知とレジスタ応答、SI 単位、ホスト受信時刻、周波数・ジッター・受信間隔からの欠落推定。モック同時接続と再接続を検証。静止バイアス・重力と、独立スイープによる取付回転・時刻差を保存。レバーアームは実測値を使う。 | 手元のスキャンで広告が未検出。2台の同時実測周波数、磁気干渉、レバーアーム・レイテンシの物理評価待ち。 |
| Fusion と同期 | 品質付き ESKF、レバーアーム補償、短時間の予測、遮蔽・回復・喪失を分離。疎なオフライン平滑化、SLERP、30 Hz への変換。有効時刻への重なりを検証。取得時刻付きの映像とセンサー行を生データに保持する。 | 長時間遮蔽後や BLE 時刻の実測、独立真値に対する回復誤差は未検証。 |
| IK と変換 | 旧モードと時系列7DoFを比較できる。前フレーム初期値、姿勢補助、関節制約、速度・加速度・Jerk、姿勢と衝突・区間検査を評価。到達不能や同期欠落を検出し、品質不合格時に Dataset 出力を拒否。保存済み Parquet の FK と next-action を再検証。 | 実機の許容速度・加速度を計測・確認した承認済み Mapping が必要。 |
| LeLab | 既存の Recording にタグ設定、印刷、校正、BLE 画面、C/D/E の光学収録、多センサーの Raw 保存、採否、再変換、一括ジョブ、比較、定量評価、3D 参照軌跡、同期 MP4 を統合。 | 複数テイクの光学出力は一括変換後に既存の Datasets 画面で結合する。すべてのライブ Wrist 画面・センサー波形と16段階を通した単一の Wizard は未提供。 |
| Dataset と学習 | 30 FPS、従来の右7＋開閉、左7＋開閉の16chを保持。追跡・校正・モデル・FK を補助ファイルへ保存。合成テイクと旧 Dataset の読み込みを確認。 | 新方式の実録からの ACT 学習と、実世界での把持・配置成功率は未計測。 |

左右 IMU は WT901BLECL の標準 `0x61` と、磁場・クォータニオンの `0x71` レジスタ応答を区別して記録する。内部時刻やパケット連番のない通知では、ホストの受信時刻と受信の間隔を使う。C270 の V4L2 は MJPG 1280×720・30 FPS を広告した。検査時には別プロセスがカメラを開いており、動作中の設定は640×480・30 FPSだった。光学校正の 1 px、300 mm 移動の 10 mm、固定点の 5〜10 mm、姿勢5°、稼働率95%の目標は実測待ち。[WITMOTION 公式 BLE SDK](https://github.com/WITMOTION/WitBluetooth_BWT901BLE5_0) [Sony mocopi 骨格 SDK](https://xyn.sony.net/hubfs/developer/mocopi/technical/doxgen/English/struct_mocopi_1_1_mobile_1_1_sdk_1_1_skeleton_data.html)

取り付け写真では、写真2から右の上面用 ID 6、写真3から右の側面用 ID 7 を `tag36h11` で検出した。画像上の黒枠最短辺はそれぞれ約116 px、260 px。配線がタグに重なる写真1と、タグが大きく傾く写真4・5は検出できなかった。C270 からの寸法・検出率・同時観測と、開閉をまたいだ相対姿勢の安定性は次の実測で確認する。

| 証拠 | 結果 |
| --- | --- |
| Implemented / Unit Tested | 幾何、校正、BLE、同期、融合、IK、Dataset、Mapping 回帰を実装し、対応するテストを実行。 |
| Synthetic Data Verified | 生成した ChArUco と筐体タグのソフトウェア検出、既知の TCP と外部変換の復元、遮蔽、IK、16ch 学習スキーマを検証。 |
| Integration Tested | LeLab Backend の模擬カメラ・エンコーダで、校正、光学収録、採否、一括変換、評価、16ch 保存、MuJoCo の同期 MP4 取得を検証。 |
| LeLab E2E Verified | FastAPI の実ルーターでモック経路を通し、フロントの操作と API 要求を Vitest でも確認。実ブラウザの LeLab で指先を除いた8枚の印刷生成、保存済み合成テイクの再変換、評価 JSON の生成、MuJoCo 同期 MP4 の読み込みと1コマ送りを確認。実機での通し実験は未検証。 |
| Recorded Real Data Verified | 旧 Cube の生収録、変換済み関節、LeLab 取り込みと MuJoCo kinematic replay を検証。 |
| Local CI Verified / Remote CI Verified | ローカルの該当ジョブは通過。修正後の Remote CI は未実行。 |
| Real Hardware Verified / Pending Hardware Validation | 状態取得と V4L2 対応モードを確認。C270 の光学校正、WT901BLECL の同時受信、エンコーダ実測、実機再生と学習評価は未実施。 |

## ファイルと実験の開始

| 区分 | パス |
| --- | --- |
| 既存ファイルを変更 | `.github/workflows/lerobot-lelab.yml`、`pyproject.toml`、`uv.lock`、`README.md`、`docs/lelab_human_gripper_recording.md`、`lelab/lelab/{mocopi_recording,scorpion_view,server}.py`、`lelab/frontend/src/components/{UrdfViewer,dataset/ScorpionEpisodeViewer,recording/MocopiCameraSettings,recording/MocopiRecording}.tsx`、`telegrip_teleoperation/telegrip/mocopi/dataset/{__main__,camera_probe,camera_writer,gripper_bundle,gripper_pipeline,recording}.py`、`lelab/tests/test_mocopi_recording.py`、`tests/teleoperators/test_mocopi_full_model.py` |
| 着手時の作業ツリーから拡張 | `config/mocopi/apriltag_board.default.yaml`、`docs/human_gripper_manual.md`、`lelab/lelab/tracking_studio.py`、`lelab/frontend/src/components/recording/TrackingStudioPanel{,.test}.tsx`、`lelab/tests/test_tracking_studio.py`、`telegrip_teleoperation/telegrip/mocopi/{apriltag,calibration_tcp.py,calibration_vision.py,imu,fusion,sync.py,ik_temporal.py,tracking_modes.py,dataset/evaluation_experiments.py,dataset/pipeline_v2.py,dataset/root_cause_audit.py}`、`tests/teleoperators/{test_apriltag_and_vision_cal,test_evaluation_and_pipeline_v2,test_imu_fusion_and_modes,test_phase1_audit,test_temporal_ik}.py` |
| 今回追加 | `lelab/frontend/src/components/recording/{OpticalCalibrationControls,TrackingReview,WitMotionSetup}.tsx`、`telegrip_teleoperation/telegrip/mocopi/imu/witmotion.py`、`tests/teleoperators/test_mocopi_witmotion.py`、`docs/human_gripper_optical_tracking.md`、本報告。ローカルの旧収録監査は `outputs/mocopi/reports/cube-tracking-c9f12383/`。 |

1. 左右の筐体と机のタグを貼り、黒枠と机上座標を測る。WT901BLECL を使う場合は筐体へ固定し、片側ずつ通電して左右を割り当てる。
2. LeLab の **Recording → Mocopi, HumanGripper or MuJoCo recording → 統合スタジオ** を開き、C270 と左右のエンコーダを確認する。**カメラ・座標校正** で ChArUco、机、筐体、光学 Pivot、TCP 軸、Robot Base を校正する。
3. **Mode C** で X/Y 各100、200、300 mmと固定点回転を収録し、**定量評価** へ独立の参照距離を入力する。次に Cube を収録し、採用テイクを変換して MuJoCo と撮影動画を比較する。
4. Mode D/E の実測比較では、時刻と筐体から IMU までの校正、mocopi の World 登録を追加する。同じ Raw で比較し、遮蔽・静止・Wrist-to-TCP の試行を別記録にする。LeLab の学習用出力を用い、同一条件で Pick、Place、全体成功率と準備・校正時間を比較する。[LeLab の詳しい操作](human_gripper_optical_tracking.md)
