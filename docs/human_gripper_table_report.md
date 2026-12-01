# With Camera 治具不要校正の検証記録

作業基点とリモートの確認時の HEAD は `d3803b64f7b410c25c4d211202703d1124d18497` でした。下の数値は With Camera の CAD・オフライン試験の結果です。HumanGripper 完成品の形状、手首の装着誤差、机、ロボット実機はこの検証で測定していません。

| 項目 | 状態 | 結果と根拠 |
| --- | --- | --- |
| 1. 使用モデル | VERIFIED | 下記3ファイルと実際の MJCF の Mesh 447個のハッシュを保存 |
| 2. Default 混在 | VERIFIED | 基点の共有 `tracking.yaml` と LeLab の URDF 既定先は Default。新しい既定先を With Camera に統一。机上校正は Default と `variants/wrist_cameras` の指定を拒否。相対参照された共通 Mesh はその宣言を使用 |
| 3. 左右の固定 TCP | VERIFIED | `link_7` で固定した CAD ゼロ角の `link_8` 回転原点と軸。2種の URDF とコンパイル済み MJCF Site が一致 |
| 4. 左右の物理接触点 | PARTIAL | CAD 上では固定指先端の外角を選択。手元の HumanGripper との一致、樹脂・パッド、組立公差は未測定 |
| 5. TCP-to-Contact | VERIFIED | Mesh 原点、Scale、Link から TCP への変換を適用。左右の数値は下表 |
| 6. 治具なし Pivot | PARTIAL | 既存 Pivot を再利用し、机の縁とテープの手順を実装。合成で回転軸不足、接触点移動を拒否。現物実施は未検証 |
| 7. 姿勢範囲 | PARTIAL | CAD ゼロ角で平面約6°、縁約20°の半径。CAD 切断評価と合成掃引は確認。現物の縁の丸み、保持と滑りは未測定 |
| 8. 姿勢校正 | PARTIAL | 固定側の2面の法線を CAD から取得し、机軸と2方向を対応。複数姿勢と別収録を合成で検証。手合わせ精度は未測定 |
| 9. World 登録 | PARTIAL | 接触点と Base XYZ を Kabsch で登録。机と Mocopi World が異なる合成条件で復元。現物基準点は未測定 |
| 10. 対話 CLI | VERIFIED | 既存 Raw を指定し、実際の console script に合成入力を流して校正 JSON と診断を生成。物理収録の対話経路は現物未試験 |
| 11. 実行コマンド | VERIFIED | `table-cad`、`table-pivot`、`table-wizard`、`calibrate`、`check-calibration`、`evaluate-rigidity` を実装または維持 |
| 12. 可視化 | VERIFIED | 左右の接触図と面基準図、合成 Pivot の PNG・RRD を生成 |
| 13. Dataset 統合 | VERIFIED | 新規机上校正で4行・16チャンネルを書き出し、LeRobot で再読込。接触点を使う Reference Check と従来校正形式を回帰試験 |
| 14. IK と衝突回避 | VERIFIED | 机上校正の同一合成5フレームを5方式で比較。旧実収録の With Camera 接触監査を別途再実行 |
| 15. 自動テスト | VERIFIED | Mocopi・IK・Mock Motor と旧経路の回帰97件、最終対象11件、LeLab 対象10件、フロントエンドグラフ1件が通過。広い LeLab 実行は既存の動画サムネイルテストで停止したため中断 |
| 16. README・手順 | VERIFIED | 指定6文書を更新し、19段階の [Quick Start](human_gripper_quickstart.md) を掲載 |
| 17. 現物測定 | BLOCKED | 同じ角・面、閉の CAD 角、握り・屈伸・開閉・再装着・経時、Base 未使用点、シリアル制限、Cube 実機再生は0試行 |
| 18. Git の差分 | VERIFIED | `git show --stat HEAD` と最終報告の実装コミットを参照 |

## 使用ファイルと SHA-256

| ファイル | SHA-256 |
| --- | --- |
| `dual_scorpion_Full_urdf/with_camera/urdf/scorpion.urdf` | `a3f50041c63d5eb95592320f9d81b8dafcee80f2e05d4bd3d99af157c38d5a82` |
| `dual_scorpion_Full_urdf/with_camera/urdf/scorpion_ros.urdf` | `1b476a5a8ef113c631eef78dd11612c70481b66336f767f5f4c37ce4cb1f4661` |
| `dual_scorpion_Full_urdf/with_camera/mujoco/scorpion.xml` | `fbca506c9be338ebd431af3a8b05a98909b47e5038a1b106f81562b02e1b8772` |
| MJCF が参照する Mesh 447個の集約 | `55f63613225bb032712608dfa60182703eeb49084988cf6e3d542c3ca8170472` |

数値は CAD ゼロ角での評価です。実際の完全閉角は左右で測り直し、`--closed-cad-deg` へ入力してください。

| 側 | `link_7` から固定 TCP の位置 (mm) | `link_7` における固定指の接触点 (mm) | 固定 TCP → 接触点 (mm) |
| --- | --- | --- | --- |
| 左 | −20.004, 24.692, 17.756 | 13.085, 104.539, 0.990 | 33.089, 79.847, −16.766 |
| 右 | 20.004, 24.692, 17.756 | −13.085, 104.539, 0.990 | −33.089, 79.847, −16.766 |

ゼロ角の TCP 姿勢は `link_7` と同じです。可動指の軸は左 `[0.0087265, 0, -0.9999619]`、右 `[0.0087265, 0, +0.9999619]`。固定点に使うのは `integrated_camera_mount` の固定指先端に含まれる元 Mesh 頂点です。TPU と可動指、カメラの Board・レンズ・マウントは干渉チェックに含めます。新しい絶対 TCP IK・MuJoCo は `left/tcp_site`／`right/tcp_site` を固定側に載せます。従来の Legacy IK が用いた可動指側のプレビュー設定は、その既存用途に残しています。

机の縁はテープ上の点を原点として内向き +X 側だけに材料がある断面をモデル化します。CAD の支持範囲はサンプリングした全方向半径で、輪郭の許容交差を0.6 mmとしました。合成フィットと独立検証の机との整合では最大交差は約0.20 mmでした。人体、取手、物理パッドのたわみ、机縁の丸み、機械加工の誤差はこの CAD 判定の外にあります。

## IK の比較

新方式の左腕合成データは近距離の姿勢テストです。全方式の IK 成功率は5/5フレーム、接触0、補間中の接触0。これは把持タスクの性能値ではありません。

| モード | TCP 位置 RMSE (mm) | TCP 姿勢 RMSE (°) | 最小モデル距離 (mm) |
| --- | ---: | ---: | ---: |
| default | 0.001015 | 0.03452 | 8.885 |
| position-only | 0.000025 | 0.01968 | 8.892 |
| hand-6dof | 0.000040 | 0.00004 | 8.892 |
| hand-6dof-upper-arm | 0.001041 | 0.03389 | 8.886 |
| collision-aware | 0.001041 | 0.03389 | 8.886 |

旧実収録の再監査は校正法の比較から分離しました。With Camera の同じ249フレームで旧4方式の接触は11〜16フレーム、衝突回避はフレームと補間点で接触0。Cube の動力学は同じ With Camera の保存済み手作成プランを再生しました。新しい HumanGripper 実収録による把持・配置の評価はこれからです。

## 出力場所

- 左右の接触点図・姿勢合わせ図・JSON は `outputs/mocopi/reports/human-gripper-table-{left,right}-mesh/`
- 合成の机上 Calibration、対話入力、診断 PNG/RRD、5方式比較は `outputs/mocopi/reports/human-gripper-table-validation-final/test_table_contact_calibration0/` と `outputs/mocopi/reports/human-gripper-table-wizard-smoke/`
- 旧実収録の接触と合成 Cube の再検証は `outputs/mocopi/reports/human-gripper-table-with-camera-archive/` と `outputs/mocopi/reports/human-gripper-table-with-camera-scripted-cube/`

追加実装は `with_camera_cad.py`、`table_calibration.py`、`table_wizard.py`、`table_visualization.py` が中心です。既存の `gripper_*`、`contact_ik.py`、Dataset Verify・CLI、LeLab のモデル選択・表示、設定と自動テストを更新しました。With Camera の元 URDF・MJCF や既存 Dataset は保持しました。

## 変更ファイル

- `.github/workflows/lerobot-lelab.yml`、`README.md`、`config/mocopi/tracking.yaml`、`config/mocopi/human_gripper_live.example.yaml`
- `docs/human_gripper_calibration.md`、`docs/human_gripper_quickstart.md`、`docs/human_gripper_table_report.md`、`docs/ik_comparison.md`、`docs/mocopi_pipeline.md`、`docs/real_robot_evaluation.md`
- `lelab/lelab/scorpion_view.py`、`lelab/lelab/server.py`、`lelab/tests/test_dual_scorpion.py`、`lelab/tests/test_scorpion_mapping.py`
- `telegrip_teleoperation/telegrip/mocopi/__main__.py`、`telegrip_teleoperation/telegrip/mocopi/full_mujoco.py`
- `telegrip_teleoperation/telegrip/mocopi/dataset/` 内の `__main__.py`、`contact_ik.py`、`gripper_bundle.py`、`gripper_calibration.py`、`gripper_cli.py`、`gripper_hardware.py`、`gripper_pipeline.py`、`gripper_quality.py`、`replay_geometry.py`、`table_calibration.py`、`table_visualization.py`、`table_wizard.py`、`verify.py`、`with_camera_cad.py`
- `tests/teleoperators/` 内の `test_human_gripper_hardware.py`、`test_human_gripper_table.py`、`test_mocopi_full_model.py`、`test_mocopi_hardware_dataset.py`

作業開始時に存在した With Camera の切替設定、共有 Mesh の配信、カメラ付き衝突判定の差分は、今回のモデル統一に関係する箇所を実装に取り込みました。それ以外の既存差分と未追跡ファイルは保持しました。
