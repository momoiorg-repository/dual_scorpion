# HumanGripper 統合の検証結果

衝突回避、片腕 Cube シミュレーション、同期開閉の実機経路の更新は [実機評価準備の検証記録](human_gripper_followup_report.md) を参照してください。

作業対象は `dev_mocopi_convert_dataset` です。基点は `9f5f651cf0c6fadb60d4a8924c46e19dbc511541` で、開始時から存在したカメラモデル、ドキュメント、実機関連の作業ツリーの変更を保持しています。

| 確認項目 | 状態 | 根拠 |
| --- | --- | --- |
| 1. 以前のズレ | PARTIAL | 実収録の raw と人間 Dataset、保存 FK と再計算 FK は一致。現在のモデルで左右アームの接触があり、絶対 TCP 精度の測定も未取得 |
| 2. 一本線の原因 | VERIFIED | LeLab の backend が関節差分の絶対和を1系列として返し、従来 UI は1つの Area を描画。実データで修正前1系列、修正後16系列を描画 |
| 3. Mocopi Pose | VERIFIED | 本経路は Skeleton の親子合成。ルート以外の位置は rest skeleton の長さ・原点に従う。推定手首と物理センサーを区別 |
| 4. 共通固定 TCP | PARTIAL | Full CAD の固定側 link_7 にゼロ角 link_8 フレームを実装。合成試験で開閉しても不動。治具との実物照合は未測定 |
| 5. Pivot | VERIFIED | 合成の厳密解、ノイズ、外れ値、退化・異世界をテスト。実物の独立回転テイクは未収録 |
| 6. Rotation | PARTIAL | キー付き治具の既知姿勢と手首を対にし、SO(3) 平均と保持データで評価。合成試験は通過。実機治具の検証待ち |
| 7. World 登録 | PARTIAL | Kabsch と反射排除、独立点及び同一収録の参照チェックを合成検証。作業台の対応点の実測待ち |
| 8. 開閉取得・変換 | PARTIAL | 左右のバスを読み取り、Raw→物理角→CAD 度へ。別計測点・範囲・保存済みモーター校正を検証。実開閉記録は未取得 |
| 9. Dataset 変換 | VERIFIED | 合成で Recipe → 16チャンネル Parquet/動画 → LeRobot reader → MuJoCo を通過。State は合成 FK、Action は次フレームの CAD 目標。リロード時にオフセットは再適用しない |
| 10. IK 比較 | VERIFIED | 実収録の従来経路を同一エピソードで4モード比較。絶対 TCP モードの比較は合成。接触がある4計画は実機候補として FAILED |
| 11. 自動テスト | VERIFIED | 合成校正・Dataset・MuJoCo、既存 Mocopi、LeLab 多系列をオフラインで検証。実機試験を含まない |
| 12. ドキュメント | VERIFIED | README から [校正](human_gripper_calibration.md)、[パイプライン](mocopi_pipeline.md)、[IK 比較](ik_comparison.md)、[実機評価](real_robot_evaluation.md) |
| 13. コマンド | VERIFIED | 実データに `ik-compare` と `audit-episode`、試験表に `human-gripper-evaluate-trials`、新形式を合成で変換・再読込 |
| 14. Cube 実機再生 | BLOCKED | 新形式の同期開閉の実機送信、力・衝突・開始位置の現場試験、実物接触と絶対位置、独立試行が残る。評価用 CSV は0試行 |
| 15. 変更ファイル | VERIFIED | 下記一覧 |
| 16. バージョン | VERIFIED | Git 基点と実行環境を下に記載 |

## 実収録の追跡

`outputs/mocopi/sessions/episode-001` は「コップを移動する」の実収録でした。usable 区間で Mocopi 830、カメラ262フレーム。Mocopi 周期の中央値は16.45 ms、カメラは67.04 ms でした。120 Hz はこの実録の実測値ではありません。アーカイブの15 fps Dataset の最近傍ペアではカメラ－Mocopi の時刻差が P95 37.44 ms、最大144.29 ms でした。当時の `max_sync_s` は0.16 s です。新経路では補間可能な近傍とカメラの許容窓を検査し、時刻の欠落でタスク時間を圧縮しません。

Raw と人間 Dataset の左右手首を frame ID で突き合わせ、位置・回転とも差は表示分解能内でした。頭部を Mocopi 自身から取る場合は `T_world_head @ inv(T_mocopi_head)` が恒等です。SLAM の場合は収録済み head extrinsic から得た world head を用います。新しい絶対モードは従来の neutral アンカー、胴体向き補正、0.8 の位置スケールを TCP へ適用しません。従来ルートの目標と人間の物理作業点は別の参照です。

| 実データ | 行数 | Action / State | 欠損・定数 |
| --- | ---: | --- | --- |
| `episode-001-fps15-sync16` | 249 | 14 手首位置・四元数 / 49 Skeleton | Action の定数チャンネルなし |
| `episode-001-robot-final12` | 248 | 14 関節 / 14 関節 | Action の定数チャンネルなし。次 State との比較は保存精度内 |
| `episode-001-ft-motor16` | 248 | 16 / 16 motor degrees | Action 7・15 は合成値0で完全に重複。残り14は同一系列になっていない |

既存 Full CAD `default` では目標→FK の位置 RMSE が左0.188 mm・右0.205 mm、姿勢 RMSE が左6.119°・右7.061°。保存計画の関節角から FK を再計算した結果は保存された姿勢と一致しました。追跡された現物の TCP で測った値はありません。過去の実機ログ `episode-001-hardware-replay-20261123.json` はモーター校正不一致で中断し、グリッパー指令と追従測定結果を持っていません。

| IK | TCP 位置 RMSE 左 / 右 (mm) | TCP 姿勢 RMSE 左 / 右 (°) | 上腕方向 RMSE 左 / 右 (°) | モデル接触フレーム / 計 |
| --- | --- | --- | --- | --- |
| default | 0.188 / 0.205 | 6.119 / 7.061 | 14.348 / 16.431 | 11 / 249 |
| position-only | 0.001 / 0.002 | 18.851 / 33.309 | 15.255 / 17.535 | 12 / 249 |
| hand-6dof | 0.046 / 0.830 | 0.098 / 0.731 | 14.606 / 17.750 | 14 / 249 |
| hand-6dof-upper-arm | 0.290 / 0.302 | 2.214 / 1.288 | 12.515 / 16.786 | 16 / 249 |

全モードで左右とも IK の成功フラグは249/249、到達不能分類は0でした。上腕補助はこのテイクで方向誤差を下げ、接触フレームは増えました。実機の可動域や作業台の配置はこの再解析では実測していません。

## 再現と成果物

```bash
source .venv/bin/activate
mocopi-dataset audit-episode \
  --raw outputs/mocopi/sessions/episode-001 \
  --human-dataset outputs/mocopi/datasets/episode-001-fps15-sync16 \
  --joint-dataset outputs/mocopi/datasets/episode-001-robot-final12 \
  --plot-dataset outputs/mocopi/datasets/episode-001-ft-motor16 \
  --plan outputs/ik_comparison/human-gripper-integration-baseline/default/plan.json \
  --output outputs/mocopi/reports/hg-audit-rerun
```

- `outputs/mocopi/reports/human-gripper-integration-audit/` に全チャンネル Min/Max/Std、欠損、重複、時刻、段階誤差の `audit.json` と、独立描画の PNG/SVG。LeLab の前後 PNG は実 Parquet から得た同じエピソードを、各版の React コンポーネントで Firefox 描画した画面
- `outputs/ik_comparison/human-gripper-integration-baseline/` に既存4方式の条件一致、全フレーム CSV、全計画、PNG/SVG。絶対 TCP 側の比較では肘、速度、加速度、ジャーク、IK 時間も CSV/JSON に記録
- 実機評価ひな型の実行結果は `trials.json` の `unmeasured`
- `synthetic-validation/` に合成校正、16チャンネル Dataset と同一条件の4 IK 計画。CLI で読み直した `synthetic-verify.json` は3 Dataset 行、`synthetic-replay.json` は4フレームで FK の位置・姿勢再現誤差0、モデル接触0。この試験では実物の接触を生成していない

## 自動テスト

Mocopi の追跡、IK、Full model、Dataset と新規校正・変換の回帰108件が通過しました。追加のリセット検出、出力のステージング、オフライン事前検証と JSON 出力を含む最終版の HumanGripper スイート8件も通過しました。LeLab の API とデータ読み込み70件、Frontend 71件、TypeScript、Vite ビルドが通過しています。

## 変更ファイル

- Mocopi の `geometry.py`、`receiver.py`、`full_mujoco.py`。Dataset の `__main__.py`、`capture.py`、`convert.py`、`verify.py`、`episode_audit.py`、`gripper_bundle.py`、`gripper_calibration.py`、`gripper_capture.py`、`gripper_cli.py`、`gripper_pipeline.py`
- LeLab の `lelab/datasets.py`、`lelab/episode_media.py`、`lelab/scorpion_view.py`、`lelab/server.py`、Frontend の `MotionTrace.tsx` と `datasetApi.ts`
- テストの `test_human_gripper_pipeline.py`、`test_episode_media.py`、`MotionTrace.test.tsx`
- `telegrip_teleoperation/pyproject.toml` の `mocopi-dataset` CLI、README、上述のドキュメント4件＋本報告、左右の収録・校正 YAML の例、実機評価 CSV ひな型

Python 3.12.3、LeRobot 0.7.0、LeLab 0.1.0、Telegrip 1.0.0、MuJoCo 3.8.0、NumPy 2.2.6、SciPy 1.17.1、PyArrow 24.0.0、rustypot 1.15.0、Firefox 158.0.1 を使用。元のスマホ Mocopi アプリのバージョンは収録に記載されていません。比較モデルの MJCF は `fbca506c9be338ebd431af3a8b05a98909b47e5038a1b106f81562b02e1b8772`、URDF は `a3f50041c63d5eb95592320f9d81b8dafcee80f2e05d4bd3d99af157c38d5a82` です。
