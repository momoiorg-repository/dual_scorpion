# LeLab 複数エピソード収録の検証

基準は `dev_mocopi_convert_dataset` の `c87405773f86a12cf3e82eea0574ed192dd08308` です。検証環境は LeRobot 0.7.0（ローカル実装、Dataset v3）、LeLab 0.1.0、MuJoCo 3.8.0、PyAV 15.1.0、Firefox 158.0.1 です。

| 項目 | 状態 | 結果 |
| --- | --- | --- |
| 1. LeLab 再利用 | VERIFIED | Recording のルート、既存 URDF Viewer、Episode Viewer、動画、関節グラフ、アップロードを使用 |
| 2. 収録モード | VERIFIED | 従来 Leader/Follower を保持。Mocopi CLI で2エピソード、HumanGripper GUI で10エピソード、MuJoCo API で仮想3カメラ付き1エピソード |
| 3. 進行と撮り直し | VERIFIED | Firefox で撮り直し、一時停止・再開、Reset スキップ、停止後 Resume。12テイク中10採用。100件管理を Mock で検証 |
| 4. ライブプレビュー | PARTIAL | 合成入力で絶対 TCP、MuJoCo FK、グリッパー角の反映を確認。ブラウザ録画の入力源はタイミング制御用 Mock。実機センサーの連続追従と3D上のマーカー表示は未確認 |
| 5. ロボットモデル | VERIFIED | 下記 With Camera 3ファイルと共有メッシュ。校正、Plan、Dataset に識別情報を保存 |
| 6. 机上校正 | VERIFIED / BLOCKED | GUI 測定入力と同じリクエストから独立検証付きの合成 Calibration JSON が生成された。現物の接触点一致、絶対位置と開口角は未測定 |
| 7. Dataset 変換 | VERIFIED | 10エピソード60行、H.264動画付き単一 LeRobot Dataset の再読込と Verify に成功 |
| 8. Resume と復旧 | VERIFIED / PARTIAL | 途中停止、ブラウザ再読込、バックエンド再起動後のレビュー、既存 Dataset への追加、未完了のテイクの検出、公開ディレクトリの復元を確認。物理機器の抜線、実際のディスク枯渇は未検証 |
| 9. パフォーマンス | PARTIAL | Raw の専用書き込み経路と間引くプレビューを分離。15 Hz のカメラの30 Hz判定を拒否。長時間の3台実カメラ負荷は未測定 |
| 10. ブラウザ画像 | VERIFIED | `outputs/mocopi/reports/lelab-recording-verification/` に収録、停止、レビュー、校正の PNG を保存 |
| 11. スキーマ | VERIFIED | Action と State に右7軸＋顎、左7軸＋顎の16チャンネル。各エピソードの時間窓で次フレーム Action を照合 |
| 12. LeRobot 互換 | VERIFIED / PARTIAL | LeRobot v3 の create／resume／finalize と PyAV 動画読込。ACT・PI0.5 の学習ジョブは未実行 |
| 13. Hub | VERIFIED / PARTIAL | 既存 API の private 指定、説明、エピソード数を Mock で確認。外部への送信は未実施 |
| 14. 自動テスト | VERIFIED | LeLab 65件の収録・動画、別に API/Hub 2件。パイプライン・校正・管理17件。管理と実機再生 Mock 10件（管理は重複）。Frontend 4件、TypeScript とビルドも完走 |
| 15. End-to-end | VERIFIED / PARTIAL | Firefox で10件の HumanGripper 合成収録からレビューまで完了。5種類の IK、運動学的再生に成功。実収録からの Cube 把持は未検証 |
| 16. 回帰 | VERIFIED / PARTIAL | 変更対象の Leader/Follower バックエンド、グラフ、以前中断した `test_extract_thumbnails_one_pass` を再実行して合格。実機の Leader/Follower 収録は未実施 |
| 17. 実機 | BLOCKED | 3カメラ同期、開閉方向と実効FPS、再装着後の再現性、Cube Pick & Place 成功率の現場測定が残る |
| 18. 操作 | VERIFIED | [収録ガイド](lelab_human_gripper_recording.md)、 [実機の事前検証](real_robot_evaluation.md) |
| 19. 変更範囲 | VERIFIED | LeLab 収録UI・API、Telegrip のエピソード処理とCLI、テスト、ドキュメント。変更ファイルは収録統合コミットの差分を参照 |
| 20. Git | VERIFIED | 対象ブランチの収録統合コミット。作業開始時のローカル修正と既存 Dataset を維持 |

## With Camera

| モデル | SHA-256 |
| --- | --- |
| `dual_scorpion_Full_urdf/with_camera/urdf/scorpion.urdf` | `a3f50041c63d5eb95592320f9d81b8dafcee80f2e05d4bd3d99af157c38d5a82` |
| `dual_scorpion_Full_urdf/with_camera/urdf/scorpion_ros.urdf` | `1b476a5a8ef113c631eef78dd11612c70481b66336f767f5f4c37ce4cb1f4661` |
| `dual_scorpion_Full_urdf/with_camera/mujoco/scorpion.xml` | `fbca506c9be338ebd431af3a8b05a98909b47e5038a1b106f81562b02e1b8772` |
| MJCF 参照アセット447件の集約 | `55f63613225bb032712608dfa60182703eeb49084988cf6e3d542c3ca8170472` |

検証用軌道は片腕で小さく動かした合成データです。5方式でモデル接触はゼロ、最終テイクの保存 Plan の再生は7フレームで FK の再現誤差ゼロでした。独立した Cube 接触・持ち上げはシーン別ジョブです。大規模収録中のバックグラウンド変換、Mocopi 単独の既存 Dataset への追加、実際の UDP とカメラの端末間レイテンシー測定は対象の検証を完了していません。
