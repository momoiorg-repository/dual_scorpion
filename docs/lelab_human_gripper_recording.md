# LeLab で Mocopi と HumanGripper を連続収録する

固定カメラと AprilTag で HumanGripper を追跡する場合は、[光学校正と収録の手順](human_gripper_optical_tracking.md) を使用します。このページでは従来の mocopi 経路の連続収録と管理を説明します。

> 垂直 Pivot（mocopi 補正）とニュートラル姿勢の校正から両腕収録までは、[Dual Scorpion + Mocopi + HumanGripper 操作手順書](human_gripper_manual.md) を参照してください。

リポジトリのルートから `lelab` を起動します。開発環境では `uv run --no-sync lelab` でも起動できます。ローカルのフロントエンドをビルドする場合は、先に `npm --prefix lelab/frontend run build` を実行します。トップページの **Recording** にある **Mocopi, HumanGripper or MuJoCo recording** を開きます。

| モード | 収録データ |
| --- | --- |
| Leader / Follower | 従来の Recording ダイアログで選んだロボット、リーダー、カメラ |
| Mocopi | Mocopi 骨格推定と実カメラから従来の Human Pose Dataset を生成 |
| Mocopi + HumanGripper | Mocopi、HumanGripper の読み取り専用エンコーダ、実カメラ。絶対 TCP を With Camera の IK に渡す |
| MuJoCo Simulation | スライダーで指令した仮想関節と MuJoCo の実際の関節状態。映像は仮想オーバービューと左右の仮想手首カメラ |

GUI は新しい Dataset を `HF_LEROBOT_HOME/<repo-id>` に保存します。Raw テイクと永続マニフェストは `HF_LEROBOT_HOME/mocopi-recordings/<session-id>/` にあります。物理収録画面から Dual Scorpion へ動作指令は送信されません。

## 準備と校正

モーターの設定では、トップページの **Human Gripper Motor Setup** で左右を選び、**Find port** を押します。案内が出てから選んだ側のUSBケーブルだけを抜き、**Reconnect** が表示されたら挿し直します。戻ってきたシリアルポートが設定欄に入ります。

**閉じ角が分からない場合**は `Closed CAD angle (optional)` を空欄にします。LeLab は With Camera と一致する既存の表示用グリッパー設定と、左右のモーター校正JSONを使います。右モーター校正が保存済みなら、`Enter table measurements` のモーター校正パスも空欄にできます。開閉角はモデルに基づく換算値として記録します。実機再生時は、既存の実測済み安全プロファイルの閉じ角と照合します。

1. Mocopi アプリで標準校正を済ませます。UDP 宛先を LeLab が動いている PC に設定します。
2. [机上校正](human_gripper_calibration.md)に従い、固定指外角、基準線、ロボット Base 座標の基準点を確認します。
3. **Recording → 机上校正ガイド** を開きます。右または左を選び、**CADの赤い角を表示** を押します。固定指の赤い角を、机の上面が終わるところのテープ印に当てます。グリッパー本体は机の外の空間に出します。CAD図は傾けた姿勢の例です。同じ角が触れ続けるなら、垂直に近い姿勢から始められます。
4. 同じ角を印に保ち、画面の順に持ち手を左右・前後・斜めへゆっくり往復させます。推定用25秒と検証用25秒を撮り、**2本を比較して判定** を押します。画面が2つの Raw フォルダーを引き継ぎます。ここでは校正用の Mocopi と有効なカメラの Raw を保存します。LeRobot のタスクエピソードは通常の収録画面から作成します。
5. Pivot の合格後は **次へ · 机の位置と向きを合わせる** で残りの計測へ進みます。[机上校正手順](human_gripper_quickstart.md)に沿って現物を測定し、**Enter table measurements** から登録します。既存レシピと `human-gripper-table-wizard` も使えます。この画面から生成する校正は片腕単位です。双腕の場合は既存の双腕レシピを指定します。**Independent rigidity validation** に未使用の計測 JSON を指定できます。
6. **Calibration JSON** に検証済みの JSON を選び、**Inspect calibration** を開いて、モデル、Calibration ID、接触点、オフセット、位置と角度の検証結果を確認します。Mocopi の Reset やセンサー再装着後は、World と現物の整合を再検証します。

収録中は **2方向目の回転の広がり** と **支点の一致率** に破線の目安が出ます。青線が **4°** に届かない場合は、同じ角を印に保ったまま前後など別の方向を足します。支点の **5 mm** 以内に入る割合が **70%** に届かない場合は、角の滑りや握り方を先に確認します。グラフはそのテイクの暫定値を約0.3～0.5秒ごとに集計し、最後に **2本を比較して判定** が独立したテイクの精度を評価します。

## 物理カメラの設定と同時テスト

1. **Physical cameras → 映像でカメラを選ぶ** を開きます。接続中の各カメラから現在の画像を1枚ずつ取得します。画像を見て、そのカードの **Head**、**Left Wrist** または **Right Wrist** を押すと割り当てが保存されます。見分けづらければ確認したいカメラに目印を映し、**プレビューを更新** を押します。
2. 役割ごとの欄でもカメラを選べます。使わない役割は **使用しない** を選びます。割り当ては同じUSBポートで使えるパスを優先して保存するため、左右が同じ型番・シリアルでも区別できます。**カメラの詳細設定 → Use tracking defaults** は `tracking.yaml` の値を取り込み、候補が1台に絞れるときに C270 を Head に選びます。通常の Mocopi と HumanGripper のどちらでも腕の選択と独立にカメラを選べます。Head をオフにした場合は、有効な手首カメラの取得時刻を Dataset の基準にします。
3. 初期モードは各640×480、30 FPS、MJPGです。**Supported capture modes** の候補は V4L2 から取得します。候補の取得には `v4l2-ctl`（v4l-utils）が必要です。同じ物理カメラの別名や映像を返さないノードは拒否されます。保存済みのデバイスと同じポートでも、製品IDやシリアルが変わった場合はカメラを選び直します。同じ型番とシリアルを返す機器は、`by-path` とプレビューで左右を確かめてください。
4. 各カメラの **撮影設定** で、回転を時計回りの0°・90°・180°・270°から選びます。90°・270°では640×480の入力を幅480×高さ640で保存し、Dataset の形状は `(3, 640, 480)` になります。回転は取得時に1回だけ適用します。既存の Head 内部パラメータは校正と同じ解像度・向きの場合のみ保存します。SLAM ブリッジは校正済みの0°設定を使用します。
5. **Test enabled cameras together** を5〜30秒実行します。個別に確認する場合は各カメラの **撮影設定 → Test** を使います。全台の映像が届いてから同じ時間窓で測定します。要求 FPS と実効 FPS、ネイティブと保存解像度、実 FOURCC、最大間隔、共通グリッドでの同期 P95・最大誤差・再利用率、カメラ読み取り遅延を確認できます。テストはカメラだけを開き、終了時にすべて解放します。ポートやモードを変更した後は再テストしてください。
6. 3台を開いたときだけ FPS が下がる場合は、個別結果と比較して USB 帯域や給電を確認します。取得スレッドから保存側へJPEG処理を移し、各カメラのキューを8フレーム・64 MiBで制限しています。キュー飽和や切断は失敗として記録します。収録後の **Episode review** では各カメラの同期・JPEGエンコード・保存キューのピークを確認できます。

物理カメラは `observation.images.head`、`observation.images.wrist_left`、`observation.images.wrist_right` のうち有効なものだけを出力します。MuJoCo の仮想カメラは `sim_*` のキーを使います。画像番号の飛びは OpenCV 取得から保存側への取りこぼし、間隔からの欠落数は推定、同一内容の繰り返しはピクセルのサンプルによる指標です。PC時刻から物理露光時刻やカメラ内部の伝送遅延は求めていません。収録グリッドはタスク開始以降の主カメラの最初のフレームを起点にし、要求・Dataset FPS と各行の同期しきい値を検証します。補助カメラでは開始時刻の対応付けに使えるよう、直前の約1フレーム分も Raw に残します。全カメラの取得は JPEG の保存完了を待つ前に止めます。30 FPS設定で15 FPSしか得られないエピソードは棄却します。

Managed Dataset の Resume と LeRobot の結合ではカメラの役割・出力サイズ・回転・要求 FPS・FOURCC・物理識別子を照合します。撮影条件を確認できない旧 Managed Dataset は読み出せます。追加収録・結合には条件が一致するデータを使用します。通常の Mocopi から関節Datasetを作成するときも各カメラのキーと回転後の解像度を引き継ぎます。LeLab の Mocopi 変換は Raw を1テイクずつ読み、別ディレクトリで検証を通過してから最終出力へ移します。

Leader/Follower の画像キーはユーザーが指定した名前で決まります。実機推論では **Inference → Camera bindings** で学習時の各画像キーに物理カメラを割り当て、同じ向きと構図に合わせてください。ACT・PI0.5 の設定で画像の3キーと回転後の形状を読めることを確認しています。Human Pose Dataset の Action は人の手首 Pose です。実機学習や推論には、Action・State の意味、関節順序、単位、正規化も照合してください。

## 収録

1. **Mocopi + HumanGripper** を選びます。Repo ID、Task、エピソード数（例 100）、エピソード時間（例 30 秒）、Reset 時間（例 10 秒）、FPS（例 30）を設定します。片腕収録は駐機腕 8 関節を CAD 度で入力します。
2. **Devices and tracking** に IP、UDP ポート、Tracking Mode、エンコーダポート・校正ファイル・Sensor ID・Mount ID を入力します。利用できる場合は `/dev/serial/by-id/` のパスを使います。**開閉方向 (Gripper direction)** の既定は **Automatic** です。With Camera の公称角度で開閉が逆転している場合は自動で補正します。左右それぞれの設定をプレビューと変換に使います。
   - **閉じ位置補正を適用** と表示される設定では、手首カメラで確認した閉じ位置と保存済みモーター校正の開き位置を新規収録・再変換で使います。**再生の校正 → 閉じ位置補正** で同じテイクの補正結果を確認できます。
3. 片腕のCube実験では **Static workcell YAML** と **Cube scene YAML** を入力し、**Check Cube setup** を押します。机の名前と天板の高さ、Cubeの開始と配置先が天板内に収まるかを確認できます。開始・配置のXYと初期Yawは現場で使う印と向きに合わせます。セッション開始時に読み込んだ設定を、プレビューの衝突判定、最終IK、**Evaluate Cube** で使います。[机のひな型](../config/mocopi/obstacles.example.yaml) · [Cubeのひな型](../config/mocopi/human_gripper_cube.example.yaml)
4. **Base reference marks** に `left X Y Z` または `right X Y Z` の行をメートル単位で3点以上入力します。通過済みの校正と同じ World Reference ID を使います。**Start Recording** の後、指定された基準点へ固定指外角で触れたまま **Mark contact** を押します。校正の許容値を超えたら、表示されたずれを見て同じ点を確認し直します。全点を通過するとタスクのタイマーが始まります。制限時間までに通らなかったテイクは、Rawを残して棄却されます。
5. 作業が終わったら **Next Episode**（→）を押します。例えば Episode time が30秒でも、20秒で押した場合はその時点までの同期済みフレームが変換対象になり、リセット待ちへ進みます。**Exclude last seconds on timeout (s)** は時間切れのときだけ指定した秒数を変換対象から外します。既定は0秒です。Raw の映像・Pose・エンコーダは残ります。変換に必要なフレーム数に満たないテイクは棄却します。単発 CLI の `capture --trim-end` では、途中で `q` を押すと指定秒数のバッファを追加収録します。
6. ライブ表示は既存の With Camera MJCF の hand-6dof IK を使い、最終変換は設定した IK を実行します。プレビューと Raw の書き込みは別に働きます。物理プレビューの映像は実カメラです。MuJoCo Simulation のみ仮想カメラを Dataset に保存します。
7. → は **Next Episode / Skip Reset**、← は **Re-record Episode**、Esc は **Stop Recording**、Space は **Pause / Resume** です。収録中の一時停止はそのテイクを保留資料として残し、再開すると連続した新しいテイクが始まります。同期不合格や最終IK不合格のテイクは採用数から除きます。基準点とResetの区間は学習用の映像から除きます。
8. ブラウザを閉じてもサーバーで収録を継続します。終了・中断後は **Open a saved session → Resume Session** を使います。途中までを先に使う場合は **Convert Saved Episodes** を選びます。

## 変換とレビュー

- **Batch after recording** は目標数に達してからまとめて IK を実行します。IK で落ちたテイクは保存済み Raw と診断を保ったまま撮り足します。**After each episode** は HumanGripper の各テイクを先に検証・変換します。収録と並行して行うバックグラウンド変換は現在未提供です。
- **Resume Dataset** は、互換性がある HumanGripper または MuJoCo Dataset に新しいセッションを追加します。FPS、カメラキーとサイズ、チャンネル名・順序、出所と状態の意味、With Camera モデルを確認します。HumanGripper ではテイクごとに校正と World の検証結果を保存するので、適格な再校正後に追加できます。
- Dataset 追加は別ディレクトリにコピーし、検証後に公開先へ切り替えます。空き容量には Dataset のコピーと新しい動画が入る余裕を確保します。異常終了後は同じセッションの Resume または Convert で再試行できます。最後に公開済みの Dataset と Raw は維持します。未完了のテイクは失敗として一覧に残ります。
- 変換前は **Exclude from conversion** を使えます。変換済みの場合は採用したいテイクのチェックを残し、新しい Repo ID を入力して **Rebuild selected takes** を実行します。Raw と元の Dataset は保持します。
- **Episode review** で採用・棄却理由、同期情報、IK 数値を確認します。**View video and channels** で既存の動画・状態・Action グラフを開けます。**IK 比較** は HumanGripper では同期済み Raw に絶対TCPの5方式、Mocopi 単独では変換済み Human Pose に従来の4方式を適用します。結果表と CSV・JSON・グラフを開けます。**MuJoCo Replay** はそのテイクの Plan を運動学的に照合します。**Evaluate Cube** は把持・持ち上げ・配置を個別に評価します。収録時のCube設定がないセッションはレビュー欄から [Cube シーン YAML](real_robot_evaluation.md) を指定できます。
- **テイクを再生** では、カメラ映像を保存済みの 3D 軌道と同期して見られます。棄却テイクにも使えます。同期済みテイクで同じ World の別校正を選ぶと、その校正で軌道を計算して比較できます。
- HumanGripper の既定の変換は手先の位置と向きを追う **hand-6dof** です。同期に合格した IK 不合格テイクは **IK 不合格テイクを再変換** から保存済みの Raw でやり直せます。
- **Review / Upload Dataset** から既存のアップロード画面へ進みます。必要に応じて **Private** を選び、送信先を確認してアップロードを明示的に実行します。収録と変換だけではアップロードしません。

HumanGripper の `action` は次フレームの CAD 角、`observation.state` は現在フレームの合成 CAD 角です。順序は右7軸＋グリッパー、左7軸＋グリッパーの16チャンネルです。各エピソードの最初に時刻をリセットします。実測 Robot State として学習に混在させず、実機入力の単位・正規化・並びは利用するポリシーで確認してください。MuJoCo Simulation の Action は同フレームの仮想位置指令、State は動力学で得た仮想関節位置です。

## LeLab から実機再生する

1. 実収録から変換した HumanGripper のテイクを開き、**実機再生** を選びます。
2. Robot ID、実測済みの Arm Mapping YAML と Gripper Limits YAML を指定します。机上校正では独立剛体検証の報告、片腕ではその Plan の合格済み Cube 報告も指定します。必要に応じて Follower 校正フォルダを指定し、測定した速度上限と再生倍率を入力します。
3. **オフライン事前検証** を実行し、結果と `preflight.json` を確認します。シリアル接続は発生しません。
4. 左右の Follower ポートを選び、操作者が現場で非常停止と開始姿勢を確認し、Robot ID を再入力して **実機再生を開始** を押します。開始時に同じファイルで事前検証を再実行します。
5. 中断時には **実機再生を停止** を押します。通信が遮断された場合や緊急時は現場の非常停止を使用します。取得した `hardware-replay.json` は指令とフィードバックの記録です。物体操作の成功は現場で記録します。

## 同じエンジンを CLI から使う

カメラと UDP の設定は既存の tracking YAML、グリッパーと手首カメラの設定は既存の Capture YAML を使います。例では測定値は省略しています。HumanGripper の `reference_points` に実測した非共線の XYZ をセットしてください。

```bash
mocopi-dataset record --help
mocopi-dataset --config config/mocopi/tracking.yaml record \
  --settings outputs/mocopi/recording-settings.json \
  --session outputs/mocopi/recording-session \
  --output outputs/mocopi/recording-dataset
mocopi-dataset verify --help
```

設定 JSON の項目は `mode`（`mocopi`、`human-gripper`、`mujoco`）、`repo_id`、`task`、`reference_id`、`num_episodes`、`episode_time_s`、`trim_end_s`、`reset_time_s`、`countdown_s`、`fps`、`calibration`、`accessories`、`side`、`park`、`obstacles`、`cube_scene`、`ik_mode`、`conversion`、`reference_points`、`resume_dataset` などです。基準点の形式は `{"side":"left","robot_point_m":[x,y,z]}` です。片腕で `cube_scene` のパスを指定した場合は `obstacles` にも対応するYAMLのパスを指定します。同じ設定・フォルダで再開し、収録せず保存済みテイクを変換する場合は `--export-only` を付けます。端末操作は画面に表示されるキーを入力して Enter を押します。

## トラブルシューティング

- 30 FPS 変換は既存の時刻品質基準を適用します。15 Hz のカメラを補間で30 FPSに見せると重複率や間隔の検証で棄却されます。カメラの設定・USB 帯域・実効 FPS を確認してください。
- Preview が遅延しても、Raw の品質判定は別経路です。**Device Status** とテイクの同期レポートを確認します。露光とデバイス内部の伝送遅延は PC の受信時刻からは測定できません。
- Mocopi は送信中に同じ骨格定義を再送します。定義が同じでフレーム番号が進んでいれば、同じ World Reference ID で収録を続けます。番号の巻き戻り、骨格定義の変更、校正テイク中の急な Pose のずれを検出した場合はセッションが止まります。Mocopi の Reset、通信断、再装着があった場合は、校正と基準点を確認してから新しいテイクを始めます。
- 仮想カメラをヘッドレス Linux で使う場合は `MUJOCO_GL=egl lelab` を使用できます。オフスクリーン出力が対応する解像度から始めます。
- 物理タスクの成否と実機再生は [実機評価](real_robot_evaluation.md) の事前検証・操作者確認の手順を使います。
