# 実機再生の事前検証と Cube Pick & Place の評価

## オフラインの事前検証

校正済み実収録、実測した作業台、検証済み左右 Arm Mapping と LeRobot follower 校正、およびグリッパー実測設定を準備します。[片腕 Quick Start](human_gripper_quickstart.md)

[実機制限のひな型](../config/mocopi/human_gripper_live.example.yaml) に follower 校正ファイルの SHA-256 を記録します。左右の実機グリッパーで CAD 角度と正規化パーセントの対応、閉じる方向、安全な開閉端を測ります。閉じ端は破損・噛み込みを避けられる位置を力計等で測定します。生の STS トルク上限・負荷・電流値は現場で測って設定し、実測根拠と停止方法を記録します。レジスタ値は物体への力の実測値と別に扱います。

```bash
mocopi-dataset human-gripper-preflight \
  --dataset "$RUN/dataset" --plan "$PLAN" --calibration "$CALIBRATION" \
  --mapping "$ARM_MAPPING" --robot-id "$ROBOT_ID" --gripper-limits "$MEASURED_GRIPPER_LIMITS" \
  --max-arm-speed-deg-s "$ARM_SPEED" --max-gripper-speed-percent-s "$GRIPPER_SPEED" \
  --speed-factor "$PLAYBACK_FACTOR" --cube-report "$RUN/cube/summary.json" \
  --rigidity-report "$RUN/rigidity.json" --output "$RUN/preflight.json"
```

LeLab の複数エピソード Dataset では、レビューで選んだテイクの Plan を `--plan` に指定します。Plan のハッシュが一致する1エピソードを選び、その範囲の Action・State・時刻を照合します。

校正が既定の場所にない場合は、両コマンドに同じ `--calibration-dir` を追加します。事前検証はシリアルポートを開かず、Dataset の全16値と plan の照合、実測限界、再生速度での上限、0.5°以下で補間したモデル接触を確認します。Cube 試行で `place_success` が失敗した場合は事前検証も失敗になります。片腕の実機送信には同じ plan の合格した Cube 試行が必要です。

机上方式の With Camera 校正では `--rigidity-report` が必須です。同じ Calibration ID の実測レポートで、動作腕にそれぞれ2条件、各条件に独立した Base 接触点3点以上が必要です。`max_arm_acceleration_deg_s2` に現場で測った上限を入れます。事前検証は始終点の静止を含む指令加速度も評価します。`--speed-factor` を下げると速度はその倍率、加速度はその二乗になります。操作をゆっくり実行する場合も学習用 Dataset の画像・開閉・Pose の時刻は保持されます。従来の校正 JSON ではこの新規レポートを省略できます。

## 操作者が許可した実機再生

LeLab では収録済み HumanGripper のテイクにある **実機再生** から、同じオフライン検証と同期再生を実行できます。[LeLab の操作手順](lelab_human_gripper_recording.md#lelab-から実機再生する)

ロボットと作業台の配置、校正、有線の非常停止、負荷を支えられる始点を現場で確認します。操作者が実機を実測済みの開始姿勢の近くまで準備し、モーターが位置モードでその姿勢を保持していると確認してから実行します。片腕では駐機腕も実測済みの姿勢を保持している必要があります。開始前に両バスとモーター校正を読み、許容内の実測姿勢から短い補間を検証します。Cube を載せる前はシミュレーションと現場の確認を行い、落下やグリッパーが開いたときに周囲と接触しないように配置します。

```bash
mocopi-dataset human-gripper-replay-real \
  --dataset "$RUN/dataset" --plan "$PLAN" --calibration "$CALIBRATION" \
  --mapping "$ARM_MAPPING" --robot-id "$ROBOT_ID" --gripper-limits "$MEASURED_GRIPPER_LIMITS" \
  --max-arm-speed-deg-s "$ARM_SPEED" --max-gripper-speed-percent-s "$GRIPPER_SPEED" \
  --cube-report "$RUN/cube/summary.json" --reviewed-preflight "$RUN/preflight.json" \
  --rigidity-report "$RUN/rigidity.json" \
  --left-port "$LEFT_PORT" --right-port "$RIGHT_PORT" --control-hz "$CONTROL_HZ" \
  --speed-factor "$PLAYBACK_FACTOR" --execute --confirm-robot "$ROBOT_ID" --output "$RUN/live.json"
```

`CONTROL_HZ` は両バスの応答に合わせて10〜60から選びます。`PLAYBACK_FACTOR` は0.1〜1で、事前検証と実機コマンドで同じ値にします。plan の0時点を始点とし、Dataset の行0の Action は1/fps時点に配置します。再生中は各バスで腕7関節とグリッパーをまとめて送信し、共通時刻、送信差、レジスタの読戻し、負荷・電流・追従、指令間の速度を監視します。異常時は後続フレームを中止し、通信できる動作腕で近傍の位置保持とグリッパートルク停止を試みます。通信を失ったモーターにはソフトウェアから停止が届かないため、現場の非常停止を使用してください。完走時は最終目標とトルク制限を保持し、物体の成否は操作者が測定します。

Cube の MuJoCo 検証では力学的に自由な剛体、机、固定・可動 TPU パッドを使用し、0.1秒の対向接触と持ち上げ高さ、離して安定した最終位置を確認します。既定のシミュレーションでは CAD のロボット質量を重力補償します。実機のモーター応答、把持力、摩擦は現場の実測として別に記録します。

## 比較の手順

- Pivot は同じ独立テイクに対して補正なし、計測 CAD、Pivot を比較します。固定点での RMSE、P95、最大、独立 fit 間の offset 差を記録します。
- 絶対位置は登録に使わなかった基準点を異なる姿勢・高さ・時間と再取り付け後で測ります。外部測定がない条件は絶対位置誤差の集計から除きます。
- Cube は初期位置、寸法、机、パッド、グリッパー制限、開始姿勢を固定して比較します。現場の操作者による動作許可と停止手段を確認し、最初に空経路を確認します。その後は同じ Cube を置き直し、把持、持ち上げ、配置を個別に記録します。実機での力・衝突・閉じ込みは kinematic preview では確認できません。
- 条件は offset だけ変える比較、IK だけ変える比較、Leader の直接収録を別群として記録します。グリッパーの開閉と姿勢が一致した場合も、パッド・物体・接触の差は測ります。

試行は [CSV ひな型](real_robot_trials.csv) に追記します。`placement_error_m` と `tcp_trajectory_rmse_m` は外部測定値がある試行だけ記入します。失敗理由は自由記述とし、毎回の失敗区間をログと照合します。

```bash
mocopi-dataset human-gripper-evaluate-trials \
  --trials docs/real_robot_trials.csv --output outputs/mocopi/reports/hg-trials-summary.json
```

空のひな型は `unmeasured` を返します。率には試行数と成功数を併記します。

## LeLab でのエピソード収録・評価

[LeLab の Mocopi / HumanGripper / MuJoCo 収録](lelab_human_gripper_recording.md) に、校正結果の選択、基準点の記録、複数エピソード収録、Resume、変換、レビュー、IK 比較と仮想 Cube 評価の操作をまとめています。
