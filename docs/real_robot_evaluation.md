# 実機再生の事前検証と Cube Pick & Place の評価

校正済み実収録、作業台の障害物、検証済み左右関節マッピング、実機に対応する LeRobot モーター校正、実測したグリッパー対応表を準備します。事前検証は既存の実機向け関節マッピングを読み、モーター校正上の限界と設定限界、速度、補間区間の MuJoCo 接触を確認します。グリッパーは CAD 度でなく、実測した Robot の CAD 度と follower の正規化値の曲線から換算します。

```bash
source .venv/bin/activate
mocopi-dataset human-gripper-preflight \
  --plan outputs/mocopi/reports/hg-cube-01/hand-6dof.plan.json \
  --calibration outputs/mocopi/hg-calibration.json --mapping "$ARM_MAPPING" --robot-id "$ROBOT_ID" \
  --gripper-limits "$MEASURED_GRIPPER_LIMITS" --max-arm-speed-deg-s "$ARM_SPEED" \
  --max-gripper-speed-percent-s "$GRIPPER_SPEED" --output outputs/mocopi/reports/hg-cube-01-preflight.json
```

`MEASURED_GRIPPER_LIMITS` YAML には実機校正 JSON の `calibration_sha256`、`sides.left/right` の各 `measurement_basis`、`cad_deg_to_follower_percent` の実測ペア、`safe_percent` の安全な下限・上限を記録します。開閉の限界と力は現場で決めます。既存の実機再生は従来のデータ形式・実測マッピング用です。新形式の同期開閉については、ここで得る follower 指令表と計画の照合は可能で、実機送信と停止・接触時の試験が残っています。HumanGripper の Dataset の値を実機再生コマンドへ直接渡さないでください。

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
