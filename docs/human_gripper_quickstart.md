# With Camera 版 HumanGripper の片腕 Cube Quick Start

机の縁、テープ、直角が確認できる手持ちの直方体を使います。新しい治具の製作は不要です。この例は左 HumanGripper で収録し、右腕は現場で確認した姿勢に保持します。

1. **環境を起動する。** リポジトリルートで実行します。インストール後は有効化した仮想環境から各 CLI を直接実行できます。

   ```bash
   uv sync --locked --all-packages --extra dual_scorpion --extra lelab --extra cpu
   git lfs pull --include='dual_scorpion_Full_urdf/default/urdf/meshes/**'
   npm --prefix lelab/frontend ci --ignore-scripts
   npm --prefix lelab/frontend run build
   source .venv/bin/activate
   RUN=outputs/mocopi/hg-cube-table-01
   mkdir -p "$RUN"
   ```

2. **With Camera モデルを確認する。** `tracking.yaml` は `with_camera/mujoco/scorpion.xml` を参照します。下の CAD コマンドが MJCF、URDF、ROS URDF と Mesh のハッシュを出します。Mesh の一部は With Camera の URDF が指定する共通資産です。
3. **Mocopi を標準校正する。** スマホアプリの標準校正を終え、SEND 開始後に `mocopi-track mocopi-check --duration 10` で受信を確認します。
4. **HumanGripper を装着する。** `mocopi-track mount-check` の装着案内に従います。普段どおり取手を握り、手首ベルトの位置・マウント ID を記録します。Mocopi を Reset した場合は参照 ID を更新して再登録します。
5. **CAD の接触点を確認する。** `CLOSED_CAD_DEG` は Robot の現物で測った完全閉の CAD 角度です。赤い印の固定指外角と、姿勢合わせに使う2面が手元の HumanGripper にあることを確認します。

   ```bash
   mocopi-dataset human-gripper-table-cad --side left --closed-cad-deg "$CLOSED_CAD_DEG" \
     --output "$RUN/cad"
   ```

6. **机の縁で Pivot を収録する。** 直線の縁にテープ印を貼り、固定指外角を印に軽く当てます。閉じたまま本体を縁の外に出し、図の開始姿勢から左右、前後、斜めへ傾けます。それぞれ往復し、角と印がずれた場合は取り直します。20〜30秒ずつ、fit と独立検証を別々に収録します。Wizard に `--record-pivot` を付けると2本を対話中に収録できます。録画済みの場合は省略してフォルダーを指定します。

   ```bash
   mocopi-dataset human-gripper-table-wizard --side left --closed-cad-deg "$CLOSED_CAD_DEG" \
     --work-dir "$RUN/calibration" --record-pivot --duration 25
   ```

7. **姿勢 Offset を校正する。** Wizard の案内に沿って、CAD 図の面基準軸のうち机の内向き +X と上向き +Z にそろう軸を入力します。固定側の2面と机の縁・直交するテープ線、または既存の直方体の面を目印にして3姿勢以上、独立テイクで別の2姿勢以上を測ります。姿勢合わせの間、Pivot の接触点を固定する必要はありません。
8. **World を登録する。** 同じ固定指外角を机の測定済み基準点に触れさせ、Raw の時刻と Base XYZ を入力します。fit は非共線な3点以上（6〜9点を推奨）、検証は fit に含まれない2点以上を使います。Wizard には机の原点、内向き +X、縁の +Y の3点も Base XYZ で入力します。姿勢と位置合わせは fit 用と検証用で別々の `capture` に記録できます。

   ```bash
   mocopi-dataset capture --duration 45 --task table-alignment-fit \
     --reference-id "$REFERENCE_ID" --output "$RUN/alignment-fit"
   mocopi-dataset capture --duration 40 --task table-alignment-validation \
     --reference-id "$REFERENCE_ID" --output "$RUN/alignment-validation"
   ```

9. **開閉量を校正する。** `lerobot-setup-motors` と `lerobot-calibrate` の保存済み HumanGripper 校正を使います。閉・開の生カウント、物理角、同じ開口に対応する Robot CAD 角と安全な閉位置を測ります。fit とは別の2開口以上を検証に使います。
10. **Calibration JSON を生成する。** Wizard が `table-recipe.json`、合格時の `calibration.json`、PNG と Rerun SDK がある環境では `.rrd` を保存します。再計算するには `human-gripper-calibrate --recipe … --output … --report-dir …` を使います。`mocopi-dataset human-gripper-check-calibration --calibration "$CALIBRATION"` で確認します。
11. **絶対位置を独立検証する。** 装着を保った場合と握り方・手首姿勢・開閉・再装着や時間を変えた場合を、フィットに使わなかった Base 測点と姿勢で試します。`human-gripper-evaluate-rigidity` の結果を実機事前検証に渡します。[独立測定 JSON の作り方](human_gripper_calibration.md#机上方式の独立検証)
12. **Cube の操作を収録する。** `CAPTURE_SETTINGS` に左エンコーダ設定を入れます。同一収録の冒頭に同じ固定指外角で Base 座標が既知の非共線な3点以上に触れ、その後に Cube を操作します。校正と同じ参照 ID を使います。

   ```bash
   mocopi-dataset capture --duration 45 --task "Pick and place the cube" \
     --reference-id "$REFERENCE_ID" --human-gripper "$CAPTURE_SETTINGS" --output "$RUN/raw"
   mocopi-dataset human-gripper-sync-report --input "$RUN/raw" --fps 30 \
     --start-s "$TASK_START" --end-s "$TASK_END" --output "$RUN/sync.json"
   ```

13. **変換と Dataset 検証を行う。** `REFERENCE_CHECK` は Raw の SHA-256、`point_kind: contact`、各接触の Base XYZ・時刻を記録した JSON です。`PARK_DEG` は右腕の確認済み CAD 角度8個の Bash 配列です。障害物には計測した机を含め、動く Cube は後段のシーンで指定します。

   ```bash
   mocopi-dataset human-gripper-build --input "$RUN/raw" --calibration "$CALIBRATION" \
     --reference-check "$REFERENCE_CHECK" --side left --park-deg "${PARK_DEG[@]}" \
     --start-s "$TASK_START" --end-s "$TASK_END" --fps 30 --obstacles "$OBSTACLES" \
     --ik-mode collision-aware --report-dir "$RUN/plan" --output "$RUN/dataset" \
     --repo-id local/hg-cube-table-01
   PLAN="$RUN/plan/collision-aware.plan.json"
   mocopi-dataset verify --dataset "$RUN/dataset"
   ```

14. **LeLab で可視化する。** `lelab --no-open` の Dataset ビューで16系列を確認します。[ローカル Dataset の配置方法](LELAB_INTEGRATION.md)
15. **IK を比較する。** 上の変換コマンドを `human-gripper-compare-ik` に変更して、`--ik-mode`、`--output`、`--repo-id` を外し、`--report-dir "$RUN/ik-compare"` を指定します。把持前・把持・持ち上げ・配置の Raw 時刻を `--phases` で渡せます。[比較指標と区間指定](ik_comparison.md)
16. **MuJoCo で Cube を評価する。** 実測条件を反映した `CUBE_SCENE` で `mocopi-dataset human-gripper-simulate-cube --plan "$PLAN" --scene "$CUBE_SCENE" --output "$RUN/cube"` を実行します。`place_success` と物体・関節時系列を確認します。[Cube シーンのひな型](../config/mocopi/human_gripper_cube.example.yaml)
17. **実機の事前検証を行う。** 同じモデル・Dataset・校正 ID・Plan・独立検証・Cube 結果と、実測したモーター制限を `human-gripper-preflight` へ渡します。[全引数付きの事前検証](real_robot_evaluation.md#オフラインの事前検証)
18. **操作者の確認後に実機再生する。** 現場で非常停止、駐機腕、開始姿勢、物体の配置を確認し、同じレポートと `--execute` を `human-gripper-replay-real` に渡します。[全引数付きの実機コマンド](real_robot_evaluation.md#操作者が許可した実機再生)
19. **成功率を記録する。** 実機の把持・持ち上げ・配置ごとに [試行 CSV](real_robot_trials.csv) に記録します。`mocopi-dataset human-gripper-evaluate-trials --trials "$TRIALS" --output "$RUN/trials-summary.json"` で成功数と試行数を集計します。

机上方式で固定角を保てず、別テイクが合格しない場合は、この方法では校正不能または精度不足です。過去の治具レシピを使う場合は [従来の校正手順](human_gripper_calibration.md#従来の専用治具を使う任意手順) を参照してください。

## LeLab でのエピソード収録・評価

[LeLab の Mocopi / HumanGripper / MuJoCo 収録](lelab_human_gripper_recording.md) に、校正結果の選択、基準点の記録、複数エピソード収録、Resume、変換、レビュー、IK 比較と仮想 Cube 評価の操作をまとめています。
