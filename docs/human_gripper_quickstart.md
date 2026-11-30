# HumanGripper 片腕 Cube Quick Start

この例は左 HumanGripper で収録します。右腕は接続済みの follower に残し、実機から確認した CAD 角度8個の駐機姿勢に保持します。右の HumanGripper は省略できます。実機送信時は、駐機腕も含めて両方の follower バスを確認します。

1. **環境を起動する。** 初回はリポジトリルートで依存関係とモデルを導入します。その後は仮想環境を有効にすれば各 CLI を直接実行できます。

   ```bash
   uv sync --locked --all-packages --extra dual_scorpion --extra lelab --extra cpu
   git lfs pull --include='dual_scorpion_Full_urdf/default/urdf/meshes/**'
   npm --prefix lelab/frontend ci --ignore-scripts
   npm --prefix lelab/frontend run build
   source .venv/bin/activate
   RUN=outputs/mocopi/hg-cube-left-01
   mkdir -p "$RUN"
   mocopi-dataset --help
   ```

2. **HumanGripper を校正する。** スマホで Mocopi 標準校正を完了し、`mocopi-track mount-check`、SEND 開始後に `mocopi-track mocopi-check --duration 10` で確認します。左の Pivot、姿勢、World、物理角と開閉範囲を測り、[校正手順](human_gripper_calibration.md) の `human-gripper-calibrate` で校正 JSON を作ります。レシピから右の `sides.right` を外せます。
3. **校正精度を検証する。** `human-gripper-check-calibration --calibration` でモデルと校正 ID を確認し、`human-gripper-evaluate-rigidity --calibration … --measurements … --output …` を未使用の測定で実行します。姿勢、握り、再装着ごとの差と、Base 座標の実測点での絶対誤差を確認します。
4. **収録する。** [収録設定](../config/mocopi/human_gripper_capture.example.yaml) をコピーして `grippers.left` の実機情報を指定し、右を外します。収録の冒頭に同じ左グリッパーで、登録に使わなかった既知の非共線な3点以上に触れます。タスクはその後に開始します。

   ```bash
   mocopi-dataset capture --duration 45 --task "Pick and place the cube" \
     --reference-id "$REFERENCE_ID" --human-gripper "$CAPTURE_SETTINGS" --output "$RUN/raw"
   mocopi-dataset human-gripper-sync-report --input "$RUN/raw" --fps 30 \
     --start-s "$TASK_START" --end-s "$TASK_END" --output "$RUN/sync.json"
   ```

   `TASK_START` と `TASK_END` は JPEG または動画の開始時刻からの相対値ではなく、raw JSONL の `timestamp_s` に合わせます。次の `REFERENCE_CHECK` にこの収録の SHA-256 と基準点を記録します。[参照チェックの書式](mocopi_pipeline.md)

5. **Dataset に変換する。** `PARK_DEG` は現場で検証した右腕の CAD 角度8個（腕7、グリッパー1）を順に格納した Bash 配列です。`CALIBRATION`、`REFERENCE_CHECK`、`OBSTACLES` はそれぞれ校正 JSON、収録の基準点 JSON、測定した机などの障害物 YAML です。Cube は障害物に入れず、後段の動的オブジェクトにします。

   ```bash
   mocopi-dataset human-gripper-build --input "$RUN/raw" --calibration "$CALIBRATION" \
     --reference-check "$REFERENCE_CHECK" --side left --park-deg "${PARK_DEG[@]}" \
     --start-s "$TASK_START" --end-s "$TASK_END" --fps 30 --obstacles "$OBSTACLES" \
     --ik-mode collision-aware --report-dir "$RUN/plan" --output "$RUN/dataset" --repo-id local/hg-cube-left-01
   PLAN="$RUN/plan/collision-aware.plan.json"
   ```

6. **Dataset を再読込する。** `mocopi-dataset verify --dataset "$RUN/dataset"` で16チャンネル、Action の対応、動画のデコードを確認します。
7. **LeLab を起動する。** `lelab --no-open` を起動し、[ローカル Dataset の配置方法](LELAB_INTEGRATION.md) に従い `local/hg-cube-left-01` を開きます。
8. **IK を比較する。** 上の変換コマンドを `human-gripper-compare-ik` に変更し、`--ik-mode`、`--output`、`--repo-id` を外して、未使用の `--report-dir "$RUN/ik-compare"` を指定します。TCP 位置・姿勢、上腕方向、接触、補間区間の衝突を比較します。
9. **MuJoCo で物体操作を検証する。** [Cube 設定](../config/mocopi/human_gripper_cube.example.yaml) をコピーし、机名と Cube の質量・寸法、開始と目標、評価閾値を設定します。`mocopi-dataset human-gripper-simulate-cube --plan "$PLAN" --scene "$CUBE_SCENE" --output "$RUN/cube"` を実行します。JSON の `place_success` と時系列の指角・接触力・物体姿勢を確認します。
10. **実機再生を事前検証する。** 校正済み実収録と実測の Arm Mapping・グリッパー制限、手順9の合格結果を使います。[事前検証コマンド](real_robot_evaluation.md#オフラインの事前検証)
11. **実機で再生する。** E-stop が届く位置で操作者が確認後、事前検証と同じファイルを指定して `human-gripper-replay-real` を実行します。[開始条件と実機コマンド](real_robot_evaluation.md#操作者が許可した実機再生)
12. **試行を記録する。** [試行 CSV](real_robot_trials.csv) を別名でコピーし、実機で測った把持・持ち上げ・配置・失敗理由を記録します。`mocopi-dataset human-gripper-evaluate-trials --trials "$TRIALS" --output "$RUN/trials-summary.json"` で成功数と試行数を集計します。
