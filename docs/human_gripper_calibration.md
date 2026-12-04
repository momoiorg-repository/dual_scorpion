# HumanGripper の固定 TCP を校正する

## 机とテープで行う With Camera 校正

机の直線の縁とテープを使います。専用治具の設計・製造は不要です。まず完成した HumanGripper の固定指に、With Camera CAD 図の赤い外角があることを確認します。取手、パッド、印刷Rや組み付け公差で同じ角を特定できない場合は、この方式の校正不能と判断します。

```bash
mocopi-dataset human-gripper-table-cad --side left --output "$RUN/cad"
mocopi-dataset human-gripper-table-wizard --side left \
  --work-dir "$RUN/calibration" --record-pivot --duration 25
```

全閉角を省略すると、With Camera のモデルと一致する `config/mocopi/hardware/` の表示用設定から閉・開角を取り込みます。複数の設定に異なる値がある場合は `--view-mapping` で YAML を選びます。Wizard はその両端に保存済みモーター校正のエンコーダ範囲を対応付け、モデルに基づく換算値として保存します。実測の開閉量で校正する場合は `--closed-cad-deg` を指定します。図のコマンドは `<side>-contact.png`、`<side>-alignment.png`、JSON を保存します。

1. **接触 Pivot**。図の赤い固定指外角を閉状態で目印に軽く当て、指の付け根と取手を縁の外に出します。角を滑らせず、持ち手を左右、前後、斜めに順番に傾け、そのつど中央に戻します。図の開始姿勢から片側10〜12°を目安にします。握り方を変えずに、頭と胴体の位置を保ちます。同じ角と印で別の20〜30秒を検証用に収録します。平面上だけで第二軸が不足する場合は縁に移動します。縁の丸みやテープ厚で角が転がる場合は別の直線の縁で確認し、再現できなければ止めます。
2. **姿勢合わせ**。`*-alignment.png` の紫矢印は固定指のパッド隣の剛体平面、青矢印は先端寄りの横段の面を示します。左の紫の外向きは `-x`、右は `+x`、青の外向きは両側 `-y` です。机と直交テープ線、または直角な手持ちの直方体に合わせます。たとえば左で面基準 `+y` を机内向きに、紫の外向き `-x` を上にそろえたら `+y -x` と記入します。別の姿勢は、縁や直方体の垂直面も使い、上向きの軸と机内向きの軸を入れ替えます。静止した時刻を、方向が異なる fit 3姿勢以上と独立テイク2姿勢以上で記録します。上下の指定だけではヨーが定まらないため拒否します。面の法線は CAD から読み、手元の面が一致するかと方向合わせの精度は現物で確認します。
3. **World 登録**。机上に原点、内向き +X、+Z が上になる +Y をテープで示し、Robot Base で三点の XYZ を測ります。固定指外角で6〜9個を目安に接触し、接触の Raw 時刻と Base XYZ を入力します。fit は3点以上で非共線、独立検証は未使用の2点以上です。Wizard の XYZ 入力単位は mm、生成されたレシピと JSON の座標は m です。
4. **開閉角**。閉の生カウントと、開閉範囲における生カウント・物理角・Robot CAD 角を入力します。角度の対応表は左右独立で、閉のカウントは端点にします。別の2開口で誤差を検証します。握り替えや開閉で固定指位置が変化する場合は独立検証に反映します。
5. **結果を確認**。Wizard は接触点 XYZ、RMSE、独立 P95・最大、再現性、Rank、回転軸の広がりを表示します。`diagnostics/*-pivot.png` と Rerun 対応環境の `*.rrd` に Raw Wrist、補正後接触点と固定 TCP、XYZ 誤差、姿勢を保存します。Pivot で固定するのは赤い接触点です。TCP は回転に伴って移動します。粗い擦れや姿勢ごとの接触ズレを残差から疑えますが、低残差だけでは滑りがないことを証明できません。

数式では `d_contact` を既存 Pivot で求め、`p_world_contact = p_world_wrist + R_world_wrist @ d_contact` を測定点と Kabsch で登録します。登録した Base と実測した机軸から独立に姿勢を合わせ、`d_tcp = d_contact - R_wrist_tcp @ p_tcp_contact` とします。接触点は TCP と同じ座標に登録しません。フレーム順に一度だけ Wrist-to-TCP を適用します。

机上方式の初期閾値は接触と登録が5 mm、独立姿勢が3°です。従来の15 mmは小さい Cube で許容できるか開口とパッド寸法から事前に判断してください。約88 mmの接触レバーに3°の姿勢差があると位置に約4.6 mm影響します。必要なら収録前に全体の精度予算を厳しく設定します。上限を後から緩めて同じ試行を合格させないでください。

LeLab の Pivot 判定で支点に合うフレームが不足した場合は、1本目の一致率と両テイクの2方向目の広がりを表示します。一致率が低いときは、固定指の角が滑ったり別の面に乗り換えたりしていないか、握り方や装着位置が変わっていないかを確認します。2方向目が小さいときは、左右に加えて机の縁と直角の方向にも傾けます。

### 机上方式の独立検証

一方の腕につき最低2つの新規 Raw セッションを用意します。保持した握りを一条件にし、握り替え、手首屈伸、開閉、再装着、時間経過を比較条件として分けます。各条件で未使用の Base 接触点3点以上と独立した方向合わせを記録します。検証 JSON の各 `conditions[].poses[]` は `timestamp_s`、`robot_point_m`、`alignment_axes_along_table_xz` を持ちます。外部計測の `world_tcp_pose` を使用することもできます。条件自体のフィールドと計測根拠の書式は後段の「推定手首と固定 TCP が剛体として扱えるかを確認する」を参照してください。

```bash
mocopi-dataset human-gripper-evaluate-rigidity --calibration "$CALIBRATION" \
  --measurements "$RIGIDITY_MEASUREMENTS" --output "$RUN/rigidity.json"
```

遮蔽、持ち替えや手首姿勢で誤差が増えれば校正の適用範囲を限定します。物理センサーをグリッパーに移動した場合も Skeleton の推定の変化を独立に検証してください。新しい Calibration JSON を生成するのは合格時だけです。実機事前検証では独立測定の合格レポートが必要です。

## 従来の専用治具を使う任意手順

## フレームと治具

Sony の SDK が公開するこの経路のフレームはボーン階層を含む SkeletonData です。受信器は UDP のボーンローカル変換を親から積み上げ、座標を右手系の前方 X・左方 Y・上方 Z に変換します。使用する手のボーンは左14、右18です。手首に付けたセンサーの物理的な6DoFや加速度の生値は、この経路の出力に含まれていません。[Sony SkeletonData](https://xyn.sony.net/hubfs/developer/mocopi/technical/doxgen/English/struct_mocopi_1_1_mobile_1_1_sdk_1_1_skeleton_data.html)

```mermaid
flowchart LR
    A[物理 Mocopi センサー] --> B[人体推定 左14・右18]
    B --> C[推定 Wrist Frame]
    C -->|左右独立の剛体変換| D[HumanGripper 固定 TCP]
    H[HumanGripper 固定側本体] --- D
    E[Robot 固定側 link_7] --> F[Robot 固定 TCP]
    F --- D
    H --> I[把持角と接触位置]
    E --> J[可動指 link_8]
    J --> I
```

ロボット側の固定 TCP は **link_7 上の、CAD ゼロ角における link_8 の原点と軸**です。原点は可動指のヒンジ軸上にあり、軸は link_7 に固定します。手先の位置は CAD の左が `[-0.0200041, 0.0246921, 0.0177559]` m、右が `[0.0200041, 0.0246921, 0.0177559]` m です。ゼロ角ではこの軸は link_7 の軸と一致します。URDF と MJCF の `joint7` の原点と軸を参照します。左と右で軸の Z 成分の符号が異なります。URDF の `continuous` は物理可動域の指定を提供しません。

SO-101 の公式 follower も `gripper_frame_link` を固定側に設けています。そこから座標の定義方法を借り、数値は Dual Scorpion の取り付けモデルから取得しました。ローカル CAD の左可動指の軸方向バウンディングボックスは 22.551 × 91.999 × 48.164 mm、同梱 SO-101 メッシュは 22.298 × 91.995 × 48.000 mm です。左の固定側リンクはモーター取付部も含めて約 65.648 × 109.013 × 52.292 mm です。バウンディングボックスは固定指・パッドの接触位置や組付け公差を示しません。TPU パッド、指、取手の実物と治具の関係を測定してください。[公式 SO-101 URDF](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf)

固定側に付けた剛体ポインターの先端に球を取り付け、机に固定した浅い球座に中心を保持します。ポインターが可動指や取手の遊びの影響を受けないように取り付け、中心の位置を **固定 TCP 座標で** `tcp_to_fixture_point_m` に記録します。両者が一致する場合のみ `[0, 0, 0]` を明示します。球の底面や机と擦れる指先は回転中心と異なります。治具の向きは、例えば台座法線と固定指が指す水平方向の2軸を用いて規定します。再取り付け、握り替え、手首の屈伸は別の保持データで検証してください。腕に付けたまま成立しない場合は、剛体マウントの候補と元の取り付けをそれぞれ収録し、Skeleton 推定への影響から確認します。

## 校正順序

1. 左右をラベルで確認し、センサーを従来の手首ベルト位置にしっかり固定します。人の手やセンサーに対する取手の前後・上下を写真に残し、作業中と同じ握り方を決めます。上腕モードを使用する場合は `mocopi-track mount-check` に従い上腕も装着します。スマホアプリで標準校正を完了し、SEND 開始後に `mocopi-track mocopi-check --duration 10` で `skdf` と動作を確認します。センサー ID とマウント ID を記録し、Reset 後は新しい参照 ID を付けます。SLAM を使う場合は既存の head 校正と同じマップ・設定を使用します。
2. グリッパーを閉じ、治具に固定し、机に垂直な姿勢から左右・前後・斜めへ傾けます。20～30秒は収録の目安です。左右それぞれで fit と validation を別々に収録します。ブレや滑りが確認できたテイクはクリップせず取り直します。
3. Rotation はキー付き治具で完全な向きが分かる複数姿勢を用意します。各位置の `source_pose` を `human-gripper-pose-at` で出し、同じ World で独立測定した TCP の `world_tcp_pose` を記録します。fit は3姿勢以上、validation は2姿勢以上です。行列または `[x_m,y_m,z_m,qx,qy,qz,qw]` で指定します。垂直だけではヨーは確定しません。
4. World 登録では3点以上の非共線な基準点を使用します。6～9点と高さ違いの点が利用しやすい構成です。Base の XYZ 実測値と、その点へ TCP を合わせた推定手首姿勢を記録します。別の点を validation に使います。左右の観測を同じ Base 座標に登録します。Kabsch は反射なしの剛体変換を推定し、寸法スケールは推定しません。
5. 左右のモーター設定と範囲を既存の `lerobot-setup-motors`、`lerobot-calibrate` で完了します。開閉端と中間の複数点で、HumanGripper 生カウント、物理開口角、Robot CAD の同じ物理開口に対応する角度を実測します。角度表とは別の2点以上を validation に使います。両側で表と物理可動域を独立に測ります。
6. レシピを書き、`human-gripper-calibrate` の結果を `human-gripper-check-calibration` で読み直します。Pivot の P95・再現性、姿勢の最大誤差、World の独立点残差、開閉の角度確認を左右別に読みます。片腕だけを先に試す場合は、収録・レシピの両方に対象側だけを残します。
7. 装着を維持したまま、握り替え、手首の屈伸、時間経過、同じマウントの再装着を別々に収録します。各条件でキー付き治具を使って複数の姿勢を独立計測し、World 登録に使わなかった机上点で Base XYZ の絶対誤差も測ります。実体センサーをグリッパー本体に移す場合は別のマウント ID を付け、装着と Skeleton 推定を最初から検証します。

```bash
source .venv/bin/activate
mocopi-dataset capture --duration 30 --task pivot-left --reference-id workbench-epoch-A \
  --output outputs/mocopi/sessions/hg-left-fit
mocopi-dataset capture --duration 30 --task pivot-left-validation --reference-id workbench-epoch-A \
  --output outputs/mocopi/sessions/hg-left-validation
mocopi-dataset human-gripper-pivot --side left \
  --fit outputs/mocopi/sessions/hg-left-fit --validation outputs/mocopi/sessions/hg-left-validation \
  --output outputs/mocopi/reports/hg-left-pivot.json
mocopi-dataset human-gripper-pose-at \
  --input outputs/mocopi/sessions/hg-left-fit --side left --time-s 8.0
mocopi-dataset human-gripper-calibrate --recipe config/mocopi/human_gripper_calibration.local.yaml \
  --output outputs/mocopi/hg-calibration.json
mocopi-dataset human-gripper-check-calibration --calibration outputs/mocopi/hg-calibration.json
```

設定のひな型は [human_gripper_calibration.example.yaml](../config/mocopi/human_gripper_calibration.example.yaml) にあります。パスはレシピファイルの位置が基準です。右側でも別の fit/validation を採取します。`human_calibration_sha256` は対象の `HumanGripper_L.json` または `HumanGripper_R.json` の `sha256sum` です。点の測定根拠、治具とマウントの写真・測定表の参照もレシピと一緒に保存します。

Pivot は `[R_i, -I] [d,c]^T = -p_i` の最小二乗法を使用します。ランク6、特異値、条件数、二軸以上の回転分布、外れ値の比率、別テイクの P95 と offset 再現性を判定します。既定の外れ値閾値は10 mm、独立検証は15 mmです。指先の作業に必要な許容値を測定条件より先に決め、レシピへ記録します。Rotation を推定した後で `d_TCP = d_fixture − R_source_tcp @ p_tcp_fixture` を適用します。補正なしと、指定した場合は CAD の補正も同じ保持データで比較します。

## 推定手首と固定 TCP が剛体として扱えるかを確認する

固定点 Pivot だけでは姿勢まわりの変化や握り替え後の再現性を確認できません。`RIGIDITY_MEASUREMENTS` JSON に `max_position_m`、`max_orientation_deg`、`conditions` を用意します。対象側ごとに別々の収録を最低2条件用意します。各条件には `name`、`side`、`session`（JSON からの相対パス）、`mocopi_sha256`、`sensor_id`、`mount_id`、`measurement_basis`、`poses` を記録します。`poses` には最低3時刻の `timestamp_s`、治具や独立トラッカーから測った `world_tcp_pose` を入れます。登録に使わなかった点の `robot_point_m` があれば同じ行に入れ、異なる高さと姿勢も含めます。各 World 姿勢は同じマップのもので、校正済み手首から逆算した値は独立測定になりません。

```bash
mocopi-dataset human-gripper-evaluate-rigidity --calibration "$CALIBRATION" \
  --measurements "$RIGIDITY_MEASUREMENTS" --output "$RUN/rigidity.json"
```

結果には条件別の見かけの並進・回転オフセットと、保存済み剛体変換からの最大誤差・P95、独立 Base 点の誤差が出ます。`passes: false` の条件で収録する場合は、手首の屈伸やマウントのずれを切り分けてから同じ条件で再測定します。

同じ治具から再取り付けや時間経過を含む保持データを追加採取します。推定が変わる場合はマウントのずれ、手首推定、World のドリフトを確認します。Mocopi のリセットや SLAM マップの変更には新しい登録を用意します。固定カメラの AprilTag を追加する場合は、intrinsics、Camera-to-World と Tag-to-TCP を独立に校正し、同一の評価点・動作で比較します。タグ補正は今回の実装には含めていません。

## LeLab でのエピソード収録・評価

[LeLab の Mocopi / HumanGripper / MuJoCo 収録](lelab_human_gripper_recording.md) に、校正結果の選択、基準点の記録、複数エピソード収録、Resume、変換、レビュー、IK 比較と仮想 Cube 評価の操作をまとめています。
