# HumanGripper の固定 TCP を校正する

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

1. 従来の Mocopi 初期校正をデバイス側で済ませます。左右のセンサー ID とマウントを記録し、Reset 後は新しい参照 ID を付けます。SLAM を使う場合は既存の head 校正と同じマップ・設定を使用します。
2. グリッパーを閉じ、治具に固定し、机に垂直な姿勢から左右・前後・斜めへ傾けます。20～30秒は収録の目安です。左右それぞれで fit と validation を別々に収録します。ブレや滑りが確認できたテイクはクリップせず取り直します。
3. Rotation はキー付き治具で完全な向きが分かる複数姿勢を用意します。各位置の `source_pose` を `human-gripper-pose-at` で出し、同じ World で独立測定した TCP の `world_tcp_pose` を記録します。fit は3姿勢以上、validation は2姿勢以上です。行列または `[x_m,y_m,z_m,qx,qy,qz,qw]` で指定します。垂直だけではヨーは確定しません。
4. World 登録では3点以上の非共線な基準点を使用します。6～9点と高さ違いの点が利用しやすい構成です。Base の XYZ 実測値と、その点へ TCP を合わせた推定手首姿勢を記録します。別の点を validation に使います。左右の観測を同じ Base 座標に登録します。Kabsch は反射なしの剛体変換を推定し、寸法スケールは推定しません。
5. 左右のモーター設定と範囲を既存の `lerobot-setup-motors`、`lerobot-calibrate` で完了します。開閉端と中間の複数点で、HumanGripper 生カウント、物理開口角、Robot CAD の同じ物理開口に対応する角度を実測します。角度表とは別の2点以上を validation に使います。両側で表と物理可動域を独立に測ります。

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

同じ治具から再取り付けや時間経過を含む保持データを追加採取します。推定が変わる場合はマウントのずれ、手首推定、World のドリフトを確認します。Mocopi のリセットや SLAM マップの変更には新しい登録を用意します。固定カメラの AprilTag を追加する場合は、intrinsics、Camera-to-World と Tag-to-TCP を独立に校正し、同一の評価点・動作で比較します。タグ補正は今回の実装には含めていません。
