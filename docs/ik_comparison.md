# IK の比較

既存のモード名は `default`、`position-only`、`hand-6dof`、`hand-6dof-upper-arm` です。主比較は6DoF同士です。この2モードの初回目標、開始姿勢、関節ステップ制限と回転許容値を揃え、上腕・肘の二次目標だけを変えます。最終的な肘の位置はロボットと人のリンク長によって異なるので、肘位置と上腕の方向角は分けて解釈します。成功率だけでなく位置・姿勢誤差も確認します。

```bash
source .venv/bin/activate
mocopi-dataset ik-compare \
  --dataset outputs/mocopi/datasets/episode-001-fps15-sync16 --episode 0 \
  --output outputs/ik_comparison/episode-001-recheck --preview-max-step-deg 20

mocopi-dataset human-gripper-compare-ik \
  --input outputs/mocopi/sessions/hg-cube-01 --calibration outputs/mocopi/hg-calibration.json \
  --reference-check outputs/mocopi/hg-cube-01-reference.json \
  --start-s 12 --end-s 22 --obstacles config/mocopi/bench.local.yaml \
  --report-dir outputs/ik_comparison/hg-cube-01
```

前者は従来と同じ入力から CSV、JSON、PNG、SVG を出します。後者は校正済み同一入力をすべてのモードに通し、保存した全フレームの誤差・関節・計算時間・接触をモード別 JSON と CSV にまとめます。接触数はモデル化したワークセルでの FK 接触です。持ち上げ・把持力・物体の挙動は別の実験で測ります。

## 接触の再監査と衝突回避

`human-gripper-compare-ik` は絶対 TCP を同一入力で従来4方式と `collision-aware` に通し、フレーム中と補間区間の接触を別々に記録します。衝突回避では既存の上腕補助 6DoF IK を初期解にし、左右の関節をまとめて接触法線方向に補正します。TCP 並進・姿勢、肘の補助目標、直前の角度・速度からの差を同時に評価し、幾何・TCP の許容値や補間検査に失敗した計画は Dataset 出力と実機の事前検証で拒否されます。

旧4方式のアーカイブと、同じアーカイブに接触補正を適用した結果は次のコマンドで再現できます。アーカイブを作成した設定と同じ MJCF を指定してください。

```bash
mocopi-dataset human-gripper-audit-contacts \
  --archive outputs/ik_comparison/human-gripper-integration-baseline \
  --output outputs/mocopi/reports/contact-audit-rerun
```

`contacts.csv` はフレーム、時刻、Link / Geom、ロボット Base の接触 XYZ、法線、符号付き距離・貫通量を含みます。`contact-frames.png` に各方式の最大貫通フレーム、`contact-timeline.png` に接触した全フレームを表示します。`summary.json` にコンパイル済み MJCF と URDF の16関節の整合性、対象の衝突メッシュ比較、補正後の TCP 誤差と関節速度・加速度・ジャークを保存します。モデル内の接触と実機の衝突可能性は別に判定します。

### With Camera の同一校正と操作区間

机上方式の校正から `human-gripper-compare-ik` を実行すると、5方式が同じ With Camera・固定 TCP・Raw タイムスタンプを使用します。`--phases "$PHASES"` には `pre_grasp`、`grasp`、`lift`、`place` をキーとし、それぞれ値を Raw の `[開始 timestamp_s, 終了 timestamp_s]` とした JSON または YAML を渡します。実際の映像・開閉値から区間を選びます。`summary.json` の `phases` に各区間の TCP 位置・姿勢の RMSE/P95/最大誤差と接触フレーム数を保存します。

比較の `minimum_collision_distance_m` は MuJoCo の衝突対象ペアについて25 mmまでの符号付き距離です。25 mm は探索範囲内にそれより短い距離が見つからなかったことを示します。接触の有無と補間検査は別に記録します。カメラ本体の box/cylinder、固定側の Convex Mount は Collision Geom に含まれます。現物の追加ケーブルやカバーは作業環境に反映してください。

## LeLab でのエピソード収録・評価

**Episode review → IK 比較** を選びます。Mocopi 単独の比較では、従来の `ik-compare` と同じ4方式を選択した Dataset エピソードに適用します。HumanGripper では、同期と基準点を確認した Raw を使って `collision-aware` を含む5方式を比較します。最終 IK で棄却したテイクでも、同期と基準点のチェックを通過していれば比較できます。比較の実行は変換済み Dataset や再生用 Plan を変更しません。

[LeLab の Mocopi / HumanGripper / MuJoCo 収録](lelab_human_gripper_recording.md) に、校正結果の選択、基準点の記録、複数エピソード収録、Resume、変換、レビュー、IK 比較と仮想 Cube 評価の操作をまとめています。
