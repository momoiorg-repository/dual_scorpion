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
