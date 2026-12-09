import { useState } from "react";
import { Button } from "@/components/ui/button";

export type WizardTargetMode =
  | "mode_c_apriltag"
  | "mode_d_apriltag_imu"
  | "mode_e_apriltag_imu_mocopi";

type StepStatus = "done" | "current" | "pending" | "skipped";

type WizardStepDef = {
  step: number;
  title: string;
  description: string;
  tab: "apriltag" | "calibration" | "imu" | "capture" | "analyze";
  targetId: string;
  actionLabel: string;
  status: StepStatus;
  detail: string;
  manualConfirmKey?: string;
};

export type WizardProgressProps = {
  mode: WizardTargetMode;
  onModeChange: (mode: WizardTargetMode) => void;
  activeSides: ("left" | "right")[];
  headCamera: { device?: string | number; width?: number; height?: number; fps?: number };
  wristCameraCount: number;
  gripperCount: number;
  hasEncoderProfile: boolean;
  hasSheetPack: boolean;
  hasBoardProfile: boolean;
  hasIntrinsics: boolean;
  hasExtrinsics: boolean;
  hasLeftTcp: boolean;
  hasRightTcp: boolean;
  hasBaseReg: boolean;
  hasMocopiReg: boolean;
  hasMocopiRef: boolean;
  witmotionAssignedSides: string[];
  imuStationarySides: string[];
  hasLeftImuCal: boolean;
  hasRightImuCal: boolean;
  hasSavedSetupProfile: boolean;
  hasVisibilityCheck: boolean;
  liveMonitorActive: boolean;
  acceptedTakeCount: number;
  hasConvertResult: boolean;
  hasDatasetManifest: boolean;
  hasEvalResult: boolean;
  hasCompareResult: boolean;
  onJumpTo: (
    tab: "apriltag" | "calibration" | "imu" | "capture" | "analyze",
    elementId: string,
  ) => void;
};

const STORAGE_KEY = "lelab.tracking.wizard.manual_checks";

function loadManualChecks(): Record<string, boolean> {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    return raw ? (JSON.parse(raw) as Record<string, boolean>) : {};
  } catch {
    return {};
  }
}

export default function TrackingGuidedWizard(props: WizardProgressProps) {
  const [selectedStep, setSelectedStep] = useState(1);
  const [manualChecks, setManualChecks] = useState<Record<string, boolean>>(loadManualChecks);

  const toggleManual = (key: string) => {
    setManualChecks(current => {
      const next = { ...current, [key]: !current[key] };
      try {
        localStorage.setItem(STORAGE_KEY, JSON.stringify(next));
      } catch {
        // Ignore storage errors in restricted environments.
      }
      return next;
    });
  };

  const usesImu = props.mode !== "mode_c_apriltag";
  const usesMocopi = props.mode === "mode_e_apriltag_imu_mocopi";
  const needsLeft = props.activeSides.includes("left");
  const needsRight = props.activeSides.includes("right");

  const rawSteps: (Omit<WizardStepDef, "status"> & { ready: boolean; skipped?: boolean })[] = [
    {
      step: 1,
      title: "1. AprilTag 配置・原寸 100% 印刷",
      description:
        "机基準タグ 100..103 (60 mm) と左右 Top (ID 2, 6 / 20 mm 黒枠)・Side (ID 3, 7 / 28 mm) を確認し、PDF/PNG を原寸 100% で印刷して貼付します。",
      tab: "apriltag",
      targetId: "tracking-apriltag-sheet",
      actionLabel: "印刷・タグ設定へ",
      ready: Boolean(manualChecks.step1 || props.hasSheetPack),
      detail: props.hasSheetPack ? "印刷パック生成済み" : props.hasBoardProfile ? "ボード読込済み (印刷確認可)" : "印刷シート生成・確認待ち",
      manualConfirmKey: "step1",
    },
    {
      step: 2,
      title: "2. Head C270 (1280×720) & Wrist カメラ割当",
      description:
        "固定 Head C270 が 1280×720 / 30 FPS で認識され、左右 Wrist カメラが既存設定どおり接続されていることを確認します。",
      tab: "capture",
      targetId: "live-sensor-monitor",
      actionLabel: "ライブ接続確認へ",
      ready: Boolean(
        String(props.headCamera.device ?? "").trim() !== "" &&
          (props.headCamera.width ?? 1280) >= 1280 &&
          (props.headCamera.height ?? 720) >= 720 &&
          (manualChecks.step2 || props.liveMonitorActive),
      ),
      detail: String(props.headCamera.device ?? "").trim() !== ""
        ? `Head ${props.headCamera.width ?? 1280}×${props.headCamera.height ?? 720} / Wrist ${props.wristCameraCount}台`
        : "Head カメラ未選択",
      manualConfirmKey: "step2",
    },
    {
      step: 3,
      title: "3. HumanGripper エンコーダ換算校正",
      description:
        "既存 Verified Mapping に従い、左右 HumanGripper エンコーダと開閉端点・With Camera ジョイント換算プロファイルを紐付けます。",
      tab: "calibration",
      targetId: "tracking-encoder-calibration",
      actionLabel: "エンコーダ設定へ",
      ready: Boolean(props.hasEncoderProfile && props.gripperCount >= props.activeSides.length),
      detail: props.hasEncoderProfile
        ? `換算プロファイル選択済み (エンコーダ ${props.gripperCount}台)`
        : "エンコーダ換算プロファイル未保存",
    },
    {
      step: 4,
      title: "4. Head カメラ内部パラメータ校正 (ChArUco)",
      description:
        "印刷した ChArUco 用紙を 5枚以上さまざまな角度・距離で撮影し、カメラ行列とレンズ歪み係数を校正します。",
      tab: "calibration",
      targetId: "charuco-calibration",
      actionLabel: "ChArUco 校正へ",
      ready: props.hasIntrinsics,
      detail: props.hasIntrinsics ? "内部パラメータ保存済み" : "ChArUco 校正未完了",
    },
    {
      step: 5,
      title: "5. Table World 外部姿勢校正 (机タグ 2枚以上)",
      description:
        "ChArUco 用紙を外して机上のタグ 100..103 を 2枚以上映し、固定 Head カメラから Table World への座標変換を確定します。",
      tab: "calibration",
      targetId: "tracking-table-extrinsics",
      actionLabel: "机の外部校正へ",
      ready: props.hasExtrinsics,
      detail: props.hasExtrinsics ? "Table World 外部姿勢保存済み" : "Table World 未校正",
    },
    {
      step: 6,
      title: "6. 固定筐体タグ (Top / Side) 取付検証",
      description:
        "Top タグ (2, 6) と Side タグ (3, 7) を同時に映してマルチマーカー筐体配置・角角度を検証し、検出テストで 1.5px 以下を確認します。",
      tab: "apriltag",
      targetId: "tracking-mount-calibration",
      actionLabel: "筐体タグ検証へ",
      ready: Boolean(props.hasBoardProfile || manualChecks.step6),
      detail: props.hasBoardProfile ? "カスタム/検証済みボード適用済み" : "初期 CAD ボード使用中 (実測検証推奨)",
      manualConfirmKey: "step6",
    },
    {
      step: 7,
      title: "7. 左 HumanGripper 実測 TCP 設定 (定規でタグ中心 → 可動指軸ピン)",
      description:
        "左グリップに貼った AprilTag の黒枠寸法・向き・タグ中心から可動指付け根の回転軸ピン中心までの距離 (mm) を図解に沿って測って保存します。",
      tab: "calibration",
      targetId: "tracking-gripper-calibration",
      actionLabel: "左 TCP 手測定へ",
      skipped: !needsLeft,
      ready: !needsLeft || props.hasLeftTcp,
      detail: !needsLeft ? "右腕のみ選択のためスキップ" : props.hasLeftTcp ? "左 TCP 保存済み" : "左実測 TCP 未保存",
    },
    {
      step: 8,
      title: "8. 右 HumanGripper 実測 TCP 設定 (定規でタグ中心 → 可動指軸ピン)",
      description:
        "右グリップに貼った AprilTag の黒枠寸法・向き・タグ中心から可動指付け根の回転軸ピン中心までの距離 (mm) を図解に沿って測って保存します。",
      tab: "calibration",
      targetId: "tracking-gripper-calibration",
      actionLabel: "右 TCP 手測定へ",
      skipped: !needsRight,
      ready: !needsRight || props.hasRightTcp,
      detail: !needsRight ? "左腕のみ選択のためスキップ" : props.hasRightTcp ? "右 TCP 保存済み" : "右実測 TCP 未保存",
    },
    {
      step: 9,
      title: "9. Robot Base ↔ Table World 座標登録",
      description:
        "Robot Base 原点から見た机基準原点 (ID 100 中心) の実測 XYZ (m) と Yaw (°) を登録し、ロボットベース座標へ橋渡しします。",
      tab: "calibration",
      targetId: "tracking-base-registration",
      actionLabel: "Base 座標登録へ",
      ready: props.hasBaseReg,
      detail: props.hasBaseReg ? "Robot Base 登録済み" : "Robot Base 未登録",
    },
    {
      step: 10,
      title: "10. WT901BLECL 5.0 スキャン・左右割当 (Mode D/E)",
      description:
        "OS Bluetooth ペアリングは不要です。スマホ側を切断し、片方ずつ電源ON → スキャンして Left / Right に割り当て保存します。",
      tab: "imu",
      targetId: "tracking-imu-panel",
      actionLabel: "WT901BLECL 設定へ",
      skipped: !usesImu,
      ready: !usesImu || props.activeSides.every(side => props.witmotionAssignedSides.includes(side)),
      detail: !usesImu
        ? "Mode C (AprilTag のみ) のためスキップ"
        : `割当済み: ${props.witmotionAssignedSides.join(", ") || "なし"}`,
    },
    {
      step: 11,
      title: "11. IMU 静止バイアス・重力校正 (Mode D/E)",
      description:
        "左右それぞれグリッパーを机上に 2秒以上静止させ、Gyro バイアス・重力方向を校正保存します。",
      tab: "imu",
      targetId: "tracking-imu-stationary",
      actionLabel: "IMU 静止校正へ",
      skipped: !usesImu,
      ready: !usesImu || props.activeSides.every(side => props.imuStationarySides.includes(side)),
      detail: !usesImu
        ? "Mode C のためスキップ"
        : `静止校正済み: ${props.imuStationarySides.join(", ") || "なし"}`,
    },
    {
      step: 12,
      title: "12. IMU 筐体マウント・時刻差・磁気干渉検証 (Mode D/E)",
      description:
        "2パターンの回転テイク (生データ) から IMU-to-Marker 回転・時刻差を校正し、9軸 vs 6軸 vs AprilTag の磁気干渉を確認します。",
      tab: "imu",
      targetId: "tracking-imu-mount",
      actionLabel: "IMU マウント・磁気比較へ",
      skipped: !usesImu,
      ready: !usesImu || ((!needsLeft || props.hasLeftImuCal) && (!needsRight || props.hasRightImuCal)),
      detail: !usesImu
        ? "Mode C のためスキップ"
        : `完了状況: 左=${props.hasLeftImuCal ? "OK" : "未"} / 右=${props.hasRightImuCal ? "OK" : "未"}`,
    },
    {
      step: 13,
      title: "13. mocopi 共通 World 登録 (Mode E のみ)",
      description:
        "mocopi 手首トレースと AprilTag Table World の位置ペアをフィット・検証し、Mode E 用の共通 World 変換を登録します。",
      tab: "calibration",
      targetId: "tracking-gripper-calibration",
      actionLabel: "mocopi World 登録へ",
      skipped: !usesMocopi,
      ready: !usesMocopi || (props.hasMocopiReg && props.hasMocopiRef),
      detail: !usesMocopi ? "Mode C/D のためスキップ" : props.hasMocopiReg ? "mocopi 登録済み" : "mocopi World 未登録",
    },
    {
      step: 14,
      title: "14. プロファイル保存・全センサーライブ & 見え方確認",
      description:
        "校正セットを名前付き保存し、全センサーライブモニターで Wrist・Encoder・IMU 波形と約5秒の見え方テストに問題がないか確認します。",
      tab: "capture",
      targetId: "live-sensor-monitor",
      actionLabel: "ライブ・見え方確認へ",
      ready: Boolean(props.hasVisibilityCheck || (props.hasSavedSetupProfile && manualChecks.step14) || props.liveMonitorActive),
      detail: props.hasVisibilityCheck
        ? "見え方テスト実施済み"
        : props.liveMonitorActive
          ? "ライブモニター稼働中"
          : "プロファイル保存 / 見え方確認推奨",
      manualConfirmKey: "step14",
    },
    {
      step: 15,
      title: "15. 光学 Cube Pick & Place 収録・採否・一括変換",
      description:
        "Mode C/D/E で本番テイクを収録し、品質確認後に採用/棄却を決定して 30 FPS · 16ch LeRobot データセットを生成します。",
      tab: "capture",
      targetId: "tracking-capture-controls",
      actionLabel: "光学収録パネルへ",
      ready: Boolean(props.hasConvertResult || props.hasDatasetManifest || props.acceptedTakeCount > 0),
      detail: props.hasDatasetManifest
        ? "16ch データセット生成済み"
        : props.hasConvertResult
          ? "変換結果あり"
          : `採用テイク ${props.acceptedTakeCount} 本`,
    },
    {
      step: 16,
      title: "16. 定量評価 Exp A〜E & MuJoCo 同期動画・再生確認",
      description:
        "Exp A (水平移動量)〜Exp E (Mode A〜E & IK 比較) と MuJoCo 同期 MP4 で動きの一致を確認し、Replay/模倣学習へ進みます。",
      tab: "analyze",
      targetId: "tracking-analysis-controls",
      actionLabel: "定量評価・比較へ",
      ready: Boolean(props.hasEvalResult || props.hasCompareResult),
      detail: props.hasCompareResult
        ? "Mode A〜E 比較完了"
        : props.hasEvalResult
          ? "Exp 評価完了"
          : "Exp A〜E 評価待ち",
    },
  ];

  let foundCurrent = false;
  const steps: WizardStepDef[] = rawSteps.map(item => {
    if (item.skipped) {
      return { ...item, status: "skipped" };
    }
    if (item.ready) {
      return { ...item, status: "done" };
    }
    if (!foundCurrent) {
      foundCurrent = true;
      return { ...item, status: "current" };
    }
    return { ...item, status: "pending" };
  });

  const applicable = steps.filter(s => s.status !== "skipped");
  const doneCount = applicable.filter(s => s.status === "done").length;
  const currentStepObj = steps.find(s => s.status === "current") ?? steps[steps.length - 1];
  const activeStep = steps.find(s => s.step === selectedStep) ?? currentStepObj;

  return (
    <section
      className="space-y-3 rounded-xl border border-primary/40 bg-muted/15 p-4 text-sm"
      id="tracking-guided-wizard"
    >
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h3 className="text-base font-semibold">全16工程 ガイド付きワークフロー (Wizard)</h3>
          <p className="text-xs text-muted-foreground">
            目標トラッキング方式を選ぶと、16工程の必須手順とスキップ工程を自動で判定し、各手順へ誘導します。
          </p>
        </div>
        <div className="flex flex-wrap items-center gap-2 text-xs">
          <label className="flex items-center gap-1.5">
            <span>目標モード:</span>
            <select
              aria-label="Wizard 目標モード"
              className="rounded border border-border bg-background px-2 py-1 text-xs"
              value={props.mode}
              onChange={e => props.onModeChange(e.target.value as WizardTargetMode)}
            >
              <option value="mode_c_apriltag">Mode C: AprilTag のみ (IMU/mocopi 不要)</option>
              <option value="mode_d_apriltag_imu">Mode D: AprilTag + 6軸 IMU (推奨)</option>
              <option value="mode_e_apriltag_imu_mocopi">Mode E: Hybrid (+ mocopi 姿勢)</option>
            </select>
          </label>
          <span className="rounded bg-primary/15 px-2 py-1 font-medium tabular-nums">
            進捗 {doneCount} / {applicable.length} 完了 ({Math.round((doneCount / Math.max(applicable.length, 1)) * 100)}%)
          </span>
        </div>
      </div>

      {/* Stepper chips */}
      <div className="grid grid-cols-4 gap-1.5 sm:grid-cols-8 lg:grid-cols-[repeat(16,minmax(0,1fr))]">
        {steps.map(s => {
          const isSelected = activeStep.step === s.step;
          const badge =
            s.status === "done"
              ? "border-emerald-500/60 bg-emerald-500/15 text-emerald-300"
              : s.status === "skipped"
                ? "border-border/50 bg-muted/30 text-muted-foreground opacity-60"
                : s.status === "current"
                  ? "border-amber-400 bg-amber-500/15 text-amber-200"
                  : "border-border bg-background text-muted-foreground";
          return (
            <button
              key={s.step}
              type="button"
              onClick={() => setSelectedStep(s.step)}
              title={s.title}
              className={`rounded border px-2 py-1.5 text-center text-xs transition ${badge} ${
                isSelected ? "ring-2 ring-primary font-semibold" : ""
              }`}
            >
              <div>{s.step}</div>
              <div className="text-[10px]">
                {s.status === "done" ? "OK" : s.status === "skipped" ? "任意" : s.status === "current" ? "次" : "待"}
              </div>
            </button>
          );
        })}
      </div>

      {/* Active step detail card */}
      <div className="space-y-2 rounded-lg border bg-background/70 p-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h4 className="font-semibold">{activeStep.title}</h4>
          <span className="text-xs text-muted-foreground">{activeStep.detail}</span>
        </div>
        <p className="text-xs text-muted-foreground">{activeStep.description}</p>
        <div className="flex flex-wrap items-center gap-2 pt-1">
          <Button
            type="button"
            size="sm"
            variant="outline"
            disabled={activeStep.step <= 1}
            onClick={() => setSelectedStep(Math.max(1, activeStep.step - 1))}
          >
            前の工程
          </Button>
          <Button
            type="button"
            size="sm"
            onClick={() => props.onJumpTo(activeStep.tab, activeStep.targetId)}
          >
            {activeStep.actionLabel}
          </Button>
          {activeStep.manualConfirmKey && (
            <Button
              type="button"
              size="sm"
              variant="outline"
              onClick={() => {
                toggleManual(activeStep.manualConfirmKey!);
                if (!manualChecks[activeStep.manualConfirmKey!]) {
                  setSelectedStep(Math.min(16, activeStep.step + 1));
                }
              }}
            >
              {manualChecks[activeStep.manualConfirmKey] ? "手動確認を取り消す" : "この工程を完了にする"}
            </Button>
          )}
          <Button
            type="button"
            size="sm"
            variant="outline"
            disabled={activeStep.step >= 16}
            onClick={() => setSelectedStep(Math.min(16, activeStep.step + 1))}
          >
            次の工程へ
          </Button>
          {currentStepObj.step !== activeStep.step && (
            <Button
              type="button"
              size="sm"
              variant="ghost"
              onClick={() => setSelectedStep(currentStepObj.step)}
            >
              推奨工程 ({currentStepObj.step}) に戻る
            </Button>
          )}
        </div>
      </div>
    </section>
  );
}
