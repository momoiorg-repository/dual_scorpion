import { useEffect, useRef, useState } from "react";
import { Button } from "@/components/ui/button";
import { HumanGripperRulerDiagram } from "./HumanGripperRulerDiagram";

type Side = "left" | "right";
type TargetArms = "right" | "left" | "both";
type OffsetMode = "pivot" | "manual";
export type DeskCalibrationMode = "neutral_pose" | "desk_5pt";
type NeutralPreset = "forward_cam_up" | "vertical_cam_forward" | "vertical_cam_back";
type Api = <T,>(path: string, body?: unknown) => Promise<T>;
type Point = [number, number, number];

export type PivotPairInfo = {
  side: Side;
  reference_id: string;
  fit: string;
  validation: string;
  pivot_mode: "strict" | "mocopi";
};

type SampleEntry = {
  side?: Side | "all";
  index: number;
  split: "fit" | "validation";
  kind: "position" | "orientation" | "neutral";
  timestamp_s: number;
  spread_mm: number;
  frames: number;
  robot_point_m?: Point;
  axes?: [string, string];
  axis_frame?: "alignment" | "tcp";
};

type StationaryStatus = {
  id: string;
  active: boolean;
  calibration_mode?: DeskCalibrationMode;
  pose_preset?: NeutralPreset;
  side: Side;
  sides?: Side[];
  pivot_sides?: Side[];
  reference_id: string;
  hz: number;
  age_s: number | null;
  frames: number;
  bones: number[];
  wrist_mm: number[] | null;
  wrist_mm_by_side?: Partial<Record<Side, number[]>>;
  error: string | null;
  samples: {
    fit_position: SampleEntry[];
    validation_position: SampleEntry[];
    fit_orientation: SampleEntry[];
    validation_orientation: SampleEntry[];
    fit_neutral?: SampleEntry[];
    validation_neutral?: SampleEntry[];
  };
};

type StationaryResult = {
  calibration_path: string;
  motor_calibration_path?: string;
  motor_calibration_paths?: Partial<Record<Side, string>>;
  sides?: Side[];
  calibration: {
    calibration_id: string;
    registration: {
      fit_m: { p95: number; max: number };
      validation_m: { p95: number; max: number };
      threshold_m: number;
    };
    sides: Record<string, {
      pivot: { offset_m: number[]; mode?: string; pivot_mode?: string };
      orientation: {
        fit_deg: { p95: number; max: number };
        validation_deg: { p95: number; max: number };
        threshold_deg: number;
      };
    }>;
  };
};

export type StationaryTrackingDefaults = {
  host: string;
  port: number;
  source_ip: string;
  tracking_mode: string;
  sensor_id?: string;
  mount_id?: string;
  motor_calibration?: string;
  grippers?: Partial<Record<Side, { sensor_id?: string; mount_id?: string; motor_calibration?: string }>>;
};

export type AppliedStationaryCalibration = {
  side: Side;
  sides?: Side[];
  referenceId: string;
  calibrationPath: string;
  motorCalibrationPath?: string;
  motorCalibrationPaths?: Partial<Record<Side, string>>;
  sensorId: string;
  mountId: string;
  referencePoints: string;
};

const root = "/mocopi-recording";
const inputCls = "min-w-0 rounded border border-border bg-background px-2 py-1.5 text-sm";

function round4(n: number) {
  return Math.round(n * 10000) / 10000;
}

function buildGrid(origin: Point, direction: "plus_y" | "minus_y", dx: number, dy: number) {
  const xVec: Point = direction === "plus_y" ? [0, 1, 0] : [0, -1, 0];
  const yVec: Point = direction === "plus_y" ? [-1, 0, 0] : [1, 0, 0];
  const at = (u: number, v: number): Point => [
    round4(origin[0] + u * xVec[0] + v * yVec[0]),
    round4(origin[1] + u * xVec[1] + v * yVec[1]),
    round4(origin[2] + u * xVec[2] + v * yVec[2]),
  ];
  return {
    marks: { origin: at(0, 0), x_inward: at(dx, 0), y_along: at(0, dy) },
    fit: [at(0, 0), at(dx, 0), at(0, dy)] as Point[],
    validation: [at(dx, dy), at(dx * 0.5, dy * 0.5)] as Point[],
  };
}

const neutralPresets: { id: NeutralPreset; label: string; detail: string }[] = [
  {
    id: "forward_cam_up",
    label: "水平・前向き（指先を正面、カメラを上）— おすすめ",
    detail: "Dual Scorpion の初期姿勢と同じ向きです。胸〜机の前で両手を自然に構え、指先を正面・カメラを上に向けて静止します。",
  },
  {
    id: "vertical_cam_forward",
    label: "垂直・下向き（指先を真下、カメラを奥）",
    detail: "机の上にグリッパーを垂直に立て、カメラを奥（ロボット側）に向けて静止します。",
  },
  {
    id: "vertical_cam_back",
    label: "垂直・下向き（指先を真下、カメラを手前）",
    detail: "机の上にグリッパーを垂直に立て、カメラを自分側に向けて静止します。",
  },
];

// Verified against With Camera URDF: +Y_tcp = finger tip, +Z_tcp = wrist camera side (same on left & right).
const tcpOrientationPresets: { label: string; axes: [string, string] }[] = [
  { label: "指先を机の奥(+X)・カメラを上(+Z) [水平前向き]", axes: ["+y", "+z"] },
  { label: "指先を真下(-Z)・カメラを奥(+X) [垂直・カメラ前]", axes: ["+z", "-y"] },
  { label: "指先を真下(-Z)・カメラを手前(-X) [垂直・カメラ手前]", axes: ["-z", "-y"] },
  { label: "指先を机の左(+Y)・カメラを上(+Z) [水平左向き]", axes: ["+x", "+z"] },
  { label: "指先を机の右(-Y)・カメラを上(+Z) [水平右向き]", axes: ["-x", "+z"] },
];

const fitPointHints = [
  "① 手前右の基準点（原点）",
  "② 奥右の基準点（原点から奥 +ΔX）",
  "③ 手前左の基準点（原点から左 +ΔY）",
];
const valPointHints = [
  "④ 奥左の基準点（対角）",
  "⑤ 長方形の中央点",
];

function formatPoints(points: Point[]) {
  return points.map(p => p.join(" ")).join("\n");
}

function parsePoints(text: string): Point[] {
  const rows = text.trim().split("\n").filter(Boolean).map(line => line.trim().split(/[\s,]+/).map(Number));
  if (!rows.length || rows.some(r => r.length !== 3 || r.some(v => !Number.isFinite(v)))) {
    throw new Error("各行に X Y Z の3つの数値（メートル）を入力してください。");
  }
  return rows as Point[];
}

function shortFolder(path: string) {
  const parts = path.split("/").filter(Boolean);
  return parts.length >= 3 ? parts[parts.length - 3].slice(0, 8) : path;
}

function playTone(freq: number, durationMs = 110) {
  try {
    const AudioCtx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtx) return;
    const ctx = new AudioCtx();
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = "sine";
    osc.frequency.value = freq;
    gain.gain.value = 0.08;
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start();
    osc.stop(ctx.currentTime + durationMs / 1000);
    osc.onended = () => { void ctx.close().catch(() => {}); };
  } catch { /* ignore when audio is unavailable */ }
}

export default function StationaryCalibrationPanel({
  open, arm, setArm, referenceId, setReferenceId, api, baseUrl, locked, tracking,
  initialPivotPairs, defaultDeskMode = "desk_5pt", defaultOffsetMode, onApplied, onActiveChange,
}: {
  open: boolean;
  arm: Side;
  setArm: (side: Side) => void;
  referenceId: string;
  setReferenceId: (ref: string) => void;
  api: Api;
  baseUrl: string;
  locked: boolean;
  tracking?: StationaryTrackingDefaults;
  initialPivotPairs?: Partial<Record<Side, PivotPairInfo>>;
  defaultDeskMode?: DeskCalibrationMode;
  defaultOffsetMode?: OffsetMode;
  onApplied?: (applied: AppliedStationaryCalibration) => void;
  onActiveChange?: (active: boolean) => void;
}) {
  const hasInitialPivot = Boolean(initialPivotPairs?.left || initialPivotPairs?.right);
  const hasBothInitial = Boolean(initialPivotPairs?.left && initialPivotPairs?.right);

  const [discoveredPivots, setDiscoveredPivots] = useState<Partial<Record<Side, PivotPairInfo>>>({});
  const [deskMode, setDeskMode] = useState<DeskCalibrationMode>(defaultDeskMode);
  const [neutralPreset, setNeutralPreset] = useState<NeutralPreset>("forward_cam_up");
  const [targetArms, setTargetArms] = useState<TargetArms>(hasBothInitial ? "both" : arm);
  const [touchSide, setTouchSide] = useState<Side>(arm);
  const [offsetMode, setOffsetMode] = useState<OffsetMode>(
    defaultOffsetMode ?? (hasInitialPivot ? "pivot" : "manual"),
  );
  const [userChoseArms, setUserChoseArms] = useState(false);
  const [userChoseOffsetMode, setUserChoseOffsetMode] = useState(Boolean(defaultOffsetMode));

  const [sensorId, setSensorId] = useState(tracking?.sensor_id || `mocopi-${arm}-wrist`);
  const [mountId, setMountId] = useState(tracking?.mount_id || "wrist-strap");
  const [evidence, setEvidence] = useState("固定指先端を机の基準点へ接触");
  const [wristMm, setWristMm] = useState("0 0 0");
  const [direction, setDirection] = useState<"plus_y" | "minus_y">("plus_y");
  const [originText, setOriginText] = useState(() => (arm === "right" ? "0.05 0.15 0" : "-0.25 0.15 0"));
  const [dxM, setDxM] = useState(0.15);
  const [dyM, setDyM] = useState(0.2);
  const initialGrid = buildGrid(arm === "right" ? [0.05, 0.15, 0] : [-0.25, 0.15, 0], "plus_y", 0.15, 0.2);
  const [fitPointsText, setFitPointsText] = useState(() => formatPoints(initialGrid.fit));
  const [valPointsText, setValPointsText] = useState(() => formatPoints(initialGrid.validation));
  const [tableMarksText, setTableMarksText] = useState(() =>
    formatPoints([initialGrid.marks.origin, initialGrid.marks.x_inward, initialGrid.marks.y_along]),
  );
  const [maxRegMm, setMaxRegMm] = useState(40);
  const [maxOriDeg, setMaxOriDeg] = useState(20);
  const [fitOriIdx, setFitOriIdx] = useState<Record<Side, [number, number]>>({ right: [0, 1], left: [0, 1] });
  const [valOriIdx, setValOriIdx] = useState<Record<Side, number>>({ right: 0, left: 0 });

  const [guideId, setGuideId] = useState("");
  const [guidePending, setGuidePending] = useState(false);
  const [session, setSession] = useState<StationaryStatus | null>(null);
  const [result, setResult] = useState<StationaryResult | null>(null);
  const [busyKey, setBusyKey] = useState("");
  const [error, setError] = useState("");
  const [countdownSec, setCountdownSec] = useState(5);
  const [soundEnabled, setSoundEnabled] = useState(true);
  const [autoPhase, setAutoPhase] = useState<{
    stage: "countdown" | "fit" | "pause" | "validation" | "done";
    remaining?: number;
  } | null>(null);
  const autoAbortRef = useRef(false);
  const sessionIdRef = useRef<string | null>(null);
  sessionIdRef.current = session?.active ? session.id : null;
  const mountedRef = useRef(true);
  const discoveryRef = useRef({ arm, initialPivotPairs, setReferenceId, userChoseArms, userChoseOffsetMode });
  discoveryRef.current = { arm, initialPivotPairs, setReferenceId, userChoseArms, userChoseOffsetMode };

  const pivotPairs: Partial<Record<Side, PivotPairInfo>> = {
    ...discoveredPivots,
    ...initialPivotPairs,
  };
  const activeSides: Side[] = targetArms === "both" ? ["right", "left"] : [targetArms];
  const primarySide: Side = targetArms === "both" ? touchSide : targetArms;

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      autoAbortRef.current = true;
    };
  }, []);

  useEffect(() => {
    if (!open || session?.active) return;
    let disposed = false;
    void api<{ latest_by_side?: Partial<Record<Side, PivotPairInfo>> }>(root + "/recent-pivots")
      .then(data => {
        if (disposed || !data?.latest_by_side) return;
        const {
          arm: currentArm,
          initialPivotPairs: currentInitial,
          setReferenceId: updateRef,
          userChoseArms: choseArms,
          userChoseOffsetMode: choseOffset,
        } = discoveryRef.current;
        const found = data.latest_by_side;
        setDiscoveredPivots(found);
        const merged: Partial<Record<Side, PivotPairInfo>> = { ...found, ...currentInitial };
        const sameRef = merged.left && merged.right && merged.left.reference_id === merged.right.reference_id;
        if (!choseOffset && (merged.left || merged.right)) {
          setOffsetMode("pivot");
        }
        if (!choseArms && sameRef) {
          setTargetArms("both");
          setTouchSide("right");
          if (merged.right?.reference_id) updateRef(merged.right.reference_id);
        } else if (!choseArms && merged[currentArm]) {
          setTargetArms(currentArm);
          setTouchSide(currentArm);
          if (merged[currentArm]?.reference_id) updateRef(merged[currentArm]!.reference_id);
        }
      })
      .catch(() => {});
    return () => { disposed = true; };
  }, [api, open, session?.active]);

  useEffect(() => {
    onActiveChange?.(Boolean(session?.active));
  }, [onActiveChange, session?.active]);

  useEffect(() => {
    if (!open && sessionIdRef.current) {
      const id = sessionIdRef.current;
      sessionIdRef.current = null;
      void api(root + "/stationary-calibration/" + id + "/cancel", {}).catch(() => {});
      setSession(null);
    }
  }, [api, open]);

  useEffect(() => () => {
    if (sessionIdRef.current) {
      void api(root + "/stationary-calibration/" + sessionIdRef.current + "/cancel", {}).catch(() => {});
    }
  }, [api]);

  useEffect(() => {
    if (!session?.active) return;
    let disposed = false;
    const interval = window.setInterval(() => {
      void api<StationaryStatus>(root + "/stationary-calibration/" + session.id).then(next => {
        if (!disposed) setSession(next);
      }).catch(() => {});
    }, 450);
    return () => { disposed = true; window.clearInterval(interval); };
  }, [api, session?.active, session?.id]);

  function regenerateGrid(nextOriginText = originText, nextDir = direction, nextDx = dxM, nextDy = dyM) {
    try {
      const [origin] = parsePoints(nextOriginText);
      const grid = buildGrid(origin, nextDir, nextDx, nextDy);
      setFitPointsText(formatPoints(grid.fit));
      setValPointsText(formatPoints(grid.validation));
      setTableMarksText(formatPoints([grid.marks.origin, grid.marks.x_inward, grid.marks.y_along]));
      setError("");
    } catch (e) {
      setError((e as Error).message);
    }
  }

  async function showCad() {
    setGuidePending(true);
    setError("");
    try {
      const { id } = await api<{ id: string }>(root + "/calibration-jobs", {
        command: "cad", side: primarySide, support: "vertical",
      });
      for (let i = 0; i < 180; i++) {
        if (!mountedRef.current) return;
        const job = await api<{ status: string; error?: string }>(root + "/jobs/" + id);
        if (!mountedRef.current) return;
        if (job.status === "completed") { setGuideId(id); return; }
        if (job.status !== "running") { setError(job.error || "CAD図の生成に失敗しました。"); return; }
        await new Promise(resolve => window.setTimeout(resolve, 500));
      }
      if (mountedRef.current) setError("CAD図の生成がタイムアウトしました。");
    } catch (e) {
      if (mountedRef.current) setError((e as Error).message);
    } finally {
      if (mountedRef.current) setGuidePending(false);
    }
  }

  async function startSession() {
    setBusyKey("start");
    setError("");
    setResult(null);
    try {
      let tableMarksPayload: { origin: Point; x_inward: Point; y_along: Point } | undefined;
      if (deskMode === "desk_5pt") {
        const marks = parsePoints(tableMarksText);
        if (marks.length !== 3) throw new Error("机の軸（原点・+X奥・+Y沿い）は3行で入力してください。");
        const fitPts = parsePoints(fitPointsText);
        const valPts = parsePoints(valPointsText);
        if (fitPts.length < 3 || valPts.length < 2) {
          throw new Error("推定用の基準点は3点以上、検証用の基準点は2点以上必要です。");
        }
        tableMarksPayload = { origin: marks[0], x_inward: marks[1], y_along: marks[2] };
      }
      const [wrist] = parsePoints(wristMm);
      const motorCalibrationFor = (side: Side): string | null => {
        const perSide = tracking?.grippers?.[side]?.motor_calibration;
        if (perSide) return perSide;
        if (!tracking?.grippers && side === arm && tracking?.motor_calibration) {
          return tracking.motor_calibration;
        }
        return null;
      };
      const pivotSources: Record<string, unknown> = {};
      let effectiveRef = referenceId.trim();
      if (offsetMode === "pivot") {
        for (const s of activeSides) {
          const pair = pivotPairs[s];
          if (!pair) {
            throw new Error(`${s === "right" ? "右手" : "左手"}の Pivot 結果が見つかりません。先に Pivot 校正を行うか「Pivot なし」を選んでください。`);
          }
          const g = tracking?.grippers?.[s];
          pivotSources[s] = {
            fit: pair.fit,
            validation: pair.validation,
            pivot_mode: pair.pivot_mode || "mocopi",
            sensor_id: g?.sensor_id || (s === primarySide ? sensorId.trim() : `mocopi-${s}-wrist`),
            mount_id: g?.mount_id || mountId.trim(),
            motor_calibration: motorCalibrationFor(s),
          };
          if (pair.reference_id) effectiveRef = pair.reference_id;
        }
      }
      const started = await api<StationaryStatus>(root + "/stationary-calibration/start", {
        ...(deskMode === "neutral_pose" ? { calibration_mode: "neutral_pose", pose_preset: neutralPreset } : {}),
        side: primarySide,
        ...(activeSides.length > 1 ? { sides: activeSides } : {}),
        reference_id: effectiveRef,
        host: tracking?.host || "0.0.0.0",
        port: tracking?.port || 12351,
        source_ip: tracking?.source_ip || null,
        tracking_mode: tracking?.tracking_mode || "upper_body",
        sensor_id: sensorId.trim(),
        mount_id: mountId.trim(),
        physical_contact_evidence: evidence.trim(),
        wrist_to_tcp_mm: wrist,
        ...(Object.keys(pivotSources).length > 0 ? { pivot_sources: pivotSources } : {}),
        ...(tableMarksPayload ? { table_marks_base_m: tableMarksPayload } : {}),
        max_registration_mm: maxRegMm,
        max_orientation_deg: maxOriDeg,
        motor_calibration: motorCalibrationFor(primarySide),
      });
      if (started.reference_id && started.reference_id !== referenceId) {
        setReferenceId(started.reference_id);
      }
      setSession(started);
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusyKey("");
    }
  }

  async function captureSample(
    split: "fit" | "validation",
    kind: "position" | "orientation" | "neutral",
    index: number,
    sampleSide: Side,
    payload: { robot_point_m?: Point; axes?: [string, string]; axis_frame?: "alignment" | "tcp" } = {},
  ) {
    if (!session) return;
    const key = `${split}-${kind}-${sampleSide}-${index}`;
    setBusyKey(key);
    setError("");
    try {
      const response = await api<{ sample: SampleEntry; status: StationaryStatus }>(
        root + "/stationary-calibration/" + session.id + "/sample",
        {
          split,
          kind,
          index,
          ...(kind !== "neutral" && activeSides.length > 1 ? { side: sampleSide } : {}),
          ...payload,
        },
      );
      setSession(response.status);
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusyKey("");
    }
  }

  async function sleepCancelable(totalMs: number) {
    const deadline = Date.now() + totalMs;
    while (Date.now() < deadline) {
      if (autoAbortRef.current || !mountedRef.current) return false;
      await new Promise(resolve => window.setTimeout(resolve, Math.min(100, Math.max(10, deadline - Date.now()))));
    }
    return !autoAbortRef.current && mountedRef.current;
  }

  async function runAutoNeutralCapture() {
    if (!session) return;
    const sid = session.id;
    autoAbortRef.current = false;
    setBusyKey("auto-neutral");
    setError("");
    try {
      for (let remain = countdownSec; remain > 0; remain--) {
        if (autoAbortRef.current || !mountedRef.current) return;
        setAutoPhase({ stage: "countdown", remaining: remain });
        if (soundEnabled) playTone(remain <= 3 ? 660 : 520, 90);
        if (!(await sleepCancelable(1000))) return;
      }
      if (autoAbortRef.current || !mountedRef.current) return;
      setAutoPhase({ stage: "fit" });
      if (soundEnabled) playTone(880, 170);
      const fitRes = await api<{ sample: SampleEntry; status: StationaryStatus }>(
        root + "/stationary-calibration/" + sid + "/sample",
        { split: "fit", kind: "neutral", index: 0 },
      );
      if (autoAbortRef.current || !mountedRef.current) return;
      setSession(fitRes.status);

      setAutoPhase({ stage: "pause" });
      if (countdownSec > 0 && !(await sleepCancelable(1000))) return;
      if (autoAbortRef.current || !mountedRef.current) return;

      setAutoPhase({ stage: "validation" });
      if (soundEnabled) playTone(880, 140);
      const valRes = await api<{ sample: SampleEntry; status: StationaryStatus }>(
        root + "/stationary-calibration/" + sid + "/sample",
        { split: "validation", kind: "neutral", index: 0 },
      );
      if (autoAbortRef.current || !mountedRef.current) return;
      setSession(valRes.status);
      setAutoPhase({ stage: "done" });
      if (soundEnabled) {
        playTone(1046, 120);
        window.setTimeout(() => { if (mountedRef.current) playTone(1318, 220); }, 140);
      }
    } catch (e) {
      if (mountedRef.current) {
        setAutoPhase(null);
        setError((e as Error).message);
      }
    } finally {
      if (mountedRef.current) setBusyKey("");
    }
  }

  function stopAutoNeutral() {
    autoAbortRef.current = true;
    setAutoPhase(null);
    setBusyKey("");
  }

  async function finishSession() {
    if (!session) return;
    autoAbortRef.current = true;
    setAutoPhase(null);
    setBusyKey("finish");
    setError("");
    try {
      const [wrist] = parsePoints(wristMm);
      const done = await api<StationaryResult>(
        root + "/stationary-calibration/" + session.id + "/finish",
        { max_registration_mm: maxRegMm, max_orientation_deg: maxOriDeg, wrist_to_tcp_mm: wrist },
      );
      setResult(done);
      setSession(null);
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusyKey("");
    }
  }

  async function cancelSession() {
    if (!session) return;
    autoAbortRef.current = true;
    setAutoPhase(null);
    setBusyKey("cancel");
    try {
      await api(root + "/stationary-calibration/" + session.id + "/cancel", {});
    } catch { /* ignore */ }
    setSession(null);
    setBusyKey("");
  }

  let fitPoints: Point[] = [];
  let valPoints: Point[] = [];
  try { fitPoints = parsePoints(fitPointsText); } catch { /* validated on start */ }
  try { valPoints = parsePoints(valPointsText); } catch { /* validated on start */ }

  const sessionSides: Side[] = session?.sides?.length ? session.sides : activeSides;
  const sessionMode: DeskCalibrationMode = session?.calibration_mode ?? deskMode;
  const findPosSample = (bucket: "fit_position" | "validation_position", index: number) =>
    session?.samples[bucket].find(item => item.index === index);
  const findOriSample = (bucket: "fit_orientation" | "validation_orientation", sampleSide: Side, index: number) =>
    session?.samples[bucket].find(item => (item.side ?? session.side) === sampleSide && item.index === index);
  const fitNeutralDone = session?.samples.fit_neutral?.[0];
  const valNeutralDone = session?.samples.validation_neutral?.[0];

  const canFinish = Boolean(
    session && (
      sessionMode === "neutral_pose"
        ? Boolean(fitNeutralDone && valNeutralDone)
        : (
          session.samples.fit_position.length >= 3 &&
          session.samples.validation_position.length >= 2 &&
          sessionSides.every(s =>
            session.samples.fit_orientation.some(item => (item.side ?? session.side) === s) &&
            session.samples.validation_orientation.some(item => (item.side ?? session.side) === s),
          )
        )
    ),
  );
  const contactImg = baseUrl + root + "/jobs/" + guideId + "/files/cad/" + primarySide + "-contact.png";
  const alignImg = baseUrl + root + "/jobs/" + guideId + "/files/cad/" + primarySide + "-alignment.png";
  const usingPivotInSession = Boolean(session?.pivot_sides?.length);
  const selectedNeutralPreset = neutralPresets.find(p => p.id === neutralPreset) ?? neutralPresets[0];

  return (
    <div className="min-w-0 space-y-4">
      <div className="rounded-md border border-primary/30 bg-primary/5 p-3 text-sm">
        <p className="font-medium">
          {deskMode === "neutral_pose"
            ? offsetMode === "manual"
              ? "定規でシンプル手測定 ＋ ニュートラル姿勢一発合わせ（Pivot なし・机の5点不要）"
              : "ニュートラル姿勢で一発合わせ（机の5点計測なし・Calibration JSON 作成）"
            : offsetMode === "pivot"
              ? "Pivot 結果を引き継いで、机の5点と向きを合わせます（Calibration JSON 作成）"
              : "静止タッチ校正（Pivot なし・定規で手測定）"}
        </p>
        <p className="mt-1 text-xs text-muted-foreground">
          {deskMode === "neutral_pose"
            ? offsetMode === "manual"
              ? <>下の図解のとおり<strong>手首センサー中心 → 可動指の付け根ピン（TCP）</strong>を定規で測って mm で入力し、<strong>いつもの位置で正面に構えてボタンを 2 回押すだけ</strong>で収録用 <code>calibration.json</code> が完成します（25秒 Pivot や机5点タッチは不要です）。</>
              : <>机の座標を定規で測る必要はありません。<strong>いつもの位置でグリッパーを正面に構えてボタンを 2 回押すだけ</strong>で、左右の結果と組み合わせて収録用 <code>calibration.json</code> を作成します。</>
            : <>机の上の決まった <strong>5 点に固定指の先端を順番にタッチ</strong>し、さらに<strong>グリッパーを机の方向へ合わせて数回静止</strong>してボタンを押すだけで、収録用の <code>calibration.json</code> が自動完成します。</>}
        </p>
      </div>

      {error && <p role="alert" className="rounded-md border border-red-500/50 p-2 text-sm text-red-500">{error}</p>}

      {result ? (
        <div className="space-y-3">
          <div role="status" className="space-y-1 rounded-md border border-emerald-600/50 bg-emerald-600/5 p-3 text-sm">
            <p className="font-medium">
              {Object.values(result.calibration.sides).some(s => s.pivot.mode === "pivot")
                ? "Pivot + 机の位置・向き校正 合格 · Calibration JSON を作成しました"
                : "静止タッチ校正 合格 · Calibration JSON を作成しました"}
            </p>
            <p>
              位置誤差: 推定 P95 {(result.calibration.registration.fit_m.p95 * 1000).toFixed(1)} mm ·
              検証 P95 {(result.calibration.registration.validation_m.p95 * 1000).toFixed(1)} mm ·
              検証最大 {(result.calibration.registration.validation_m.max * 1000).toFixed(1)} mm
              （基準 {(result.calibration.registration.threshold_m * 1000).toFixed(0)} mm）
            </p>
            {Object.entries(result.calibration.sides).map(([sideKey, sideInfo]) => (
              <div key={sideKey} className="border-t border-emerald-600/20 pt-1">
                <p>
                  <strong>{sideKey === "right" ? "右手" : "左手"}</strong> · 姿勢誤差: 推定 P95 {sideInfo.orientation.fit_deg.p95.toFixed(1)}° ·
                  検証最大 {sideInfo.orientation.validation_deg.max.toFixed(1)}°
                  （基準 {sideInfo.orientation.threshold_deg.toFixed(0)}°）
                </p>
                <p className="text-xs">
                  手首→固定指先端オフセット XYZ (
                  {sideInfo.pivot.offset_m.map(v => (v * 1000).toFixed(1)).join(", ")}) mm
                </p>
              </div>
            ))}
            <p className="break-all text-xs text-muted-foreground">保存先: {result.calibration_path}</p>
          </div>
          <div className="flex flex-wrap gap-2">
            <Button onClick={() => {
              const resultSides = (result.sides ?? Object.keys(result.calibration.sides)) as Side[];
              const refSide = resultSides.includes(touchSide) ? touchSide : resultSides[0] ?? primarySide;
              const isNeutral = (result.calibration.registration as { mode?: string }).mode === "neutral_pose";
              onApplied?.({
                side: refSide,
                sides: resultSides,
                referenceId: referenceId.trim(),
                calibrationPath: result.calibration_path,
                motorCalibrationPath: result.motor_calibration_path,
                motorCalibrationPaths: result.motor_calibration_paths,
                sensorId: sensorId.trim(),
                mountId: mountId.trim(),
                referencePoints: isNeutral ? "" : fitPoints.slice(0, 3).map(p => `${refSide} ${p.join(" ")}`).join("\n"),
              });
            }}>この校正を収録設定へ反映して閉じる</Button>
            <Button variant="outline" onClick={() => setResult(null)}>別条件でやり直す</Button>
          </div>
        </div>
      ) : !session ? (
        <div className="min-w-0 space-y-3">
          <div className="grid gap-3 sm:grid-cols-2">
            <label className="grid min-w-0 gap-1 text-sm">合わせ方
              <select className={inputCls + " w-full"} value={deskMode} disabled={locked || Boolean(busyKey)}
                onChange={e => { setDeskMode(e.target.value as DeskCalibrationMode); setError(""); }}>
                <option value="neutral_pose">ニュートラル姿勢で一発合わせ（机の5点不要・おすすめ）</option>
                <option value="desk_5pt">机の基準点 5 点タッチ（実測座標あり）</option>
              </select>
            </label>
            <label className="grid min-w-0 gap-1 text-sm">校正する手
              <select className={inputCls + " w-full"} value={targetArms} disabled={locked || Boolean(busyKey)}
                onChange={e => {
                  const next = e.target.value as TargetArms;
                  setUserChoseArms(true);
                  setTargetArms(next);
                  const nextSide: Side = next === "left" ? "left" : "right";
                  setTouchSide(nextSide);
                  if (next !== "both") setArm(next);
                  setSensorId(tracking?.grippers?.[nextSide]?.sensor_id || tracking?.sensor_id || `mocopi-${nextSide}-wrist`);
                  const nextOrig = nextSide === "right" ? "0.05 0.15 0" : "-0.25 0.15 0";
                  setOriginText(nextOrig);
                  regenerateGrid(nextOrig, direction, dxM, dyM);
                  setGuideId("");
                }}>
                <option value="both">両手まとめて（左＋右）</option>
                <option value="right">右手のみ</option>
                <option value="left">左手のみ</option>
              </select>
            </label>
            <label className="grid min-w-0 gap-1 text-sm">TCP オフセット方式（測り方）
              <select className={inputCls + " w-full"} value={offsetMode} disabled={locked || Boolean(busyKey)}
                onChange={e => { setUserChoseOffsetMode(true); setOffsetMode(e.target.value as OffsetMode); setError(""); }}>
                <option value="manual">定規でシンプルに手測定（Pivot なし・推奨）</option>
                <option value="pivot">[開発中 / 旧方式] 過去の Pivot スイープ結果を使う</option>
              </select>
            </label>
            <label className="grid min-w-0 gap-1 text-sm">World Reference ID
              <input className={inputCls + " w-full"} value={referenceId} disabled={locked}
                onChange={e => setReferenceId(e.target.value)} />
            </label>
          </div>

          {offsetMode === "pivot" ? (
            <div className="space-y-1.5 rounded-lg border border-emerald-600/30 bg-emerald-600/5 p-3 text-xs">
              <p className="font-medium text-sm">引き継ぐ Pivot 収録データ（自動検出）</p>
              {activeSides.map(s => {
                const pair = pivotPairs[s];
                return (
                  <p key={s} className={pair ? "break-words" : "break-words text-amber-500"}>
                    <strong>{s === "right" ? "右手" : "左手"}</strong>:{" "}
                    {pair
                      ? `検出済（fit ${shortFolder(pair.fit)} / val ${shortFolder(pair.validation)} · ID: ${pair.reference_id}）`
                      : "未検出（先にタブ1で Pivot 収録するか、「Pivot なし」を選んでください）"}
                  </p>
                );
              })}
            </div>
          ) : (() => {
            const parts = wristMm.trim().split(/[\s,]+/).map(Number);
            const wx = Number.isFinite(parts[0]) ? parts[0] : 0;
            const wy = Number.isFinite(parts[1]) ? parts[1] : 0;
            const wz = Number.isFinite(parts[2]) ? parts[2] : 0;
            const setAxis = (idx: 0 | 1 | 2, val: number) => {
              const next = [wx, wy, wz];
              next[idx] = Number.isFinite(val) ? val : 0;
              setWristMm(next.join(" "));
            };
            return (
              <div className="space-y-3 rounded-lg border bg-muted/20 p-3 text-xs">
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <p className="text-sm font-medium">定規で測る場所：Mocopi センサー中心 → TCP（動く指の付け根ピン）</p>
                  <div className="flex flex-wrap gap-1.5">
                    <Button type="button" size="sm" variant="outline" disabled={locked} onClick={() => setWristMm("0 70 0")}>
                      手首バンド標準 (0, 70, 0 mm)
                    </Button>
                    <Button type="button" size="sm" variant="outline" disabled={locked} onClick={() => setWristMm("0 0 0")}>
                      グリッパー本体直付 (0, 0, 0 mm)
                    </Button>
                  </div>
                </div>
                <div className="grid gap-3 md:grid-cols-[minmax(250px,0.84fr)_minmax(0,1.32fr)] md:items-start">
                  <div className="space-y-2.5">
                    <div className="grid gap-2.5 sm:grid-cols-2">
                      <label className="grid min-w-0 gap-1 text-xs">左右ずれ X [mm]（右+ / 左-）
                        <input className={inputCls + " w-full"} type="number" step="1" aria-label="手首→TCP X mm"
                          value={wx} disabled={locked} onChange={e => setAxis(0, Number(e.target.value))} />
                      </label>
                      <label className="grid min-w-0 gap-1 text-xs">前後の長さ Y [mm]（指先方向 +）
                        <input className={inputCls + " w-full"} type="number" step="1" aria-label="手首→TCP Y mm"
                          value={wy} disabled={locked} onChange={e => setAxis(1, Number(e.target.value))} />
                      </label>
                      <label className="grid min-w-0 gap-1 text-xs">上下ずれ Z [mm]（カメラ側上 + / 下 -）
                        <input className={inputCls + " w-full"} type="number" step="1" aria-label="手首→TCP Z mm"
                          value={wz} disabled={locked} onChange={e => setAxis(2, Number(e.target.value))} />
                      </label>
                      <label className="grid min-w-0 gap-1 text-xs">まとめて確認 XYZ [mm]
                        <input className={inputCls + " w-full"} aria-label="手首→TCP(ヒンジ軸) XYZ [mm]" value={wristMm} disabled={locked}
                          onChange={e => setWristMm(e.target.value)} />
                      </label>
                      <label className="grid min-w-0 gap-1 text-xs">Sensor ID（センサーID）
                        <input className={inputCls + " w-full"} value={sensorId} disabled={locked}
                          onChange={e => setSensorId(e.target.value)} />
                      </label>
                      <label className="grid min-w-0 gap-1 text-xs">Mount ID（装着位置ID）
                        <input className={inputCls + " w-full"} value={mountId} disabled={locked}
                          onChange={e => setMountId(e.target.value)} />
                      </label>
                    </div>
                    <p className="rounded border border-amber-500/30 bg-amber-500/10 px-2.5 py-1.5 text-[11px] leading-relaxed text-muted-foreground">
                      <strong className="text-foreground">斜めに付いていても斜辺では測りません：</strong>
                      カメラ上向き（+Z）・指先正面（+Y）に構え、定規を前後 Y・上下 Z・左右 X に別々に当てて測ります。
                    </p>
                  </div>
                  <HumanGripperRulerDiagram
                    side={primarySide}
                    xyzMm={[wx, wy, wz]}
                    showSideToggle={targetArms === "both"}
                    onSelectSide={setTouchSide}
                  />
                </div>
              </div>
            );
          })()}

          {deskMode === "neutral_pose" ? (
            <div className="space-y-2 rounded-lg border p-3">
              <p className="text-sm font-medium">構える姿勢（基準向き）を選ぶ</p>
              <select className={inputCls + " w-full"} value={neutralPreset} disabled={locked}
                onChange={e => setNeutralPreset(e.target.value as NeutralPreset)}>
                {neutralPresets.map(p => <option key={p.id} value={p.id}>{p.label}</option>)}
              </select>
              <p className="text-xs text-muted-foreground">{selectedNeutralPreset.detail}</p>
            </div>
          ) : (
            <div className="space-y-2 rounded-lg border p-3">
              <p className="text-sm font-medium">机の基準点 5 点（Robot Base 座標 [m]）</p>
              <p className="text-xs text-muted-foreground">
                机の上にテープで長方形（例: 奥行 15 cm × 横幅 20 cm）を貼り、手前右角の座標を入れると 5 点（四隅＋中央）を自動作成します。
              </p>
              <div className="grid gap-2 sm:grid-cols-2 lg:grid-cols-12">
                <label className="grid min-w-0 gap-1 text-xs sm:col-span-2 lg:col-span-5">机の向き
                  <select className={inputCls + " w-full"} value={direction} onChange={e => {
                    const d = e.target.value as "plus_y" | "minus_y";
                    setDirection(d);
                    regenerateGrid(originText, d, dxM, dyM);
                  }}>
                    <option value="plus_y">正面（+X=Base+Y奥 / +Y=Base-X左）</option>
                    <option value="minus_y">手前（+X=Base-Y手前 / +Y=Base+X右）</option>
                  </select>
                </label>
                <label className="grid min-w-0 gap-1 text-xs lg:col-span-3">原点 Base X Y Z [m]
                  <input className={inputCls + " w-full"} value={originText} onChange={e => {
                    setOriginText(e.target.value);
                    regenerateGrid(e.target.value, direction, dxM, dyM);
                  }} />
                </label>
                <label className="grid min-w-0 gap-1 text-xs lg:col-span-2">奥行 ΔX [m]
                  <input className={inputCls + " w-full"} type="number" min={0.05} max={0.6} step={0.01} value={dxM}
                    onChange={e => { const v = Number(e.target.value); setDxM(v); regenerateGrid(originText, direction, v, dyM); }} />
                </label>
                <label className="grid min-w-0 gap-1 text-xs lg:col-span-2">横幅 ΔY [m]
                  <input className={inputCls + " w-full"} type="number" min={0.05} max={0.6} step={0.01} value={dyM}
                    onChange={e => { const v = Number(e.target.value); setDyM(v); regenerateGrid(originText, direction, dxM, v); }} />
                </label>
              </div>
              <details className="text-xs">
                <summary className="cursor-pointer text-muted-foreground">生成された 5点・机軸・ID詳細を編集</summary>
                <div className="mt-2 grid gap-2 sm:grid-cols-3">
                  <label className="grid min-w-0 gap-1">推定用 3点以上 (X Y Z [m])
                    <textarea rows={3} className={inputCls + " w-full"} value={fitPointsText} onChange={e => setFitPointsText(e.target.value)} />
                  </label>
                  <label className="grid min-w-0 gap-1">検証用 2点以上 (X Y Z [m])
                    <textarea rows={3} className={inputCls + " w-full"} value={valPointsText} onChange={e => setValPointsText(e.target.value)} />
                  </label>
                  <label className="grid min-w-0 gap-1">机軸 3点 (原点 / +X / +Y)
                    <textarea rows={3} className={inputCls + " w-full"} value={tableMarksText} onChange={e => setTableMarksText(e.target.value)} />
                  </label>
                </div>
                <div className="mt-2 grid gap-2 sm:grid-cols-3">
                  <label className="grid min-w-0 gap-1">Sensor ID
                    <input className={inputCls + " w-full"} value={sensorId} onChange={e => setSensorId(e.target.value)} />
                  </label>
                  <label className="grid min-w-0 gap-1">Mount ID
                    <input className={inputCls + " w-full"} value={mountId} onChange={e => setMountId(e.target.value)} />
                  </label>
                  <label className="grid min-w-0 gap-1">接触点の一致根拠メモ
                    <input className={inputCls + " w-full"} value={evidence} onChange={e => setEvidence(e.target.value)} />
                  </label>
                </div>
              </details>
            </div>
          )}

          <div className="flex flex-wrap gap-2">
            <Button disabled={locked || Boolean(busyKey) || !referenceId.trim()} onClick={() => void startSession()}>
              {busyKey === "start" ? "Mocopi 接続中…" : deskMode === "neutral_pose" ? "Mocopi に接続してニュートラル合わせ開始" : "Mocopi に接続して静止タッチ開始"}
            </Button>
            <Button variant="outline" disabled={locked || guidePending} onClick={() => void showCad()}>
              {guidePending ? "CAD図を生成中…" : "CADの先端・向きを確認"}
            </Button>
          </div>

          {guideId && <div className="grid gap-2 sm:grid-cols-2">
            <a href={contactImg} target="_blank" rel="noreferrer">
              <img className="w-full rounded border bg-white" src={contactImg} alt="固定指の赤い角" />
            </a>
            <a href={alignImg} target="_blank" rel="noreferrer">
              <img className="w-full rounded border bg-white" src={alignImg} alt="固定指の姿勢合わせ面" />
            </a>
          </div>}
        </div>
      ) : (
        <div className="space-y-4">
          <div className="flex flex-wrap items-center justify-between gap-2 rounded-md border bg-muted/40 p-2.5 text-xs">
            <div>
              <strong>Mocopi 接続中</strong>
              {usingPivotInSession && " · Pivot 結果を引き継ぎ中"} ·{" "}
              {session.frames > 0
                ? `${session.hz.toFixed(1)} Hz · ${sessionSides.map(s => {
                    const xyz = session.wrist_mm_by_side?.[s] ?? (s === session.side ? session.wrist_mm : null);
                    return `${s === "right" ? "右手" : "左手"} (${xyz?.join(", ") ?? "—"}) mm`;
                  }).join(" / ")}`
                : "受信待ち… スマホアプリの SEND を確認してください"}
              {session.error && <span className="ml-2 text-red-500">{session.error}</span>}
            </div>
            <Button size="sm" variant="ghost" disabled={Boolean(busyKey)} onClick={() => void cancelSession()}>
              中断して戻る
            </Button>
          </div>

          {sessionMode === "neutral_pose" ? (
            <div className="space-y-3 rounded-lg border p-3">
              <h4 className="text-sm font-medium">ニュートラル姿勢を記録（カウントダウン自動記録・両手フリー対応）</h4>
              <p className="text-xs text-muted-foreground">{selectedNeutralPreset.detail}</p>

              <div className="space-y-2 rounded-md border border-primary/40 bg-primary/5 p-3">
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <div className="min-w-0">
                    <p className="text-sm font-medium">
                      両手フリー自動連続記録（マウスから手を離して構えられます）
                    </p>
                    <p className="text-xs text-muted-foreground">
                      ボタンを押したらマウスから手を離し、{sessionSides.length > 1 ? "左右両方の" : sessionSides[0] === "right" ? "右手の" : "左手の"}グリッパーを構えて静止してください。1回目と2回目（確認用）を自動で連続取得します。
                    </p>
                  </div>
                  <div className="flex flex-wrap items-center gap-2">
                    <label className="flex items-center gap-1.5 text-xs">待ち時間
                      <select aria-label="カウントダウン待ち時間" className={inputCls + " py-1 text-xs"} value={countdownSec}
                        disabled={Boolean(busyKey)}
                        onChange={e => setCountdownSec(Number(e.target.value))}>
                        <option value={3}>3秒</option>
                        <option value={5}>5秒（おすすめ）</option>
                        <option value={8}>8秒</option>
                        <option value={0}>0秒（即時）</option>
                      </select>
                    </label>
                    <label className="flex items-center gap-1 text-xs">
                      <input type="checkbox" checked={soundEnabled} disabled={Boolean(busyKey)}
                        onChange={e => setSoundEnabled(e.target.checked)} />
                      合図音
                    </label>
                  </div>
                </div>
                <div className="flex flex-wrap items-center gap-2">
                  {busyKey === "auto-neutral" ? (
                    <Button size="sm" variant="destructive" onClick={stopAutoNeutral}>
                      カウントダウンを中止
                    </Button>
                  ) : (
                    <Button size="sm" disabled={Boolean(busyKey)} onClick={() => void runAutoNeutralCapture()}>
                      {countdownSec > 0
                        ? `${countdownSec}秒後に 1回目→2回目 を自動記録（両手フリー）`
                        : "1回目→2回目 を自動連続記録"}
                    </Button>
                  )}
                </div>
                {autoPhase && (
                  <div role="status" aria-live="assertive"
                    className={`rounded-md border px-3 py-2 text-sm font-medium ${
                      autoPhase.stage === "done"
                        ? "border-emerald-600/50 bg-emerald-600/10 text-emerald-600"
                        : "border-primary/50 bg-background text-foreground"
                    }`}>
                    {autoPhase.stage === "countdown" && (
                      <span>あと <strong className="text-lg tabular-nums">{autoPhase.remaining}</strong> 秒… マウスから手を離してグリッパーを構えてください</span>
                    )}
                    {autoPhase.stage === "fit" && "1回目を記録中… そのまま静止してください"}
                    {autoPhase.stage === "pause" && "そのまま 1 秒静止してください（続けて2回目を記録します）"}
                    {autoPhase.stage === "validation" && "2回目（確認用）を記録中… そのまま静止してください"}
                    {autoPhase.stage === "done" && "1回目・2回目とも記録完了！グリッパーを置いて下の「校正 JSON を作成」を押してください。"}
                  </div>
                )}
              </div>

              <div className="space-y-2">
                <div className="flex flex-wrap items-center justify-between gap-2 rounded border px-3 py-2 text-xs">
                  <div>
                    <strong>1. 基準のニュートラル姿勢</strong>
                    <p className="text-muted-foreground">
                      片手で操作する場合や 1 回目だけ撮り直す場合はこちらを押します。
                    </p>
                  </div>
                  <div className="flex items-center gap-2">
                    {fitNeutralDone && <span className="text-emerald-600">記録済（揺れ {fitNeutralDone.spread_mm} mm）</span>}
                    <Button size="sm" variant="outline" disabled={Boolean(busyKey)}
                      onClick={() => void captureSample("fit", "neutral", 0, primarySide)}>
                      {busyKey === `fit-neutral-${primarySide}-0` ? "取得中…" : fitNeutralDone ? "撮り直す" : "ニュートラル姿勢を記録（1回目）"}
                    </Button>
                  </div>
                </div>
                <div className="flex flex-wrap items-center justify-between gap-2 rounded border px-3 py-2 text-xs">
                  <div>
                    <strong>2. 確認用のニュートラル姿勢（独立検証）</strong>
                    <p className="text-muted-foreground">
                      2 回目だけ手動で記録・撮り直す場合はこちらを押します。
                    </p>
                  </div>
                  <div className="flex items-center gap-2">
                    {valNeutralDone && <span className="text-emerald-600">記録済（揺れ {valNeutralDone.spread_mm} mm）</span>}
                    <Button size="sm" variant="outline" disabled={Boolean(busyKey)}
                      onClick={() => void captureSample("validation", "neutral", 0, primarySide)}>
                      {busyKey === `validation-neutral-${primarySide}-0` ? "取得中…" : valNeutralDone ? "撮り直す" : "確認用に記録（2回目）"}
                    </Button>
                  </div>
                </div>
              </div>
            </div>
          ) : <>
          <div className="space-y-2 rounded-lg border p-3">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <h4 className="text-sm font-medium">1. 机の推定基準点タッチ（{session.samples.fit_position.length}/{fitPoints.length}）</h4>
              {sessionSides.length > 1 && (
                <label className="flex items-center gap-1.5 text-xs">タッチする手
                  <select className={inputCls + " py-0.5 text-xs"} value={touchSide}
                    onChange={e => setTouchSide(e.target.value as Side)}>
                    <option value="right">右手</option>
                    <option value="left">左手</option>
                  </select>
                </label>
              )}
            </div>
            <p className="text-xs text-muted-foreground">
              {touchSide === "right" ? "右手" : "左手"}の固定指先端を机の各目印に垂直（または自然な角度）で当てて 0.5 秒静止し、ボタンを押します。
            </p>
            <div className="space-y-1.5">
              {fitPoints.map((pt, i) => {
                const done = findPosSample("fit_position", i);
                const key = `fit-position-${touchSide}-${i}`;
                return (
                  <div key={`fit-pos-${i}`} className="flex flex-wrap items-center justify-between gap-2 rounded border px-2.5 py-1.5 text-xs">
                    <span>{fitPointHints[i] ?? `推定点 ${i + 1}`}: Base XYZ <code>({pt.join(", ")}) m</code></span>
                    <div className="flex items-center gap-2">
                      {done && <span className="text-emerald-600">記録済（揺れ {done.spread_mm} mm）</span>}
                      <Button size="sm" variant={done ? "outline" : "default"} disabled={Boolean(busyKey)}
                        onClick={() => void captureSample("fit", "position", i, touchSide, { robot_point_m: pt })}>
                        {busyKey === key ? "取得中…" : done ? "撮り直す" : "この点を記録"}
                      </Button>
                    </div>
                  </div>
                );
              })}
            </div>
          </div>

          <div className="space-y-2 rounded-lg border p-3">
            <h4 className="text-sm font-medium">2. グリッパーの向き合わせ（各腕 1姿勢以上で可 · 2姿勢推奨）</h4>
            <p className="text-xs text-muted-foreground">
              グリッパーを下の説明どおりの向きにそろえて 0.5 秒静止し、ボタンを押します（水平前向き・垂直下向きなど無理なく持てる向きを選んでください）。
            </p>
            {sessionSides.map(s => {
              const sideLabel = s === "right" ? "右手" : "左手";
              const multi = sessionSides.length > 1;
              return (
                <div key={s} className="space-y-1.5 rounded border border-border/70 p-2">
                  {multi && <p className="text-xs font-medium">{sideLabel}の推定姿勢</p>}
                  {[0, 1].map(slot => {
                    const done = findOriSample("fit_orientation", s, slot);
                    const key = `fit-orientation-${s}-${slot}`;
                    const preset = tcpOrientationPresets[fitOriIdx[s][slot]] ?? tcpOrientationPresets[0];
                    return (
                      <div key={key} className="flex flex-wrap items-center justify-between gap-2 rounded border px-2.5 py-1.5 text-xs">
                        <select className={inputCls + " w-full flex-1 basis-56 text-xs"} value={fitOriIdx[s][slot]}
                          onChange={e => setFitOriIdx(old => ({
                            ...old,
                            [s]: slot === 0 ? [Number(e.target.value), old[s][1]] : [old[s][0], Number(e.target.value)],
                          }))}>
                          {tcpOrientationPresets.map((p, idx) => <option key={p.label} value={idx}>{p.label}</option>)}
                        </select>
                        <div className="flex shrink-0 items-center gap-2">
                          {done && <span className="text-emerald-600">記録済（揺れ {done.spread_mm} mm）</span>}
                          <Button size="sm" variant={done ? "outline" : "default"} disabled={Boolean(busyKey)}
                            onClick={() => void captureSample("fit", "orientation", slot, s, { axes: preset.axes, axis_frame: "tcp" })}>
                            {busyKey === key ? "取得中…" : done ? "撮り直す" : `${multi ? sideLabel + " " : ""}姿勢${slot + 1}を記録`}
                          </Button>
                        </div>
                      </div>
                    );
                  })}
                </div>
              );
            })}
          </div>

          <div className="space-y-2 rounded-lg border p-3">
            <h4 className="text-sm font-medium">
              3. 独立検証（基準点 {session.samples.validation_position.length}/{valPoints.length} · 姿勢 各腕1）
            </h4>
            <p className="text-xs text-muted-foreground">
              推定に使っていない残り 2 点と検証用の 1 姿勢（各腕）を独立チェック用に記録します。
            </p>
            <div className="space-y-1.5">
              {valPoints.map((pt, i) => {
                const done = findPosSample("validation_position", i);
                const key = `validation-position-${touchSide}-${i}`;
                return (
                  <div key={`val-pos-${i}`} className="flex flex-wrap items-center justify-between gap-2 rounded border px-2.5 py-1.5 text-xs">
                    <span>{valPointHints[i] ?? `検証点 ${i + 1}`}: Base XYZ <code>({pt.join(", ")}) m</code></span>
                    <div className="flex items-center gap-2">
                      {done && <span className="text-emerald-600">記録済（揺れ {done.spread_mm} mm）</span>}
                      <Button size="sm" variant={done ? "outline" : "default"} disabled={Boolean(busyKey)}
                        onClick={() => void captureSample("validation", "position", i, touchSide, { robot_point_m: pt })}>
                        {busyKey === key ? "取得中…" : done ? "撮り直す" : "この点を記録"}
                      </Button>
                    </div>
                  </div>
                );
              })}
              {sessionSides.map(s => {
                const sideLabel = s === "right" ? "右手" : "左手";
                const multi = sessionSides.length > 1;
                const done = findOriSample("validation_orientation", s, 0);
                const key = `validation-orientation-${s}-0`;
                const preset = tcpOrientationPresets[valOriIdx[s]] ?? tcpOrientationPresets[0];
                return (
                  <div key={key} className="flex flex-wrap items-center justify-between gap-2 rounded border px-2.5 py-1.5 text-xs">
                    <select className={inputCls + " w-full flex-1 basis-56 text-xs"} value={valOriIdx[s]}
                      onChange={e => setValOriIdx(old => ({ ...old, [s]: Number(e.target.value) }))}>
                      {tcpOrientationPresets.map((p, idx) => <option key={p.label} value={idx}>{multi ? `${sideLabel} ` : ""}検証姿勢: {p.label}</option>)}
                    </select>
                    <div className="flex shrink-0 items-center gap-2">
                      {done && <span className="text-emerald-600">記録済（揺れ {done.spread_mm} mm）</span>}
                      <Button size="sm" variant={done ? "outline" : "default"} disabled={Boolean(busyKey)}
                        onClick={() => void captureSample("validation", "orientation", 0, s, { axes: preset.axes, axis_frame: "tcp" })}>
                        {busyKey === key ? "取得中…" : done ? "撮り直す" : `${multi ? sideLabel + " " : ""}検証姿勢を記録`}
                      </Button>
                    </div>
                  </div>
                );
              })}
            </div>
          </div>
          </>}

          <div className="flex flex-wrap items-end gap-3 rounded-lg border bg-muted/20 p-3">
            <label className="grid gap-1 text-xs">位置許容 [mm]
              <input className={inputCls + " w-24"} type="number" min={5} max={150} step={5} value={maxRegMm}
                onChange={e => setMaxRegMm(Number(e.target.value))} />
            </label>
            <label className="grid gap-1 text-xs">姿勢許容 [deg]
              <input className={inputCls + " w-24"} type="number" min={3} max={60} step={1} value={maxOriDeg}
                onChange={e => setMaxOriDeg(Number(e.target.value))} />
            </label>
            <Button disabled={!canFinish || Boolean(busyKey)} onClick={() => void finishSession()}>
              {busyKey === "finish" ? "計算・検証中…" : "校正 JSON を作成"}
            </Button>
          </div>
        </div>
      )}
    </div>
  );
}
