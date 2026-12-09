import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  CartesianGrid,
  Legend,
  Line,
  LineChart,
  ReferenceLine,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from "recharts";
import { Button } from "@/components/ui/button";
import UrdfViewer from "@/components/UrdfViewer";

type Api = <T,>(path: string, body?: unknown) => Promise<T>;

export type IKStats = { rmse?: number; p95?: number; max?: number };
export type CompareArmMetrics = {
  position_error_m?: IKStats;
  orientation_error_deg?: IKStats;
  upper_arm_direction_error_deg?: IKStats;
  success_rate?: number;
  ik_success_rate?: number;
  stats?: Record<string, IKStats>;
  velocity_deg_s?: IKStats;
  acceleration_deg_s2?: IKStats;
  jerk_deg_s3?: IKStats;
};
export type CompareModeMetrics = {
  arms?: Record<string, CompareArmMetrics>;
  left?: CompareArmMetrics;
  right?: CompareArmMetrics;
  collision_rate?: number;
  ik_time_ms?: IKStats;
  blocking_frames?: number;
};
export type CompareJobResult = {
  attempt?: number;
  plot?: string;
  compare_view_file?: string;
  metrics?: Record<string, CompareModeMetrics>;
};

type CompareSideSeries = {
  tcp_pos_err_mm: (number | null)[];
  tcp_ori_err_deg: (number | null)[];
  upper_arm_err_deg: (number | null)[];
  max_joint_vel_deg_s: (number | null)[];
};

type CompareModeTrace = {
  blocking_frames: number[];
  collision_counts: number[];
  joints_deg: number[][];
  series: Record<string, CompareSideSeries>;
};

type CompareViewPayload = {
  attempt: number;
  fps: number;
  time_s: number[];
  active_sides: string[];
  video: { video_id: string; fps: number; frames: number } | null;
  modes: Record<string, CompareModeTrace>;
};

const RIGHT = ["joint0_R", "joint1_R", "joint2_R", "joint3_R", "joint4_R", "joint5_R", "joint6_R", "joint7_R"];
const LEFT = ["joint0_L", "joint1_L", "joint2_L", "joint3_L", "joint4_L", "joint5_L", "joint6_L", "joint7_L"];
const JOINTS = [...RIGHT, ...LEFT];
const MODE_COLORS = ["#38bdf8", "#a3e635", "#fb923c", "#f472b6", "#c084fc", "#fde047", "#2dd4bf"];
const PREFERRED_SIM_MODES = ["trajectory-opt", "temporal-7dof", "hand-6dof-upper-arm", "collision-aware", "hand-6dof"];
const MAX_SIM_PANES = 3;

const CHART_METRICS = [
  { id: "tcp_pos_err_mm", label: "TCP 位置誤差 (mm)" },
  { id: "tcp_ori_err_deg", label: "TCP 姿勢誤差 (deg)" },
  { id: "upper_arm_err_deg", label: "上腕姿勢誤差 (deg)" },
  { id: "max_joint_vel_deg_s", label: "関節角速度ピーク (°/s)" },
  { id: "collision_counts", label: "モデル接触数 (回/frame)" },
] as const;

type ChartMetricId = (typeof CHART_METRICS)[number]["id"];

function toRecordedFrame(degrees: number[] | undefined) {
  if (!degrees || degrees.length < JOINTS.length) return undefined;
  return {
    joints: Object.fromEntries(JOINTS.map((joint, idx) => [joint, (degrees[idx] * Math.PI) / 180])),
    motor_positions: {},
  };
}

export type RankedIkMode = {
  mode: string;
  rank: number;
  allPass: boolean;
  blockingFrames: number;
  collisionRate: number;
  validPosRmseMm: number | null;
  validOriRmseDeg: number | null;
  validVelP95: number | null;
  fullPosRmseMm: number | null;
  jerkP95: number | null;
  score: number;
  reasons: string[];
};

const SOLVER_PREFERENCE = [
  "trajectory-opt",
  "temporal-7dof",
  "hand-6dof",
  "hand-6dof-upper-arm",
  "collision-aware",
  "position-only",
  "default",
];

function meanFinite(values: (number | null | undefined)[]): number | null {
  const nums = values.filter((v): v is number => typeof v === "number" && Number.isFinite(v));
  if (!nums.length) return null;
  return nums.reduce((acc, v) => acc + v, 0) / nums.length;
}

function p95Finite(values: (number | null | undefined)[]): number | null {
  const nums = values
    .filter((v): v is number => typeof v === "number" && Number.isFinite(v))
    .sort((a, b) => a - b);
  if (!nums.length) return null;
  const idx = Math.min(nums.length - 1, Math.max(0, Math.ceil(nums.length * 0.95) - 1));
  return nums[idx];
}

function rankCompareModes(
  metrics: Record<string, CompareModeMetrics> | undefined,
  view: CompareViewPayload | null,
): RankedIkMode[] {
  const modeNames = Array.from(
    new Set([...Object.keys(metrics ?? {}), ...Object.keys(view?.modes ?? {})]),
  );
  if (!modeNames.length) return [];

  const totalFrames = view?.time_s.length ?? 0;
  const scored = modeNames.map(mode => {
    const m = metrics?.[mode];
    const trace = view?.modes[mode];
    const blockingSet = new Set(trace?.blocking_frames ?? []);
    const blockingFrames =
      m?.blocking_frames ??
      trace?.blocking_frames.length ??
      0;
    const collisionRate =
      m?.collision_rate ??
      (trace && trace.collision_counts.length
        ? trace.collision_counts.filter(c => c > 0).length / trace.collision_counts.length
        : 0);

    const armList = (["left", "right"] as const)
      .map(s => m?.arms?.[s] ?? m?.[s])
      .filter((a): a is CompareArmMetrics => Boolean(a));

    const fullPosRmseMm = meanFinite(
      armList.map(a =>
        a.position_error_m?.rmse != null
          ? a.position_error_m.rmse * 1000
          : a.stats?.tcp_position_error_mm?.rmse,
      ),
    );
    const fullOriRmseDeg = meanFinite(
      armList.map(a => a.orientation_error_deg?.rmse ?? a.stats?.tcp_orientation_error_deg?.rmse),
    );
    const fullVelP95 = meanFinite(
      armList.map(a => a.velocity_deg_s?.p95 ?? a.stats?.joint_speed_abs_deg_s?.p95),
    );
    const jerkP95 = meanFinite(armList.map(a => a.jerk_deg_s3?.p95));

    let validPosRmseMm: number | null = null;
    let validOriRmseDeg: number | null = null;
    let validVelP95: number | null = null;
    if (trace && totalFrames > 0) {
      const validIndices: number[] = [];
      for (let i = 0; i < totalFrames; i += 1) {
        if (!blockingSet.has(i)) validIndices.push(i);
      }
      if (validIndices.length > 0) {
        const seriesList = Object.values(trace.series ?? {});
        validPosRmseMm = meanFinite(
          seriesList.flatMap(ser => validIndices.map(idx => ser.tcp_pos_err_mm[idx])),
        );
        validOriRmseDeg = meanFinite(
          seriesList.flatMap(ser => validIndices.map(idx => ser.tcp_ori_err_deg[idx])),
        );
        validVelP95 = meanFinite(
          seriesList.map(ser => p95Finite(validIndices.map(idx => ser.max_joint_vel_deg_s[idx]))),
        );
      }
    }

    const allPass = blockingFrames === 0;
    const effectiveTotal = Math.max(totalFrames, blockingFrames, 1);
    const blockingRatio = trace ? blockingFrames / effectiveTotal : allPass ? 0 : 0.25 + Math.min(0.75, blockingFrames / 1000);
    const effectivePos = validPosRmseMm ?? fullPosRmseMm ?? 30;
    const effectiveOri = validOriRmseDeg ?? fullOriRmseDeg ?? 10;
    const effectiveVel = validVelP95 ?? fullVelP95 ?? 120;
    const prefIndex = SOLVER_PREFERENCE.indexOf(mode);
    const tieBreak = prefIndex >= 0 ? prefIndex * 0.05 : 1;
    const score =
      (allPass ? 0 : 10000) +
      collisionRate * 5000 +
      blockingRatio * 800 +
      effectivePos * 1.5 +
      effectiveOri * 1.0 +
      effectiveVel * 0.15 +
      (jerkP95 ?? 80000) * 0.0004 +
      tieBreak;

    const reasons: string[] = [];
    reasons.push(allPass ? "全フレームIK合格 (0F NG)" : `要カット NG ${blockingFrames}F`);
    reasons.push(collisionRate === 0 ? "衝突 0%" : `接触 ${(collisionRate * 100).toFixed(1)}%`);
    if (validPosRmseMm != null) {
      reasons.push(`有効TCP誤差 ${validPosRmseMm.toFixed(2)} mm`);
    } else if (fullPosRmseMm != null) {
      reasons.push(`TCP RMSE ${fullPosRmseMm.toFixed(1)} mm`);
    }
    if (validVelP95 != null) {
      reasons.push(`速度P95 ${validVelP95.toFixed(0)}°/s`);
    } else if (jerkP95 != null) {
      reasons.push(`Jerk P95 ${(jerkP95 / 1000).toFixed(1)}k`);
    }

    return {
      mode,
      rank: 0,
      allPass,
      blockingFrames,
      collisionRate,
      validPosRmseMm,
      validOriRmseDeg,
      validVelP95,
      fullPosRmseMm,
      jerkP95,
      score,
      reasons,
    };
  });

  scored.sort((a, b) => a.score - b.score);
  return scored.map((item, idx) => ({ ...item, rank: idx + 1 }));
}

function blockingRangesFromIndices(indices: number[]): [number, number][] {
  if (!indices.length) return [];
  const ranges: [number, number][] = [];
  let start = indices[0];
  let prev = indices[0];
  for (let i = 1; i < indices.length; i += 1) {
    const idx = indices[i];
    if (idx <= prev + 1) {
      prev = idx;
    } else {
      ranges.push([start, prev]);
      start = idx;
      prev = idx;
    }
  }
  ranges.push([start, prev]);
  return ranges;
}

export default function IkCompareViewer({
  api,
  baseUrl,
  sessionId,
  artifactBase,
  compareViewPath,
  comparison,
  selectedIkMode,
  episodeLabel,
  onAdoptMode,
  onOpenEditor,
}: {
  api: Api;
  baseUrl: string;
  sessionId: string;
  artifactBase: string;
  compareViewPath?: string;
  comparison: CompareJobResult;
  selectedIkMode: string;
  episodeLabel?: string;
  onAdoptMode: (mode: string) => void;
  onOpenEditor?: (attempt: number, mode: string) => void;
}) {
  const [view, setView] = useState<CompareViewPayload | null>(null);
  const [loadError, setLoadError] = useState("");
  const [simModes, setSimModes] = useState<string[]>([]);
  const [frame, setFrame] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  const [metric, setMetric] = useState<ChartMetricId>("tcp_pos_err_mm");
  const [side, setSide] = useState("right");
  const videoRef = useRef<HTMLVideoElement | null>(null);

  const rankedModes = useMemo(
    () => rankCompareModes(comparison.metrics, view),
    [comparison.metrics, view],
  );
  const rankMap = useMemo(
    () => Object.fromEntries(rankedModes.map(item => [item.mode, item])),
    [rankedModes],
  );
  const bestMode = rankedModes[0] ?? null;

  useEffect(() => {
    if (!compareViewPath) {
      setView(null);
      return;
    }
    let cancelled = false;
    setLoadError("");
    void api<CompareViewPayload>(compareViewPath)
      .then(data => {
        if (cancelled) return;
        setView(data);
        setFrame(0);
        setPlaying(false);
        const ranked = rankCompareModes(comparison.metrics, data).map(r => r.mode);
        const available = Object.keys(data.modes ?? {});
        const topPick = ranked.filter(m => available.includes(m));
        const fallback = available.filter(m => !topPick.includes(m));
        setSimModes([...topPick, ...fallback].slice(0, 2));
        if (data.active_sides?.length && !data.active_sides.includes(side)) {
          setSide(data.active_sides[0]);
        }
      })
      .catch(err => {
        if (!cancelled) setLoadError(err instanceof Error ? err.message : String(err));
      });
    return () => {
      cancelled = true;
    };
  }, [api, compareViewPath]); // eslint-disable-line react-hooks/exhaustive-deps

  const allModeNames = useMemo(
    () => (view ? Object.keys(view.modes) : Object.keys(comparison.metrics ?? {})),
    [view, comparison.metrics],
  );
  const modeColors = useMemo(
    () => Object.fromEntries(allModeNames.map((name, idx) => [name, MODE_COLORS[idx % MODE_COLORS.length]])),
    [allModeNames],
  );
  const totalFrames = view?.time_s.length ?? 0;
  const fps = view?.fps ?? 30;
  const currentTime = view?.time_s[frame] ?? frame / Math.max(fps, 1);

  const seekToFrame = useCallback(
    (nextFrame: number) => {
      if (totalFrames <= 0) return;
      const clamped = Math.max(0, Math.min(totalFrames - 1, nextFrame));
      setFrame(clamped);
      const video = videoRef.current;
      if (video && view) {
        const targetTime = view.time_s[clamped] ?? clamped / Math.max(fps, 1);
        if (Math.abs(video.currentTime - targetTime) > 0.015) {
          video.currentTime = targetTime;
        }
      }
    },
    [fps, totalFrames, view],
  );

  // Playback loop works with camera video OR standalone SIM-only recordings.
  useEffect(() => {
    if (!playing || totalFrames <= 1) return;
    const video = videoRef.current;
    if (video && view?.video) {
      let raf = 0;
      const tick = () => {
        if (video.paused || video.ended) {
          setPlaying(false);
          return;
        }
        const approx = Math.round(video.currentTime * fps);
        setFrame(Math.max(0, Math.min(totalFrames - 1, approx)));
        raf = window.requestAnimationFrame(tick);
      };
      raf = window.requestAnimationFrame(tick);
      return () => window.cancelAnimationFrame(raf);
    }
    const timer = window.setInterval(() => {
      setFrame(prev => {
        if (prev >= totalFrames - 1) {
          setPlaying(false);
          return prev;
        }
        return prev + 1;
      });
    }, Math.max(15, Math.round(1000 / Math.max(fps * speed, 1))));
    return () => window.clearInterval(timer);
  }, [fps, playing, speed, totalFrames, view?.video]);

  function togglePlay() {
    const video = videoRef.current;
    if (video && view?.video) {
      if (video.paused || video.ended) {
        video.playbackRate = speed;
        void video.play().then(() => setPlaying(true)).catch(() => {});
      } else {
        video.pause();
        setPlaying(false);
      }
      return;
    }
    if (frame >= totalFrames - 1) setFrame(0);
    setPlaying(prev => !prev);
  }

  function toggleSimMode(mode: string) {
    setSimModes(prev => {
      if (prev.includes(mode)) {
        return prev.length > 1 ? prev.filter(item => item !== mode) : prev;
      }
      const next = [...prev, mode];
      return next.length > MAX_SIM_PANES ? next.slice(next.length - MAX_SIM_PANES) : next;
    });
  }

  const chartData = useMemo(() => {
    if (!view || !view.time_s.length) return [];
    return view.time_s.map((t, idx) => {
      const row: Record<string, number | null> = { time: t, frame: idx };
      for (const mode of allModeNames) {
        const trace = view.modes[mode];
        if (!trace) continue;
        if (metric === "collision_counts") {
          row[mode] = trace.collision_counts[idx] ?? null;
        } else {
          const sideSeries = trace.series[side] ?? Object.values(trace.series)[0];
          row[mode] = sideSeries?.[metric]?.[idx] ?? null;
        }
      }
      return row;
    });
  }, [allModeNames, metric, side, view]);

  if (!comparison.metrics && !view) return null;

  const attempt = comparison.attempt ?? view?.attempt ?? 0;
  const videoUrl =
    view?.video != null
      ? `${baseUrl}/mocopi-recording/sessions/${sessionId}/attempt/${attempt}/playback/${view.video.video_id}.mp4`
      : null;
  const formatNum = (x?: number | null) => (x == null ? "—" : x.toFixed(2));
  const summaryCols = [
    "順位",
    "採用",
    "IK 手法",
    "Arm",
    "NG (frames)",
    "有効TCP (mm)",
    "全体TCP RMSE (mm)",
    "姿勢 RMSE (°)",
    "上腕 RMSE (°)",
    "IK成功率 (%)",
    "接触 (%)",
    "速度 P95 (°/s)",
    "Jerk P95 (°/s³)",
  ];

  return (
    <div className="my-3 space-y-4 rounded-xl border border-sky-500/40 bg-card/90 p-4">
      <div className="flex flex-wrap items-center justify-between gap-2 border-b pb-3">
        <div>
          <h3 className="text-base font-semibold">
            各 IK 手法の並列比較（3D SIM ＋ 時系列グラフ） · {episodeLabel ?? `Take ${attempt + 1}`}
          </h3>
          <p className="text-xs text-muted-foreground">
            同じ再生位置で動き・エラー・速度を比較し、必要に応じて動画カット編集で修正したあと採用ボタンを押してください。
          </p>
        </div>
        {onOpenEditor && (
          <Button
            type="button"
            size="sm"
            variant="outline"
            onClick={() => onOpenEditor(attempt, bestMode?.mode ?? simModes[0] ?? selectedIkMode)}
          >
            このテイクを動画編集（カット/保存）で修正
          </Button>
        )}
      </div>

      {bestMode && (
        <div className="space-y-2 rounded-lg border border-emerald-500/50 bg-emerald-500/10 p-3 text-xs">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <div className="space-y-1">
              <p className="text-sm font-semibold text-emerald-300">
                🏆 ベスト手法（おすすめ）: {bestMode.mode}
              </p>
              <div className="flex flex-wrap gap-1.5">
                {bestMode.reasons.map(reason => (
                  <span
                    key={reason}
                    className="rounded-full border border-emerald-400/40 bg-emerald-950/50 px-2 py-0.5 text-[11px] text-emerald-100"
                  >
                    {reason}
                  </span>
                ))}
              </div>
            </div>
            <Button
              type="button"
              size="sm"
              onClick={() => onAdoptMode(bestMode.mode)}
            >
              ベスト ({bestMode.mode}) を採用して出力へ
            </Button>
          </div>
          {!bestMode.allPass && (
            <div className="flex flex-wrap items-center justify-between gap-2 rounded border border-amber-500/40 bg-amber-500/10 px-2.5 py-2 text-amber-200">
              <span>
                どの手法にも可動域外フレーム（{bestMode.blockingFrames}F）が残っています。タイムラインの黄色バー付近を「動画編集（カット/保存）」で自動削除すると全フレーム合格にできます。
              </span>
              {onOpenEditor && (
                <Button
                  type="button"
                  size="sm"
                  variant="secondary"
                  className="h-7 shrink-0 text-xs"
                  onClick={() => onOpenEditor(attempt, bestMode.mode)}
                >
                  動画編集でエラー区間をカット
                </Button>
              )}
            </div>
          )}
        </div>
      )}

      {loadError && (
        <p role="alert" className="rounded border border-amber-500/40 bg-amber-500/10 p-2 text-xs text-amber-200">
          3D 比較データ読み込み注意: {loadError}
        </p>
      )}

      {view && totalFrames > 0 && (
        <>
          {/* Mode selector pills for simultaneous 3D SIM panes */}
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <span className="font-medium text-muted-foreground">
              3D SIM に並べる手法（最大 {MAX_SIM_PANES} つ同時表示）:
            </span>
            {allModeNames.map(mode => {
              const active = simModes.includes(mode);
              const trace = view.modes[mode];
              const ngCount = trace?.blocking_frames.length ?? 0;
              return (
                <button
                  key={mode}
                  type="button"
                  onClick={() => toggleSimMode(mode)}
                  className={`inline-flex items-center gap-1.5 rounded-full border px-2.5 py-1 transition-colors ${
                    active
                      ? "border-sky-400 bg-sky-500/20 text-foreground"
                      : "border-border bg-muted/30 text-muted-foreground hover:text-foreground"
                  }`}
                >
                  <span className="h-2 w-2 rounded-full" style={{ backgroundColor: modeColors[mode] }} />
                  <span className="font-medium">{mode}</span>
                  <span className={ngCount === 0 ? "text-emerald-400" : "text-amber-300"}>
                    {ngCount === 0 ? "OK" : `NG ${ngCount}F`}
                  </span>
                </button>
              );
            })}
          </div>

          {/* Synchronized Transport Controls */}
          <div className="space-y-2 rounded-lg border bg-muted/20 p-2.5">
            <div className="flex flex-wrap items-center gap-2">
              <Button type="button" size="sm" onClick={togglePlay}>
                {playing ? "一時停止" : "同時再生"}
              </Button>
              <Button type="button" size="sm" variant="outline" onClick={() => seekToFrame(frame - 1)}>
                -1F
              </Button>
              <Button type="button" size="sm" variant="outline" onClick={() => seekToFrame(frame + 1)}>
                +1F
              </Button>
              <label className="flex items-center gap-1 text-xs">
                速度
                <select
                  className="rounded border bg-background px-1.5 py-0.5"
                  value={speed}
                  onChange={e => {
                    const next = Number(e.target.value);
                    setSpeed(next);
                    if (videoRef.current) videoRef.current.playbackRate = next;
                  }}
                >
                  <option value={0.5}>0.5×</option>
                  <option value={1}>1×</option>
                  <option value={1.5}>1.5×</option>
                </select>
              </label>
              <input
                aria-label="比較タイムライン位置"
                type="range"
                min={0}
                max={Math.max(0, totalFrames - 1)}
                value={frame}
                onChange={e => seekToFrame(Number(e.target.value))}
                className="min-w-[160px] flex-1 accent-sky-400"
              />
              <span className="font-mono text-xs tabular-nums">
                {currentTime.toFixed(2)}s ({frame + 1} / {totalFrames}F)
              </span>
            </div>

            {/* Per-solver blocking timeline strips for quick spot-checks */}
            <div className="space-y-1 text-[11px]">
              {allModeNames.map(mode => {
                const trace = view.modes[mode];
                if (!trace || !trace.blocking_frames.length) return null;
                const spans = blockingRangesFromIndices(trace.blocking_frames);
                return (
                  <div key={`strip-${mode}`} className="flex items-center gap-2">
                    <span className="w-36 truncate text-muted-foreground">{mode} NG区間:</span>
                    <div className="relative h-2.5 flex-1 rounded bg-muted/50">
                      {spans.map(([sIdx, eIdx], idx) => {
                        const left = (sIdx / Math.max(totalFrames - 1, 1)) * 100;
                        const width = Math.max(1.2, ((eIdx - sIdx + 1) / Math.max(totalFrames, 1)) * 100);
                        return (
                          <button
                            key={idx}
                            type="button"
                            onClick={() => seekToFrame(sIdx)}
                            title={`${mode}: frame ${sIdx + 1}–${eIdx + 1} (クリックで移動)`}
                            style={{ left: `${left}%`, width: `${width}%` }}
                            className="absolute inset-y-0 rounded bg-amber-400/90 hover:bg-amber-300"
                          />
                        );
                      })}
                    </div>
                  </div>
                );
              })}
            </div>
          </div>

          {/* Video + Side-by-Side 3D SIM Grid */}
          <div className="grid gap-3 md:grid-cols-2 xl:grid-cols-3">
            {videoUrl && (
              <div className="flex flex-col space-y-2 rounded-lg border bg-background/60 p-2.5">
                <div className="flex items-center justify-between text-xs">
                  <span className="font-semibold">実カメラ映像（正解リファレンス）</span>
                  <span className="font-mono text-muted-foreground">{currentTime.toFixed(2)}s</span>
                </div>
                <video
                  key={videoUrl}
                  ref={videoRef}
                  src={videoUrl}
                  muted
                  playsInline
                  controls
                  className="h-64 w-full rounded bg-black object-contain"
                  onSeeked={e => {
                    const approx = Math.round(e.currentTarget.currentTime * fps);
                    setFrame(Math.max(0, Math.min(totalFrames - 1, approx)));
                  }}
                />
              </div>
            )}

            {simModes.map(mode => {
              const trace = view.modes[mode];
              if (!trace) return null;
              const isBlocking = trace.blocking_frames.includes(frame);
              const contactCount = trace.collision_counts[frame] ?? 0;
              const sideStats = trace.series[side] ?? Object.values(trace.series)[0];
              const posErr = sideStats?.tcp_pos_err_mm[frame];
              const oriErr = sideStats?.tcp_ori_err_deg[frame];
              const vel = sideStats?.max_joint_vel_deg_s[frame];
              const adopted = selectedIkMode === mode;
              return (
                <div
                  key={`sim-${mode}`}
                  className={`flex flex-col space-y-2 rounded-lg border p-2.5 ${
                    isBlocking
                      ? "border-amber-500 bg-amber-500/5"
                      : adopted
                        ? "border-emerald-500/70 bg-emerald-500/5"
                        : "bg-background/60"
                  }`}
                >
                  <div className="flex flex-wrap items-center justify-between gap-1 text-xs">
                    <span className="inline-flex items-center gap-1.5 font-semibold">
                      <span className="h-2.5 w-2.5 rounded-full" style={{ backgroundColor: modeColors[mode] }} />
                      {mode}
                    </span>
                    <div className="flex items-center gap-1.5">
                      <span
                        className={`rounded px-1.5 py-0.5 text-[10px] font-medium ${
                          trace.blocking_frames.length === 0
                            ? "bg-emerald-500/20 text-emerald-300"
                            : "bg-amber-500/20 text-amber-300"
                        }`}
                      >
                        {trace.blocking_frames.length === 0
                          ? "全フレーム合格"
                          : `NG ${trace.blocking_frames.length}F`}
                      </span>
                      {isBlocking && (
                        <span className="rounded bg-rose-500/25 px-1.5 py-0.5 text-[10px] text-rose-200">
                          現在Fエラー
                        </span>
                      )}
                    </div>
                  </div>

                  <div className="h-64 overflow-hidden rounded border bg-muted/40">
                    <UrdfViewer
                      pinBundledModel
                      robotModel="dual_scorpion"
                      recordedFrame={toRecordedFrame(trace.joints_deg[frame])}
                    />
                  </div>

                  <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] tabular-nums text-muted-foreground">
                    <span>
                      TCP {posErr != null ? `${posErr.toFixed(1)}mm` : "—"} · 姿勢{" "}
                      {oriErr != null ? `${oriErr.toFixed(1)}°` : "—"} · 速度{" "}
                      {vel != null ? `${vel.toFixed(0)}°/s` : "—"} · 接触 {contactCount}
                    </span>
                    <Button
                      type="button"
                      size="sm"
                      variant={adopted ? "secondary" : "default"}
                      className="h-7 px-2.5 text-xs"
                      onClick={() => onAdoptMode(mode)}
                    >
                      {adopted ? "出力対象に選択中" : `この手法 (${mode}) を採用`}
                    </Button>
                  </div>
                </div>
              );
            })}
          </div>

          {/* Interactive Time-Series Chart */}
          <div className="space-y-2 rounded-lg border bg-background/50 p-3">
            <div className="flex flex-wrap items-center justify-between gap-2 text-xs">
              <div className="flex flex-wrap items-center gap-3">
                <label className="flex items-center gap-1.5">
                  <span className="font-medium">比較グラフ指標:</span>
                  <select
                    className="rounded border bg-background px-2 py-1"
                    value={metric}
                    onChange={e => setMetric(e.target.value as ChartMetricId)}
                  >
                    {CHART_METRICS.map(item => (
                      <option key={item.id} value={item.id}>
                        {item.label}
                      </option>
                    ))}
                  </select>
                </label>
                {view.active_sides.length > 1 && metric !== "collision_counts" && (
                  <label className="flex items-center gap-1.5">
                    <span className="font-medium">アーム:</span>
                    <select
                      className="rounded border bg-background px-2 py-1"
                      value={side}
                      onChange={e => setSide(e.target.value)}
                    >
                      {view.active_sides.map(s => (
                        <option key={s} value={s}>
                          {s === "right" ? "右 (right)" : "左 (left)"}
                        </option>
                      ))}
                    </select>
                  </label>
                )}
              </div>
              <span className="text-muted-foreground">グラフ上をクリックするとその時刻の SIM・動画にジャンプします</span>
            </div>

            <div className="h-56 min-w-0">
              <ResponsiveContainer width="100%" height="100%">
                <LineChart
                  data={chartData}
                  onClick={state => {
                    const idx = state?.activeTooltipIndex;
                    if (typeof idx === "number") seekToFrame(idx);
                  }}
                >
                  <CartesianGrid strokeDasharray="3 3" opacity={0.25} />
                  <XAxis dataKey="time" type="number" domain={["dataMin", "dataMax"]} unit="s" tick={{ fontSize: 11 }} />
                  <YAxis tick={{ fontSize: 11 }} />
                  <Tooltip />
                  <Legend wrapperStyle={{ fontSize: 11 }} />
                  <ReferenceLine x={currentTime} stroke="#ffffff" strokeDasharray="3 3" />
                  {allModeNames.map(mode => (
                    <Line
                      key={`line-${mode}`}
                      type="monotone"
                      dataKey={mode}
                      name={mode}
                      stroke={modeColors[mode]}
                      dot={false}
                      strokeWidth={selectedIkMode === mode ? 2.5 : 1.5}
                      isAnimationActive={false}
                    />
                  ))}
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        </>
      )}

      {/* Quantitative Summary Table + One-click Adopt */}
      {comparison.metrics && (
        <div className="overflow-x-auto">
          <table className="w-full border-collapse text-left text-xs tabular-nums">
            <caption className="pb-2 text-left font-medium">
              IK 定量比較サマリ · テイク {attempt + 1}
            </caption>
            <thead>
              <tr>
                {summaryCols.map(column => (
                  <th key={column} scope="col" className="border-b p-2">
                    {column}
                  </th>
                ))}
              </tr>
            </thead>
            <tbody>
              {rankedModes.flatMap(ranked => {
                const mode = ranked.mode;
                const values = comparison.metrics?.[mode];
                if (!values) return [];
                const visibleSides = (["left", "right"] as const).filter(s => Boolean(values.arms?.[s] ?? values[s]));
                return visibleSides.map((armSide, visibleIdx) => {
                  const arm = (values.arms?.[armSide] ?? values[armSide])!;
                  const position = (key: keyof IKStats) =>
                    arm.position_error_m?.[key] != null
                      ? arm.position_error_m[key]! * 1000
                      : arm.stats?.tcp_position_error_mm?.[key];
                  const rate = arm.success_rate ?? arm.ik_success_rate;
                  const adopted = selectedIkMode === mode;
                  const blocking = values.blocking_frames ?? view?.modes[mode]?.blocking_frames.length;
                  const isBest = ranked.rank === 1;
                  return (
                    <tr
                      key={mode + armSide}
                      className={`border-b ${
                        adopted
                          ? "bg-emerald-500/15"
                          : isBest
                            ? "bg-emerald-500/5"
                            : ""
                      }`}
                    >
                      <td className="whitespace-nowrap p-2 font-semibold">
                        {visibleIdx === 0
                          ? isBest
                            ? "🥇 1位 (ベスト)"
                            : `${ranked.rank}位`
                          : ""}
                      </td>
                      <td className="p-2">
                        {visibleIdx === 0 && (
                          <Button
                            type="button"
                            size="sm"
                            variant={adopted ? "secondary" : isBest ? "default" : "outline"}
                            className="h-6 px-2 text-[11px]"
                            onClick={() => onAdoptMode(mode)}
                          >
                            {adopted ? "選択中" : "採用"}
                          </Button>
                        )}
                      </td>
                      <th scope="row" className="whitespace-nowrap p-2 font-medium">
                        {mode}
                      </th>
                      <td className="p-2">{armSide}</td>
                      <td className={`p-2 ${blocking === 0 ? "text-emerald-400" : "text-amber-300"}`}>
                        {blocking == null ? "—" : blocking}
                      </td>
                      <td className="p-2">
                        {visibleIdx === 0 ? formatNum(rankMap[mode]?.validPosRmseMm) : ""}
                      </td>
                      {[
                        position("rmse"),
                        arm.orientation_error_deg?.rmse ?? arm.stats?.tcp_orientation_error_deg?.rmse,
                        arm.upper_arm_direction_error_deg?.rmse ?? arm.stats?.upper_arm_orientation_error_deg?.rmse,
                        rate == null ? null : rate * 100,
                        values.collision_rate == null ? null : values.collision_rate * 100,
                        arm.velocity_deg_s?.p95 ?? arm.stats?.joint_speed_abs_deg_s?.p95,
                        arm.jerk_deg_s3?.p95,
                      ].map((value, idx) => (
                        <td key={idx} className="p-2">
                          {formatNum(value)}
                        </td>
                      ))}
                    </tr>
                  );
                });
              })}
            </tbody>
          </table>
          {comparison.plot && (
            <details className="mt-2">
              <summary className="cursor-pointer text-xs text-muted-foreground">静的サマリグラフ (PNG) を表示</summary>
              <img
                className="mt-2 max-h-96 max-w-full rounded border"
                alt="IK 比較グラフ"
                src={artifactBase + comparison.plot}
              />
            </details>
          )}
        </div>
      )}
    </div>
  );
}
