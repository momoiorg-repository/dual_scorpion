import { lazy, Suspense, useEffect, useMemo, useRef, useState } from "react";
import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import { Button } from "@/components/ui/button";
import type { StudioApi } from "./OpticalCalibrationControls";

const UrdfViewer = lazy(() => import("@/components/UrdfViewer"));
const colors = ["#38bdf8", "#fb923c", "#a3e635", "#f472b6", "#c084fc", "#fde047", "#2dd4bf", "#f87171"];
const STAGES = ["X", "Y", "Z", "Horizontal", "Path length", "Orientation"];
const JOINTS = ["joint_deg", "velocity", "acceleration", "jerk"];
const METRICS = [
  ...STAGES.map(name => [name, `${name} (${name === "Orientation" ? "deg" : "mm"})`]),
  ["joint_deg", "関節位置 (deg)"], ["velocity", "関節速度 (deg/s)"], ["acceleration", "関節加速度 (deg/s²)"],
  ["jerk", "関節 Jerk (deg/s³)"], ["jaw", "Gripper 関節 (deg)"], ["wrist_from_tcp", "手首から TCP までの距離 (mm)"],
  ["confidence", "Tracking 信頼度"], ["reprojection", "再投影誤差 (px)"], ["camera_sync_ms", "カメラ同期誤差 (ms)"],
  ["raw_wrist", "mocopi 生の手首 XYZ (mm)"],
] as const;

type Side = "left" | "right";
type Trace = {
  fps: number; total_frames: number; frame_indices: number[]; time_s: number[];
  traces: Record<string, (number[] | null)[]>; signals: Record<string, (number[] | number | null)[]>;
  robot_deg: Record<Side, number[]>[]; table_region: number[][]; registered_bones: Record<string, number[]>[];
  path_length_mm: Record<string, (number | null)[]>;
};

function relativeAngle(a: number[], b: number[]) {
  const dot = a.slice(3, 7).reduce((sum, v, idx) => sum + v * b[idx + 3], 0);
  return Math.acos(Math.min(1, Math.abs(dot))) * 360 / Math.PI;
}

function chartSeries(trace: Trace, metric: string) {
  const result: Record<string, (number | null)[]> = {};
  if (STAGES.includes(metric)) {
    for (const [name, poses] of Object.entries(trace.traces)) {
      const first = poses.find(Boolean);
      if (metric === "Path length") { result[name] = trace.path_length_mm[name]; continue; }
      result[name] = poses.map((pose, idx) => {
        if (!pose || !first) return null;
        if (metric === "Orientation") return relativeAngle(pose, first);
        if (metric === "Horizontal") return 1000 * Math.hypot(pose[0] - first[0], pose[1] - first[1]);
        return 1000 * pose[["X", "Y", "Z"].indexOf(metric)];
      });
    }
  } else if (JOINTS.includes(metric)) {
    for (let i = 0; i < 8; i++) result[`Joint ${i}`] = trace.signals[metric].map(value => Array.isArray(value) ? value[i] : null);
  } else if (metric === "raw_wrist") {
    ["X", "Y", "Z"].forEach((axis, idx) => { result[axis] = trace.signals.raw_wrist.map(value => Array.isArray(value) ? 1000 * value[idx] : null); });
  } else if (metric === "wrist_from_tcp") {
    result[metric] = trace.signals[metric].map(value => Array.isArray(value) ? 1000 * Math.hypot(...value.slice(0, 3)) : null);
  } else if (metric === "jaw") {
    result.Gripper = trace.signals.joint_deg.map(value => Array.isArray(value) ? value[7] : null);
  } else {
    result[metric] = trace.signals[metric].map(value => typeof value === "number" ? value : null);
  }
  return result;
}

export default function TrackingReview({ api, reviewUrl, videoUrl, sides }: {
  api: StudioApi; reviewUrl: string; videoUrl: string | null; sides: string[];
}) {
  const [side, setSide] = useState(sides[0] as Side);
  const [trace, setTrace] = useState<Trace | null>(null);
  const [error, setError] = useState("");
  const [metric, setMetric] = useState("X");
  const [hidden, setHidden] = useState<string[]>([]);
  const [scene, setScene] = useState(false);
  const [frame, setFrame] = useState(0);
  const [loop, setLoop] = useState(false);
  const video = useRef<HTMLVideoElement>(null);
  useEffect(() => {
    let alive = true;
    void api<Trace>(`${reviewUrl}?side=${side}`).then(value => {
      if (alive) { setTrace(value); setError(""); }
    }).catch(e => { if (alive) setError(e.message); });
    return () => { alive = false; };
  }, [api, reviewUrl, side]);

  const data = useMemo(() => {
    if (!trace) return null;
    const series = Object.entries(chartSeries(trace, metric));
    return { series, rows: trace.time_s.map((time, idx) => Object.fromEntries([
      ["time", time], ...series.map(([label, values]) => [label, values[idx]]),
    ])) };
  }, [trace, metric]);
  const nextSample = trace?.frame_indices.findIndex(value => value > frame) ?? -1;
  const sample = nextSample < 0 ? (trace?.frame_indices.length ?? 1) - 1 : Math.max(0, nextSample - 1);
  const layers = useMemo(() => {
    if (!trace || !scene) return [];
    const paths = Object.entries(trace.traces).flatMap(([name, points], idx) => hidden.includes(name) ? [] : [
      { color: colors[idx % colors.length], points },
    ]);
    if (!hidden.includes("Table") && trace.table_region.length > 1) {
      paths.push({ color: "#8b979e", points: [...trace.table_region, trace.table_region[0]] });
    }
    const bones = trace.registered_bones[sample];
    if (bones && !hidden.includes("Skeleton")) {
      for (const chain of [["10", "12", "13", "14"], ["10", "16", "17", "18"]]) {
        paths.push({ color: "#eef3f8", points: chain.map(id => bones[id] ?? null) });
      }
    }
    return paths;
  }, [trace, scene, hidden, sample]);
  const degrees = trace?.robot_deg[sample];
  const joints = degrees ? Object.fromEntries(Object.entries(degrees).flatMap(([arm, values]) =>
    values.map((value, i) => [`joint${i}_${arm === "left" ? "L" : "R"}`, value * Math.PI / 180]))) : {};
  function seek(next: number) {
    if (!trace) return;
    const index = Math.max(0, Math.min(trace.total_frames - 1, next));
    setFrame(index);
    if (video.current) video.current.currentTime = index / trace.fps;
  }
  return <section className="space-y-3 border-t pt-3">
    {videoUrl && <div className="space-y-2">
      <video ref={video} controls loop={loop} playsInline className="max-h-[420px] w-full rounded bg-black" src={videoUrl}
        onTimeUpdate={() => { if (video.current && trace) setFrame(Math.floor(video.current.currentTime * trace.fps + 0.0001)); }} />
      <div className="flex flex-wrap items-center gap-2 text-xs">
        <Button type="button" variant="outline" size="sm" onClick={() => { video.current?.pause(); seek(0); }}>停止</Button>
        <label><input type="checkbox" checked={loop} onChange={e => setLoop(e.target.checked)} /> ループ</label>
        <label>再生速度 <select defaultValue="1" className="rounded border bg-background" onChange={e => { if (video.current) video.current.playbackRate = Number(e.target.value); }}>
          {[0.25, 0.5, 1, 1.5, 2].map(speed => <option key={speed} value={speed}>{speed}×</option>)}
        </select></label>
        <a className="underline" href={videoUrl} download>比較動画を保存</a>
      </div>
    </div>}
    {error && <p role="alert" className="text-sm text-destructive">{error}</p>}
    {trace && data && <>
      <div className="flex flex-wrap items-center gap-3 text-sm">
        <label>アーム <select className="rounded border bg-background px-1" value={side} onChange={e => setSide(e.target.value as Side)}>
          {sides.map(arm => <option key={arm}>{arm}</option>)}
        </select></label>
        <label>グラフ <select className="rounded border bg-background px-1" value={metric} onChange={e => setMetric(e.target.value)}>
          {METRICS.map(([name, label]) => <option value={name} key={name}>{label}</option>)}
        </select></label>
        <Button type="button" variant="outline" size="sm" onClick={() => setScene(value => !value)}>{scene ? "3D を閉じる" : "最新モデルに軌跡を重ねる"}</Button>
      </div>
      <div className="flex items-center gap-2 text-xs">
        <Button type="button" variant="outline" size="sm" onClick={() => { video.current?.pause(); seek(frame - 1); }}>1コマ戻る</Button>
        <input type="range" aria-label="再生フレーム" min={0} max={trace.total_frames - 1} value={frame} className="flex-1" onChange={e => seek(Number(e.target.value))} />
        <Button type="button" variant="outline" size="sm" onClick={() => { video.current?.pause(); seek(frame + 1); }}>1コマ進む</Button>
        <span>{frame + 1} / {trace.total_frames}</span>
      </div>
      <div className="flex flex-wrap gap-2 text-xs">
        {[...new Set([...Object.keys(trace.traces), ...data.series.map(([name]) => name), ...(scene ? ["Table", "Skeleton"] : [])])].map(name =>
          <label key={name}><input type="checkbox" checked={!hidden.includes(name)} onChange={() => setHidden(current =>
            current.includes(name) ? current.filter(value => value !== name) : [...current, name])} /> {name}</label>)}
      </div>
      {scene && degrees && <div className="h-96 overflow-hidden rounded border">
        <Suspense fallback={<p>ロボットモデルを読み込み中</p>}>
          <UrdfViewer robotModel="dual_scorpion" pinBundledModel recordedFrame={{ joints, motor_positions: {} }} overlay={layers} />
        </Suspense>
      </div>}
      <div className="h-64 min-w-0">
        <ResponsiveContainer width="100%" height="100%">
          <LineChart data={data.rows}><CartesianGrid strokeDasharray="3 3" /><XAxis dataKey="time" type="number" unit="s" />
            <YAxis /><Tooltip /><Legend />
            {data.series.map(([name], idx) => <Line key={name} name={name} dataKey={name} hide={hidden.includes(name)}
              isAnimationActive={false} connectNulls={false} stroke={colors[idx % colors.length]} dot={false} />)}
          </LineChart>
        </ResponsiveContainer>
      </div>
    </>}
  </section>;
}
