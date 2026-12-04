import { useEffect, useMemo, useRef, useState } from "react";
import UrdfViewer from "@/components/UrdfViewer";

type Playback = {
  video_id: string;
  fps: number;
  frames: number;
  motion: { mode: string; joints_deg: number[][]; blocking_frames: number[] } | null;
};

const joints = ["R", "L"].flatMap(side => Array.from({ length: 8 }, (_, i) => `joint${i}_${side}`));

export default function MocopiTakePlayback({
  api, path, baseUrl, calibrations, initialCalibration = "",
}: {
  api: <T,>(path: string, body?: unknown) => Promise<T>;
  path: string;
  baseUrl: string;
  calibrations: { path: string; label: string }[];
  initialCalibration?: string;
}) {
  const video = useRef<HTMLVideoElement>(null);
  const [playback, setPlayback] = useState<Playback | null>(null);
  const [calibrationChoice, setCalibrationChoice] = useState<string | null>(null);
  const calibration = calibrationChoice ?? initialCalibration;
  const [loadedCalibration, setLoadedCalibration] = useState("");
  const [frame, setFrame] = useState(0);
  const [loading, setLoading] = useState(true);
  const [error, setError] = useState("");

  useEffect(() => {
    let cancelled = false;
    setLoading(true);
    setError("");
    api<Playback>(path, { calibration: calibration || null })
      .then(result => {
        if (!cancelled) {
          setPlayback(result);
          setLoadedCalibration(calibration);
        }
      })
      .catch(cause => { if (!cancelled) setError(String(cause.message ?? cause)); })
      .finally(() => { if (!cancelled) setLoading(false); });
    return () => { cancelled = true; };
  }, [api, calibration, path]);

  const mediaId = playback?.video_id;
  const fps = playback?.fps ?? 30;
  const frameCount = playback?.frames ?? 1;
  const syncFrame = (seconds: number) =>
    setFrame(Math.max(0, Math.min(frameCount - 1, Math.floor(seconds * fps + 0.001))));

  useEffect(() => {
    const element = video.current;
    if (!element || !mediaId || !element.requestVideoFrameCallback) return;
    let pending: number;
    const tick: VideoFrameRequestCallback = (_now, metadata) => {
      setFrame(Math.max(0, Math.min(frameCount - 1, Math.floor(metadata.mediaTime * fps + 0.001))));
      pending = element.requestVideoFrameCallback(tick);
    };
    pending = element.requestVideoFrameCallback(tick);
    return () => element.cancelVideoFrameCallback(pending);
  }, [mediaId, fps, frameCount]);

  const motion = loadedCalibration === calibration ? playback?.motion : null;
  const angles = motion?.joints_deg[frame];
  const recordedFrame = useMemo(() => angles && {
    joints: Object.fromEntries(joints.map((joint, index) => [joint, angles[index] * Math.PI / 180])),
    motor_positions: {},
  }, [angles]);
  const blocking = useMemo(() => new Set(motion?.blocking_frames), [motion]);

  return <div className="space-y-3 rounded-lg border bg-muted/20 p-3">
    {calibrations.length > 0 && <label className="flex flex-wrap items-center gap-2 text-sm">
      再生の校正
      <select className="max-w-full rounded-md border bg-background px-2 py-1"
        value={calibration} disabled={loading} onChange={event => {
          video.current?.pause();
          setCalibrationChoice(event.target.value);
        }}>
        <option value="">収録時の校正</option>
        {calibrations.map(option => <option key={option.path} value={option.path}>{option.label}</option>)}
      </select>
    </label>}
    {loading && <p role="status" className="text-muted-foreground">再生を準備しています…</p>}
    {error && <p role="alert" className="text-destructive">{error}</p>}
    {playback && <div className={playback.motion ? "grid gap-3 lg:grid-cols-[3fr_2fr]" : ""}>
      <video ref={video} key={mediaId} className="w-full rounded-md bg-black" controls muted playsInline
        autoPlay={calibrationChoice === null || calibration === ""} preload="metadata" aria-label="収録カメラの映像"
        onLoadedMetadata={() => syncFrame(video.current?.currentTime ?? 0)}
        onSeeked={() => syncFrame(video.current?.currentTime ?? 0)}
        onTimeUpdate={() => {
          if (!video.current?.requestVideoFrameCallback) syncFrame(video.current?.currentTime ?? 0);
        }} src={`${baseUrl}${path}/${mediaId}.mp4`} />
      {motion && <div className="min-w-0 space-y-2">
        <p className="flex flex-wrap items-center justify-between gap-2">
          <span>3D 軌道 · {motion.mode}</span>
          {blocking.has(frame) && <span className="text-amber-600 dark:text-amber-400">IK 基準外</span>}
        </p>
        <div className="h-72 overflow-hidden rounded-md border bg-background">
          {recordedFrame && <UrdfViewer pinBundledModel robotModel="dual_scorpion" recordedFrame={recordedFrame} />}
        </div>
        {angles && <p className="text-xs tabular-nums text-muted-foreground">
          Gripper · 左 {angles[15].toFixed(1)}° / 右 {angles[7].toFixed(1)}°
        </p>}
      </div>}
    </div>}
  </div>;
}
