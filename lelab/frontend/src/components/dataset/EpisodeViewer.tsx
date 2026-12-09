import React, { lazy, Suspense, useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  Bot,
  ChevronLeft,
  ChevronRight,
  Grid2X2,
  Loader2,
  Maximize2,
  Pause,
  Play,
  SkipBack,
  SkipForward,
} from "lucide-react";
import { Button } from "@/components/ui/button";
import { useApi } from "@/contexts/ApiContext";
import { EpisodeDetail, frameUrl, videoUrl } from "@/lib/datasetApi";
import FilmStrip from "./FilmStrip";
import ScorpionEpisodeViewer from "./ScorpionEpisodeViewer";
import MotionTrace from "./MotionTrace";
import ReplayButton from "./ReplayButton";
import HardwareReplayDialog from "@/components/recording/HardwareReplayDialog";

const UrdfViewer = lazy(() => import("@/components/UrdfViewer"));

type SimReplayResult = {
  repo_id: string;
  episode_index: number;
  frames: number;
  fps: number;
  collision_frames: number;
  max_joint_step_deg: number;
  max_joint_vel_deg_s: number;
  left_span_xy_mm: number;
  right_span_xy_mm: number;
  has_video: boolean;
  render_note?: string | null;
  joint_frames: { robot_model?: string; joints: Record<string, number>; motor_positions: Record<string, number> }[];
};

type SimReplayState = {
  job_id: string;
  status: string;
  error?: string;
  video_url?: string | null;
  result?: SimReplayResult;
};

const RATES = [0.5, 1, 2] as const;
type Rate = (typeof RATES)[number];

/**
 * Secondaries are nudged only when they drift past this. Chasing every
 * timeupdate would thrash the decoder for sub-frame corrections nobody sees.
 */
const SYNC_DEADBAND_S = 0.2;

interface EpisodeViewerProps {
  repoId: string;
  detail: EpisodeDetail;
  onNavigate: (episodeIndex: number) => void;
  simulationOnly?: boolean;
  onHardwareReplay?: () => void;
}

const EpisodeViewer: React.FC<EpisodeViewerProps> = ({
  repoId,
  detail,
  onNavigate,
  simulationOnly = false,
  onHardwareReplay,
}) => {
  const { baseUrl, fetchWithHeaders } = useApi();
  const fetcher = useCallback(
    (input: RequestInfo | URL, init?: RequestInit) =>
      fetchWithHeaders ? fetchWithHeaders(input, init) : fetch(input, init),
    [fetchWithHeaders],
  );
  const jsonApi = useCallback(
    async <T,>(path: string, body?: unknown): Promise<T> => {
      const response = await fetcher(
        baseUrl + path,
        body === undefined
          ? undefined
          : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
      );
      const data = await response.json();
      if (!response.ok) throw new Error(typeof data?.detail === "string" ? data.detail : JSON.stringify(data));
      return data as T;
    },
    [baseUrl, fetcher],
  );
  const cams = detail.cameras;
  const hasScorpionState = ["dual_scorpion_follower", "so101_dual_follower", "dual_scorpion_kinematic"]
    .includes(detail.robot_type ?? "");
  const isKinematicDataset = detail.robot_type === "dual_scorpion_kinematic";

  const [simJob, setSimJob] = useState<SimReplayState | null>(null);
  const [simPlaying, setSimPlaying] = useState(false);
  const [simFrame, setSimFrame] = useState(0);
  const [simError, setSimError] = useState("");
  const [hwLocateError, setHwLocateError] = useState("");
  const [hwSource, setHwSource] = useState<{ session_id: string; attempt: number } | null>(null);

  const startSimReplay = useCallback(async () => {
    setSimError("");
    setSimPlaying(false);
    setSimFrame(0);
    try {
      const robotName = localStorage.getItem("lelab.selectedRobot");
      const started = await jsonApi<SimReplayState>("/dataset-sim-replay", {
        repo_id: repoId,
        episode_index: detail.episode_index,
        robot_name: robotName || null,
      });
      setSimJob(started);
    } catch (err) {
      setSimError(err instanceof Error ? err.message : String(err));
    }
  }, [jsonApi, repoId, detail.episode_index]);

  const startDatasetHardwareReplay = useCallback(async () => {
    setHwLocateError("");
    if (onHardwareReplay) {
      onHardwareReplay();
      return;
    }
    try {
      const found = await jsonApi<{ found: boolean; session_id?: string; attempt?: number }>(
        "/mocopi-recording/datasets/locate-hardware-source",
        { repo_id: repoId, episode_index: detail.episode_index },
      );
      if (found.found && found.session_id != null && found.attempt != null) {
        setHwSource({ session_id: found.session_id, attempt: found.attempt });
      } else {
        setHwLocateError(
          "この CAD 角度データセット (dual_scorpion_kinematic) には直接の録画元 Plan が紐づいていません。「ACT 学習用 Follower Dataset も一括作成する」または「ACT 学習用変換」で -follower 版を作成して開くと、そのまま「Play on robot（実機再生）」で再生できます。",
        );
      }
    } catch (err) {
      setHwLocateError(err instanceof Error ? err.message : String(err));
    }
  }, [onHardwareReplay, jsonApi, repoId, detail.episode_index]);

  useEffect(() => {
    if (!simJob || simJob.status !== "running") return;
    let cancelled = false;
    const timer = window.setInterval(() => {
      void jsonApi<SimReplayState>(`/dataset-sim-replay/${simJob.job_id}`)
        .then(next => {
          if (cancelled) return;
          setSimJob(next);
          if (next.status === "completed") {
            setSimFrame(0);
            setSimPlaying(true);
            window.clearInterval(timer);
          } else if (next.status === "failed") {
            setSimError(next.error ?? "MuJoCo SIM 再生に失敗しました");
            window.clearInterval(timer);
          }
        })
        .catch(err => {
          if (!cancelled) setSimError(err instanceof Error ? err.message : String(err));
        });
    }, 350);
    return () => {
      cancelled = true;
      window.clearInterval(timer);
    };
  }, [simJob, jsonApi]);

  const simFramesLen = simJob?.result?.joint_frames?.length ?? 0;
  const simFps = simJob?.result?.fps ?? 30;
  useEffect(() => {
    if (!simPlaying || simFramesLen <= 1) return;
    const intervalMs = Math.max(15, Math.round(1000 / Math.max(simFps, 1)));
    const timer = window.setInterval(() => {
      setSimFrame(old => (old + 1) % simFramesLen);
    }, intervalMs);
    return () => window.clearInterval(timer);
  }, [simPlaying, simFramesLen, simFps]);

  const simReplayPanel = (simJob || simError || hwLocateError) && (
    <div className="space-y-3 rounded-lg border border-sky-900/60 bg-gray-950/90 p-3 text-xs">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="font-semibold text-sky-200">
          データセット SIM 再生（MuJoCo シミュレーション検証）
        </span>
        {simJob && (
          <Button type="button" size="sm" variant="ghost" className="h-6 px-2 text-xs" onClick={() => { setSimJob(null); setSimPlaying(false); }}>
            SIMパネルを閉じる
          </Button>
        )}
      </div>
      {simError && <p role="alert" className="text-red-400">{simError}</p>}
      {hwLocateError && <p role="alert" className="text-amber-300">{hwLocateError}</p>}
      {simJob?.status === "running" && (
        <div className="flex items-center gap-2 text-gray-300">
          <Loader2 className="h-3.5 w-3.5 animate-spin" />
          MuJoCo 物理モデルで軌道・接触検証と動画生成中…
        </div>
      )}
      {simJob?.status === "completed" && simJob.result && (
        <div className="space-y-2.5">
          <div className="flex flex-wrap gap-4 text-gray-300">
            <span>フレーム数: <b>{simJob.result.frames}</b> ({simJob.result.fps} FPS)</span>
            <span className={simJob.result.collision_frames ? "text-red-400" : "text-emerald-400"}>
              接触フレーム: <b>{simJob.result.collision_frames}</b>
            </span>
            <span>左TCP移動: <b>{simJob.result.left_span_xy_mm} mm</b></span>
            <span>右TCP移動: <b>{simJob.result.right_span_xy_mm} mm</b></span>
            <span>最大関節速度: <b>{simJob.result.max_joint_vel_deg_s} °/s</b></span>
          </div>
          {simJob.result.render_note && <p className="text-muted-foreground">{simJob.result.render_note}</p>}
          <div className="grid gap-3 lg:grid-cols-2">
            {simJob.video_url && (
              <video
                controls
                autoPlay
                loop
                className="w-full rounded border border-gray-800 bg-black"
                src={baseUrl + simJob.video_url}
              />
            )}
            <div className={simJob.video_url ? "space-y-2" : "col-span-full space-y-2"}>
              <div className="flex flex-wrap items-center gap-2">
                <Button type="button" size="sm" variant="outline" className="h-7 text-xs" onClick={() => setSimPlaying(p => !p)}>
                  {simPlaying ? "3D再生を停止" : "3D再生を開始"}
                </Button>
                <input
                  type="range"
                  min={0}
                  max={Math.max(simFramesLen - 1, 0)}
                  value={simFrame}
                  onChange={e => { setSimPlaying(false); setSimFrame(Number(e.target.value)); }}
                  className="flex-1 accent-sky-500"
                  aria-label="SIM再生フレーム"
                />
                <span className="tabular-nums text-gray-400">{simFrame} / {Math.max(simFramesLen - 1, 0)}</span>
              </div>
              <div className="h-[300px] overflow-hidden rounded border border-gray-800">
                <Suspense fallback={<p className="p-3 text-gray-400">3Dモデル読込中…</p>}>
                  <UrdfViewer
                    pinBundledModel
                    robotModel="dual_scorpion"
                    recordedFrame={simJob.result.joint_frames[simFrame]}
                  />
                </Suspense>
              </div>
            </div>
          </div>
        </div>
      )}
    </div>
  );

  const [activeCam, setActiveCam] = useState<string>(cams[0]?.name ?? "");
  const [showAll, setShowAll] = useState(false);
  const [playing, setPlaying] = useState(false);
  const [rate, setRate] = useState<Rate>(1);
  const [currentFrame, setCurrentFrame] = useState(0);

  const driverRef = useRef<HTMLVideoElement | null>(null);
  const secondaryRefs = useRef<Record<string, HTMLVideoElement | null>>({});

  // Episode changed (or its cameras did) → fall back to a camera that exists.
  useEffect(() => {
    if (!cams.some((c) => c.name === activeCam)) setActiveCam(cams[0]?.name ?? "");
  }, [cams, activeCam]);

  const activeInfo = useMemo(
    () => cams.find((c) => c.name === activeCam) ?? cams[0] ?? null,
    [cams, activeCam],
  );

  const fps = detail.fps ?? 20;
  // The mp4 holds several episodes back to back; this one occupies
  // [fromTs, toTs). Everything below is expressed against that window.
  const fromTs = activeInfo?.from_timestamp ?? 0;
  const toTs = activeInfo?.to_timestamp ?? fromTs + (detail.duration_s ?? 0);

  const seekToFrame = useCallback(
    (frameIndex: number) => {
      const v = driverRef.current;
      if (!v) return;
      const clamped = Math.max(0, Math.min(frameIndex, Math.max(detail.length - 1, 0)));
      // Seek to the frame's CENTER, not its boundary. A boundary seek sits
      // epsilon away from `clamped / fps`, so the timeupdate recompute
      // (floor((t - fromTs) * fps)) can floor to the previous frame: stepping
      // right went +1 then snapped back, stepping left jumped 2. Mid-frame,
      // floor(clamped + 0.5) is immune to float error in either direction.
      v.currentTime = fromTs + (clamped + 0.5) / fps;
      setCurrentFrame(clamped);
    },
    [fromTs, fps, detail.length],
  );

  const handleLoadedMetadata = useCallback(() => {
    const v = driverRef.current;
    if (!v) return;
    v.currentTime = fromTs;
    // A fresh element resets playbackRate to 1, which used to leave the pills
    // reading "2x" while playback ran at 1x.
    v.playbackRate = rate;
    setCurrentFrame(0);
  }, [fromTs, rate]);

  // Move to the new episode's window when the selection changes.
  //
  // The element is keyed on the *file*, so paging between episodes that share
  // an mp4 doesn't remount it and `loadedMetadata` won't fire again — this is
  // what actually puts the player on the new episode. Keying on the episode
  // instead would rebuild the player every time, which silently drops playback
  // (a new element is always paused) and leaves a frozen frame behind.
  useEffect(() => {
    const v = driverRef.current;
    if (!v) return;
    const wasPlaying = !v.paused;
    const goToEpisode = () => {
      v.currentTime = fromTs;
      v.playbackRate = rate;
      setCurrentFrame(0);
      // Keep playing across the switch rather than stranding the user on a
      // still frame with the button claiming it's playing.
      if (wasPlaying || playing) void v.play().catch(() => setPlaying(false));
    };
    if (v.readyState >= 1) {
      goToEpisode();
    } else {
      v.addEventListener("loadedmetadata", goToEpisode, { once: true });
      return () => v.removeEventListener("loadedmetadata", goToEpisode);
    }
    // `playing` is deliberately not a dep: this runs on episode/camera change,
    // not every play/pause.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [detail.episode_index, activeCam, fromTs]);

  const handleTimeUpdate = useCallback(() => {
    const v = driverRef.current;
    if (!v) return;
    // Loop inside this episode's window rather than running on into the next
    // episode's footage, which shares the file.
    // At file end, let onEnded rewind and resume after the browser pauses.
    if (v.ended) return;
    if (v.currentTime >= toTs) {
      v.currentTime = fromTs;
      setCurrentFrame(0);
      return;
    }
    setCurrentFrame(Math.max(0, Math.floor((v.currentTime - fromTs) * fps)));

    if (!showAll) return;
    // Each camera sits at its own offset inside its own file, so a secondary is
    // synced by mapping through *its* from_timestamp — not by copying
    // currentTime, which would land it in a neighbouring episode.
    for (const c of cams) {
      if (c.name === activeCam) continue;
      const el = secondaryRefs.current[c.name];
      if (!el) continue;
      const target = (c.from_timestamp ?? 0) + (v.currentTime - fromTs);
      if (Math.abs(el.currentTime - target) > SYNC_DEADBAND_S) el.currentTime = target;
      el.playbackRate = v.playbackRate;
      if (playing && el.paused) void el.play().catch(() => undefined);
      if (!playing && !el.paused) el.pause();
    }
  }, [toTs, fromTs, fps, showAll, cams, activeCam, playing]);

  const togglePlay = useCallback(() => {
    const v = driverRef.current;
    if (!v) return;
    if (v.paused) {
      void v.play().then(
        () => setPlaying(true),
        () => setPlaying(false),
      );
    } else {
      v.pause();
      setPlaying(false);
    }
  }, []);

  // The arm replays at the recording's speed; run the footage alongside it.
  const playFromStart = useCallback(() => {
    const v = driverRef.current;
    if (!v) return;
    setRate(1);
    seekToFrame(0);
    void v.play().then(
      () => setPlaying(true),
      () => setPlaying(false),
    );
  }, [seekToFrame]);

  const pauseFootage = useCallback(() => {
    driverRef.current?.pause();
    setPlaying(false);
  }, []);

  // Keep the element's rate in step with the pills across re-renders and
  // camera swaps.
  useEffect(() => {
    if (driverRef.current) driverRef.current.playbackRate = rate;
  }, [rate, activeCam]);

  // Space toggles playback, except while typing in a field.
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement | null;
      if (el && ["INPUT", "TEXTAREA", "SELECT"].includes(el.tagName)) return;
      if (e.code === "Space") {
        e.preventDefault();
        togglePlay();
      } else if (e.code === "ArrowLeft") {
        seekToFrame(currentFrame - 1);
      } else if (e.code === "ArrowRight") {
        seekToFrame(currentFrame + 1);
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [togglePlay, seekToFrame, currentFrame]);

  if (!activeInfo) {
    return (
      <div className="space-y-3">
        <p className="rounded-lg border border-gray-800 p-4 text-sm text-gray-400">
          This episode has no camera videos on disk.（ディスク上にカメラ映像がありません）
        </p>
        {hasScorpionState && (
          <>
            <div className="flex flex-wrap items-center gap-2">
              <Button
                type="button"
                variant="outline"
                size="sm"
                onClick={() => void startSimReplay()}
                disabled={simJob?.status === "running"}
                className="h-7 gap-1.5 border-sky-800 bg-sky-950/40 text-xs text-sky-200 hover:bg-sky-900/60"
              >
                <Play className="h-3 w-3" />
                SIM 再生 (MuJoCo)
              </Button>
              {(onHardwareReplay || isKinematicDataset) ? (
                <Button
                  type="button"
                  variant="outline"
                  size="sm"
                  onClick={() => void startDatasetHardwareReplay()}
                  className="h-7 gap-1.5 border-gray-800 bg-gray-950 text-xs text-gray-200 hover:bg-gray-900"
                >
                  <Bot className="h-3.5 w-3.5" />
                  実機再生 (Real Robot)
                </Button>
              ) : !simulationOnly && (
                <ReplayButton
                  repoId={repoId}
                  episodeIndex={detail.episode_index}
                  onStart={playFromStart}
                  onEnd={pauseFootage}
                />
              )}
            </div>
            {simReplayPanel}
            <input type="range" min={0} max={Math.max(detail.length - 1, 0)} value={currentFrame}
              onChange={(event) => setCurrentFrame(Number(event.target.value))} aria-label="Scrub episode" />
            <ScorpionEpisodeViewer repoId={repoId} episode={detail.episode_index} frameIndex={currentFrame} simulationOnly={simulationOnly} />
          </>
        )}
        {hwSource && (
          <HardwareReplayDialog
            api={jsonApi}
            baseUrl={baseUrl}
            session={hwSource.session_id}
            attempt={hwSource.attempt}
            close={() => setHwSource(null)}
          />
        )}
      </div>
    );
  }

  const secondaries = cams.filter((c) => c.name !== activeCam);

  return (
    <div className="flex flex-col gap-3">
      {/* Camera + view controls */}
      <div className="flex flex-wrap items-center gap-2">
        <div className="flex rounded-md border border-gray-800 bg-gray-950 p-0.5">
          {cams.map((c) => (
            <button
              key={c.name}
              type="button"
              onClick={() => setActiveCam(c.name)}
              className={`rounded px-3 py-1 text-xs font-medium transition ${
                c.name === activeCam
                  ? "bg-gray-800 text-white"
                  : "text-gray-400 hover:text-gray-200"
              }`}
            >
              {c.name}
            </button>
          ))}
        </div>

        {cams.length > 1 && (
          <Button
            variant="outline"
            size="sm"
            onClick={() => setShowAll((s) => !s)}
            className={`h-7 gap-1.5 border-gray-800 bg-gray-950 text-xs hover:bg-gray-900 ${
              showAll ? "text-orange-400" : "text-gray-400"
            }`}
          >
            <Grid2X2 className="h-3.5 w-3.5" />
            All cameras
          </Button>
        )}

        <div className="ml-auto flex flex-wrap items-center gap-2">
          {hasScorpionState && (
            <Button
              type="button"
              variant="outline"
              size="sm"
              onClick={() => void startSimReplay()}
              disabled={simJob?.status === "running"}
              className="h-7 gap-1.5 border-sky-800 bg-sky-950/40 text-xs text-sky-200 hover:bg-sky-900/60"
            >
              <Play className="h-3 w-3" />
              SIM 再生 (MuJoCo)
            </Button>
          )}
          {(onHardwareReplay || (hasScorpionState && isKinematicDataset)) ? (
            <Button
              type="button"
              variant="outline"
              size="sm"
              onClick={() => void startDatasetHardwareReplay()}
              className="h-7 gap-1.5 border-gray-800 bg-gray-950 text-xs text-gray-200 hover:bg-gray-900"
            >
              <Bot className="h-3.5 w-3.5" />
              実機再生 (Real Robot)
            </Button>
          ) : (
            !simulationOnly && (
              <ReplayButton
                repoId={repoId}
                episodeIndex={detail.episode_index}
                onStart={playFromStart}
                onEnd={pauseFootage}
              />
            )
          )}
          <div className="flex rounded-md border border-gray-800 bg-gray-950 p-0.5">
            {RATES.map((r) => (
              <button
                key={r}
                type="button"
                onClick={() => setRate(r)}
                className={`rounded px-2.5 py-1 text-xs font-medium tabular-nums transition ${
                  r === rate ? "bg-gray-800 text-white" : "text-gray-400 hover:text-gray-200"
                }`}
              >
                {r}x
              </button>
            ))}
          </div>
        </div>
      </div>

      {/* Viewport */}
      <div
        className={
          showAll && cams.length > 1
            ? "grid grid-cols-1 gap-2 sm:grid-cols-2"
            : "grid grid-cols-1"
        }
      >
        <div className="relative flex items-center justify-center overflow-hidden rounded-lg border border-gray-800 bg-black">
          <video
            // Keyed on the file, not the episode: paging within one mp4 seeks
            // instead of rebuilding the player, so playback survives the switch.
            key={`${activeCam}-${activeInfo.chunk}-${activeInfo.file_index}`}
            ref={driverRef}
            src={videoUrl(baseUrl, repoId, activeCam, activeInfo.chunk, activeInfo.file_index)}
            // The episode's first frame, decoded server-side, so the box shows
            // the scene immediately instead of sitting black while the mp4
            // downloads and seeks to the episode's window.
            poster={frameUrl(baseUrl, repoId, detail.episode_index, activeCam, 0, 640)}
            // Height-capped and ratio-natural: robot cameras are 4:3, so forcing
            // a 16:9 box would pillarbox them. The cap is sized so the transport,
            // motion trace and film strip all stay above the fold on a laptop.
            className={`w-auto max-w-full bg-black object-contain ${
              showAll && cams.length > 1 ? "max-h-[22vh]" : "max-h-[42vh]"
            }`}
            preload="auto"
            playsInline
            muted
            onLoadedMetadata={handleLoadedMetadata}
            onTimeUpdate={handleTimeUpdate}
            onEnded={(e) => {
              const v = e.currentTarget;
              v.currentTime = fromTs;
              setCurrentFrame(0);
              void v.play().catch(() => setPlaying(false));
            }}
            onPlay={() => setPlaying(true)}
            onPause={() => setPlaying(false)}
          />
          <span className="absolute left-2 top-2 rounded bg-black/70 px-1.5 py-0.5 text-[10px] font-medium uppercase tracking-wide text-gray-300">
            {activeCam}
          </span>
        </div>

        {showAll &&
          secondaries.map((c) => (
            <div
              key={c.name}
              className="relative flex items-center justify-center overflow-hidden rounded-lg border border-gray-800 bg-black"
            >
              <video
                key={`${c.name}-${c.chunk}-${c.file_index}`}
                ref={(el) => {
                  secondaryRefs.current[c.name] = el;
                }}
                src={videoUrl(baseUrl, repoId, c.name, c.chunk, c.file_index)}
                poster={frameUrl(baseUrl, repoId, detail.episode_index, c.name, 0, 640)}
                className="max-h-[22vh] w-auto max-w-full bg-black object-contain"
                preload="auto"
                playsInline
                muted
                onLoadedMetadata={(e) => {
                  e.currentTarget.currentTime = c.from_timestamp ?? 0;
                }}
              />
              <span className="absolute left-2 top-2 rounded bg-black/70 px-1.5 py-0.5 text-[10px] font-medium uppercase tracking-wide text-gray-300">
                {c.name}
              </span>
            </div>
          ))}
      </div>

      {/* Transport */}
      <div className="flex items-center gap-2">
        <Button
          size="sm"
          onClick={togglePlay}
          className="h-8 w-8 bg-orange-600 p-0 hover:bg-orange-500"
          title="Play / pause (Space)"
        >
          {playing ? <Pause className="h-4 w-4" /> : <Play className="h-4 w-4" />}
        </Button>
        <Button
          variant="outline"
          size="sm"
          onClick={() => seekToFrame(currentFrame - 1)}
          className="h-8 w-8 border-gray-800 bg-gray-950 p-0 text-gray-300 hover:bg-gray-900"
          title="Previous frame (←)"
        >
          <SkipBack className="h-3.5 w-3.5" />
        </Button>
        <Button
          variant="outline"
          size="sm"
          onClick={() => seekToFrame(currentFrame + 1)}
          className="h-8 w-8 border-gray-800 bg-gray-950 p-0 text-gray-300 hover:bg-gray-900"
          title="Next frame (→)"
        >
          <SkipForward className="h-3.5 w-3.5" />
        </Button>

        <input
          type="range"
          min={0}
          max={Math.max(detail.length - 1, 0)}
          value={currentFrame}
          onChange={(e) => seekToFrame(Number(e.target.value))}
          className="mx-2 h-1 flex-1 cursor-pointer appearance-none rounded bg-gray-800 accent-orange-500"
          aria-label="Scrub episode"
        />

        <span className="w-28 text-right text-xs tabular-nums text-gray-400">
          {currentFrame} / {Math.max(detail.length - 1, 0)}
        </span>
      </div>

      {simReplayPanel}

      {hasScorpionState && (
        <ScorpionEpisodeViewer repoId={repoId} episode={detail.episode_index} frameIndex={currentFrame} simulationOnly={simulationOnly} />
      )}

      {hwSource && (
        <HardwareReplayDialog
          api={jsonApi}
          baseUrl={baseUrl}
          session={hwSource.session_id}
          attempt={hwSource.attempt}
          close={() => setHwSource(null)}
        />
      )}

      <MotionTrace
        repoId={repoId}
        episodeIndex={detail.episode_index}
        currentFrame={currentFrame}
        onSeekFrame={seekToFrame}
      />

      <FilmStrip
        repoId={repoId}
        episodeIndex={detail.episode_index}
        camera={activeCam}
        currentFrame={currentFrame}
        onSeekFrame={seekToFrame}
      />

      {/* Episode paging */}
      <div className="flex items-center justify-between border-t border-gray-800 pt-3">
        <Button
          variant="outline"
          size="sm"
          disabled={detail.prev_episode === null}
          onClick={() => detail.prev_episode !== null && onNavigate(detail.prev_episode)}
          className="h-7 gap-1 border-gray-800 bg-gray-950 text-xs text-gray-300 hover:bg-gray-900 disabled:opacity-40"
        >
          <ChevronLeft className="h-3.5 w-3.5" />
          Previous
        </Button>
        <span className="text-xs text-gray-500">
          Episode {detail.episode_index} of {detail.total_episodes}
        </span>
        <Button
          variant="outline"
          size="sm"
          disabled={detail.next_episode === null}
          onClick={() => detail.next_episode !== null && onNavigate(detail.next_episode)}
          className="h-7 gap-1 border-gray-800 bg-gray-950 text-xs text-gray-300 hover:bg-gray-900 disabled:opacity-40"
        >
          Next
          <ChevronRight className="h-3.5 w-3.5" />
        </Button>
      </div>
    </div>
  );
};

export default EpisodeViewer;
