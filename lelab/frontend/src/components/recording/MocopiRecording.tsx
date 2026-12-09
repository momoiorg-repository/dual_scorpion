import { useCallback, useEffect, useRef, useState } from "react";
import { Link, useNavigate } from "react-router-dom";
import { Button } from "@/components/ui/button";
import { useApi } from "@/contexts/ApiContext";
import MocopiCameraSettings, { CameraQuality, type CameraMetrics } from "./MocopiCameraSettings";
import MocopiEpisodeEditor from "./MocopiEpisodeEditor";
import MocopiTakePlayback from "./MocopiTakePlayback";
import IkCompareViewer, { type CompareJobResult } from "./IkCompareViewer";
import {
  describeTakeBadge,
  formatPhaseLabel,
  formatSessionError,
  formatSessionOptionLabel,
  formatTakeReason,
  isUsableTake,
  partitionSessionTakes,
  type SessionSummaryLike,
} from "./mocopiEpisodeFormatting";
import type { ManagedCamera as Camera, ManagedCameraRole } from "@/lib/cameraConfig";
import HardwareReplayDialog from "./HardwareReplayDialog";
import TableCalibrationMeasurements from "./TableCalibrationMeasurements";
import TablePivotWizard from "./TablePivotWizard";
import TrackingStudioPanel from "./TrackingStudioPanel";
import type { PivotProgress } from "./PivotLiveChart";
import EpisodeViewer from "@/components/dataset/EpisodeViewer";
import { getEpisode, type EpisodeDetail } from "@/lib/datasetApi";
import { filterSelectableSerialPorts } from "@/lib/serialPorts";
import PortDetectionModal from "@/components/ui/PortDetectionModal";
import UrdfViewer from "@/components/UrdfViewer";

type Gripper = { port: string; motor_calibration: string; sensor_id: string; mount_id: string; invert?: boolean };
type Mode = "mocopi" | "human-gripper" | "mujoco";
type Config = {
  mode: Mode; repo_id: string; task: string; reference_id: string; num_episodes: number;
  episode_time_s: number; trim_end_s: number; reset_time_s: number; countdown_s: number; fps: number;
  calibration: string; side: string; park: string; obstacles: string; cube_scene: string; ik_mode: string;
  conversion: string; reference_points: string; reference_time_s: number; preview: boolean; fake: boolean; resume_dataset: boolean;
  host: string; port: number; source_ip: string; tracking_mode: string; camera: Camera;
  grippers: Record<string, Gripper>; wrist_cameras: Record<string, Camera>;
};
type Attempt = {
  attempt: number; status: string; reason?: string; raw: string; duration_s?: number;
  frame_count?: number; dataset_episode_index?: number; calibration_id?: string;
  can_retry_ik?: boolean;
  metrics?: unknown; quality?: { passes?: boolean; camera?: Record<string, CameraMetrics> }; plan?: string; reference?: string; trim_end_s?: number;
};
type Preview = {
  joints?: Record<string, number>; images?: Record<string, string>;
  pivot?: PivotProgress;
  tcp?: Record<string, { position_error_m: number; orientation_error_deg: number }>;
  contacts?: unknown[]; ik_mode?: string; error?: string; updated_at?: number;
};
type CubeSetup = { table_name: string; table_top_m: number; cube_start_xy_m: number[]; cube_goal_xy_m: number[] };
type Status = {
  id: string; current_phase: string; recording_active: boolean; current_episode: number;
  total_episodes: number; attempted_episodes: number; saved_episodes: number;
  converted_episodes: number; rejected_episodes: number; failed_episodes: number;
  remaining_s: number | null; phase_elapsed_seconds: number; reference_index: number;
  reference_required: number; episodes: Attempt[]; error: string | null; disk_free_bytes: number;
  preview: Preview; device_status: Record<string, CameraMetrics & { hz: number; age_s: number; count?: number; physical_deg?: number; joint_deg?: number; gaps?: number; invalid?: number; bones?: number[]; error?: string; epoch?: number; read_duration_s?: number }>;
  dataset: { repo_id: string; episodes: number; path: string } | null;
  cube_setup?: Pick<CubeSetup, "table_name" | "table_top_m"> | null;
  settings: {
    repo_id: string; task: string; fps: number; mode: Mode; raw_only?: boolean; fake?: boolean;
    calibration?: string; reference_id?: string; side?: string; reference_points: { side: string; robot_point_m: number[] }[];
  };
};
type Stored = SessionSummaryLike & {
  settings: Status["settings"] & { raw_only?: boolean };
};
type LocalDatasetItem = {
  repo_id: string;
  last_modified?: string | null;
  private?: boolean;
  source?: string;
};
type FollowerExportOptions = {
  mappings: { name: string; path: string; robot_id?: string | null; verified?: boolean }[];
  limits: { name: string; path: string }[];
  kinematic_datasets: { repo_id: string; total_episodes?: number; fps?: number }[];
};
type FollowerExportResult = {
  kind: "follower-export";
  exported_repo_id: string;
  robot_type: string;
  conversion_mode?: string;
  episodes: number;
  cameras: Record<string, string>;
  initial_pose: Record<string, number>;
  hardware_limits_verified?: boolean;
  clamped_values_count?: number;
  re_solved_episodes?: {
    episode_index: number;
    before_violations: number;
    after_violations: number;
    left_pos_rmse_mm?: number;
    right_pos_rmse_mm?: number;
  }[];
  warnings?: string[];
};
type RebuildDatasetResult = {
  repo_id?: string;
  episodes?: number;
  frames?: number;
  ik_mode?: string;
  follower_export?: FollowerExportResult;
};
type CompareProgress = {
  attempt?: number;
  step?: number;
  total?: number;
  current_mode?: string | null;
  completed_modes?: string[];
  modes?: string[];
  stage?: string;
  elapsed_s?: number;
};
type JobState = {
  status: string;
  kind?: string;
  attempt?: number;
  progress?: CompareProgress;
  result?: unknown;
  error?: string;
};
const ALL_COMPARE_IK_MODES = [
  "trajectory-opt",
  "temporal-7dof",
  "hand-6dof-upper-arm",
  "collision-aware",
  "hand-6dof",
  "position-only",
];
const DEFAULT_COMPARE_IK_MODES = [
  "trajectory-opt",
  "temporal-7dof",
  "hand-6dof-upper-arm",
  "collision-aware",
  "hand-6dof",
];
type Calibration = {
  path: string; calibration_id: string; evidence: string; sides: string[]; world: { reference_id: string };
  gripper_invert_default?: Record<string, boolean>;
  manual_offset?: boolean;
  gripper_closure_for?: string | null;
  working_closed_counts?: Record<string, number>;
};

const cameraDefaults: Camera = { device: "", name: "Head camera", enabled: true, width: 1280, height: 720, fps: 30, fourcc: "MJPG", rotation: 0 };
const wristDefaults: Camera = { ...cameraDefaults, name: "", enabled: false, width: 640, height: 480 };
const fallback: Config = {
  mode: "human-gripper", repo_id: "local/hg-run", task: "Pick and place the cube", reference_id: "",
  num_episodes: 10, episode_time_s: 30, trim_end_s: 0, reset_time_s: 10, countdown_s: 5, fps: 30,
  calibration: "", side: "left", park: "0 0 0 0 0 0 0 0", obstacles: "", cube_scene: "", ik_mode: "trajectory-opt",
  conversion: "defer", reference_points: "", reference_time_s: 40, preview: true, fake: false, resume_dataset: false,
  host: "0.0.0.0", port: 12351, source_ip: "", tracking_mode: "upper_body",
  camera: cameraDefaults, grippers: {}, wrist_cameras: {},
};
let cueAudioCtx: AudioContext | null = null;
function playCueTone(freq: number, durationMs = 110) {
  try {
    const AudioCtx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtx) return;
    if (!cueAudioCtx || cueAudioCtx.state === "closed") {
      cueAudioCtx = new AudioCtx();
    }
    if (cueAudioCtx.state === "suspended") {
      void cueAudioCtx.resume().catch(() => {});
    }
    const now = cueAudioCtx.currentTime;
    const osc = cueAudioCtx.createOscillator();
    const gain = cueAudioCtx.createGain();
    osc.type = "sine";
    osc.frequency.value = freq;
    gain.gain.setValueAtTime(0.08, now);
    gain.gain.exponentialRampToValueAtTime(0.001, now + durationMs / 1000);
    osc.connect(gain);
    gain.connect(cueAudioCtx.destination);
    osc.start(now);
    osc.stop(now + durationMs / 1000);
  } catch { /* ignore when audio is unavailable */ }
}
function speakCue(text: string) {
  try {
    const synth = typeof window !== "undefined" ? window.speechSynthesis : undefined;
    if (!synth || typeof SpeechSynthesisUtterance === "undefined") return;
    const voices = synth.getVoices?.() ?? [];
    const enVoice = voices.find(v => v.lang.toLowerCase().startsWith("en"));
    synth.cancel();
    const utter = new SpeechSynthesisUtterance(text);
    if (enVoice) utter.voice = enVoice;
    utter.lang = "en-US";
    utter.rate = 0.95;
    utter.volume = 0.85;
    synth.speak(utter);
  } catch { /* ignore when speech synthesis is unavailable */ }
}
const inputStyle = "min-w-0 rounded-md border border-border bg-background px-2.5 py-1.5 text-sm";
const panel = "rounded-xl border border-border bg-card p-5";
const fields = "grid gap-3 sm:grid-cols-2 lg:grid-cols-3";
function Field({ label, children }: { label: string; children: React.ReactNode }) {
  return <label className="grid min-w-0 gap-1.5 text-sm text-muted-foreground"><span>{label}</span>{children}</label>;
}
function loadConfig(): Config {
  try {
    const saved = JSON.parse(localStorage.getItem("lelab.mocopi.settings") || "{}") as Partial<Config>;
    const camera = { ...cameraDefaults, ...saved.camera };
    const wrist_cameras = Object.fromEntries(Object.entries(saved.wrist_cameras ?? {}).map(([side, wrist]) => [
      side, { ...wristDefaults, ...wrist, enabled: wrist.enabled ?? true,
        device: wrist.device === "/dev/video0" && wrist.device === camera.device && wrist.rotation === undefined ? "" : wrist.device },
    ]));
    const rawIk = !saved.ik_mode || saved.ik_mode === "default" ? fallback.ik_mode : saved.ik_mode;
    const migrated = localStorage.getItem("lelab.mocopi.ik_default_v2");
    const ik_mode = !migrated && rawIk === "hand-6dof" ? fallback.ik_mode : rawIk;
    if (!migrated) localStorage.setItem("lelab.mocopi.ik_default_v2", "1");
    const convMigrated = localStorage.getItem("lelab.mocopi.conversion_default_v2");
    const conversion = !convMigrated && (!saved.conversion || saved.conversion === "batch")
      ? fallback.conversion
      : (saved.conversion || fallback.conversion);
    if (!convMigrated) localStorage.setItem("lelab.mocopi.conversion_default_v2", "1");
    return { ...fallback, ...saved, camera, wrist_cameras, ik_mode, conversion };
  }
  catch { return fallback; }
}
const keyboardAction = (phase: string, key: string) => {
  if (key === "Escape" && ["recording", "countdown", "resetting", "paused", "validating", "saving", "converting", "preparing"].includes(phase)) return "stop";
  if (key === "ArrowRight" && ["recording", "resetting", "countdown"].includes(phase)) return "next";
  if (key === "ArrowLeft" && phase === "recording") return "rerecord";
  if (key === " " && ["recording", "resetting", "countdown", "paused"].includes(phase)) return phase === "paused" ? "resume" : "pause";
  return null;
};

export default function MocopiRecording() {
  const { baseUrl, fetchWithHeaders } = useApi();
  const navigate = useNavigate();
  const [cfg, setCfg] = useState(loadConfig);
  const [id, setId] = useState(localStorage.getItem("lelab.mocopi.session") || "");
  const [status, setStatus] = useState<Status | null>(null);
  const [sessions, setSessions] = useState<Stored[]>([]);
  const [localDatasets, setLocalDatasets] = useState<LocalDatasetItem[]>([]);
  const [selectedDatasetRepo, setSelectedDatasetRepo] = useState("");
  const [showCalibrationSessions, setShowCalibrationSessions] = useState(false);
  const [episodeReviewRepo, setEpisodeReviewRepo] = useState<string | null>(null);
  const [calibrations, setCalibrations] = useState<Calibration[]>([]);
  const [ports, setPorts] = useState<string[]>([]);
  const [findingPortSide, setFindingPortSide] = useState<"left" | "right" | null>(null);
  const [cameraTestBusy, setCameraTestBusy] = useState(false);
  const [soundCue, setSoundCue] = useState(true);
  const lastCueRef = useRef<{ phase?: string; tick?: number }>({});
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [pivotOpen, setPivotOpen] = useState(false);
  const tableCalibration = useRef<HTMLDetailsElement>(null);
  const [calibrationJob, setCalibrationJob] = useState({
    command: "cad", side: "left", pivot_mode: "mocopi" as "strict" | "mocopi", max_contact_mm: "",
    closed_cad_deg: "", view_mapping: "", fit: "", validation: "", recipe: "", measurement: "",
  });
  const [jobId, setJobId] = useState("");
  const [jobPollNonce, setJobPollNonce] = useState(0);
  const [job, setJob] = useState<JobState | null>(null);
  const [compareRunning, setCompareRunning] = useState<{ attempt: number; modes: string[]; startedAt: number } | null>(null);
  const [compareElapsedSec, setCompareElapsedSec] = useState(0);
  const [compareByAttempt, setCompareByAttempt] = useState<Record<number, { jobId: string; result: CompareJobResult }>>({});
  const compareAttemptRef = useRef<number | null>(null);
  const [cubeScene, setCubeScene] = useState("");
  const [checkedCube, setCheckedCube] = useState<{ paths: string; setup: CubeSetup } | null>(null);
  const [markError, setMarkError] = useState<{ session: string; attempt: number; message: string } | null>(null);
  const [hardwareAttempt, setHardwareAttempt] = useState<number | null>(null);
  const [rebuildRepo, setRebuildRepo] = useState("");
  const [rebuildFollowerRepo, setRebuildFollowerRepo] = useState("");
  const [rebuildAlsoFollower, setRebuildAlsoFollower] = useState(true);
  const [rebuildOverwrite, setRebuildOverwrite] = useState(false);
  const [compareModes, setCompareModes] = useState<string[]>(DEFAULT_COMPARE_IK_MODES);
  const rebuildCardRef = useRef<HTMLDivElement>(null);
  const compareSectionRef = useRef<HTMLDivElement>(null);
  const [selectedTakes, setSelectedTakes] = useState<number[]>([]);
  const [episode, setEpisode] = useState<EpisodeDetail | null>(null);
  const [playbackTake, setPlaybackTake] = useState<number | null>(null);
  const [editingTake, setEditingTake] = useState<number | null>(null);
  const [studioOpen, setStudioOpen] = useState(false);
  const [studioAttempt, setStudioAttempt] = useState<number | null>(null);
  const [followerOptions, setFollowerOptions] = useState<FollowerExportOptions | null>(null);
  const [exportSourceRepo, setExportSourceRepo] = useState("");
  const [exportOutputRepo, setExportOutputRepo] = useState("");
  const [exportMapping, setExportMapping] = useState("");
  const [exportLimits, setExportLimits] = useState("");
  const [exportOverwrite, setExportOverwrite] = useState(false);
  const [exportConversionMode, setExportConversionMode] = useState<"mapped_ik_bounded" | "mapped_raw" | "identity_raw">("mapped_ik_bounded");
  function openStudio(attempt?: number | null) {
    if (attempt !== undefined) setStudioAttempt(attempt);
    setStudioOpen(true);
    window.setTimeout(() => {
      document.getElementById("tracking-studio-panel")?.scrollIntoView?.({ behavior: "smooth" });
    }, 50);
  }
  const reviewEpisode = useCallback((repoId: string, index: number) => {
    setEpisodeReviewRepo(repoId);
    void getEpisode(baseUrl, fetchWithHeaders, repoId, index)
      .then(setEpisode).catch(e => setError(e.message));
  }, [baseUrl, fetchWithHeaders]);
  const [calibrationData, setCalibrationData] = useState<unknown>(null);

  const api = useCallback(async <T,>(path: string, body?: unknown, method?: "GET" | "POST" | "DELETE"): Promise<T> => {
    const reqMethod = method ?? (body === undefined ? "GET" : "POST");
    const init = reqMethod === "GET" && body === undefined
      ? undefined
      : {
          method: reqMethod,
          ...(body !== undefined ? { headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {}),
        };
    const response = await fetchWithHeaders(baseUrl + path, init);
    const result = await response.json();
    if (!response.ok) throw new Error(typeof result.detail === "string" ? result.detail : JSON.stringify(result.detail));
    return result as T;
  }, [baseUrl, fetchWithHeaders]);
  const root = "/mocopi-recording";
  const refreshPorts = useCallback(async () => {
    try {
      const r = await api<{ ports: ({ port?: string; device?: string } | string)[]; by_id?: Record<string, string> }>(
        root + "/serial-ports",
      );
      const list = filterSelectableSerialPorts(
        r.ports.map(p => typeof p === "string" ? p : p.port ?? p.device ?? "").filter(Boolean),
      );
      setPorts(list);
      return { ports: list, byId: r.by_id ?? {} };
    } catch (e) {
      setError((e as Error).message);
      return { ports: [] as string[], byId: {} as Record<string, string> };
    }
  }, [api]);
  const refresh = useCallback(() => {
    void api<Stored[]>(root + "/sessions").then(rows => {
      if (Array.isArray(rows)) setSessions(rows);
    }).catch(e => setError(e.message));
    void api<LocalDatasetItem[]>("/datasets?scope=local")
      .then(rows => {
        if (!Array.isArray(rows)) return;
        setLocalDatasets(rows);
        setSelectedDatasetRepo(prev => (prev && rows.some(r => r.repo_id === prev) ? prev : rows[0]?.repo_id ?? ""));
      })
      .catch(() => {});
    void api<Calibration[]>(root + "/calibrations").then(setCalibrations).catch(e => setError(e.message));
    void api<FollowerExportOptions>(root + "/follower-export/options").then(opts => {
      const mappings = opts?.mappings ?? [];
      const datasets = opts?.kinematic_datasets ?? [];
      setFollowerOptions({ mappings, limits: opts?.limits ?? [], kinematic_datasets: datasets });
      setExportMapping(prev => prev || mappings.find(m => m.verified)?.name || mappings[0]?.name || "");
      setExportSourceRepo(prev => prev || datasets[0]?.repo_id || "");
    }).catch(() => {});
    void refreshPorts();
  }, [api, refreshPorts]);
  useEffect(refresh, [refresh]);
  useEffect(() => { localStorage.setItem("lelab.mocopi.settings", JSON.stringify(cfg)); }, [cfg]);
  useEffect(() => {
    localStorage.setItem("lelab.mocopi.session", id);
    setEpisode(null);
    setEpisodeReviewRepo(null);
    setPlaybackTake(null);
    setEditingTake(null);
    setSelectedTakes([]);
    setHardwareAttempt(null);
    setJobId("");
    setJob(null);
    setCompareRunning(null);
    setCompareByAttempt({});
    if (!id) return;
    let stopped = false;
    void api<Status>(root + "/sessions/" + id)
      .then(next => { if (!stopped) setStatus(next); })
      .catch(e => {
        if (stopped) return;
        const msg = String(e);
        if (msg.includes("Unknown recording")) {
          setId("");
          setStatus(null);
          return;
        }
        setError(msg);
      });
    return () => { stopped = true; };
  }, [api, id]);
  const activeSession = Boolean(id && status?.id === id && status.recording_active);
  useEffect(() => {
    if (!activeSession) return;
    let stopped = false;
    let pending = false;
    const poll = async () => {
      if (pending) return;
      pending = true;
      try {
        const next = await api<Status>(root + "/sessions/" + id);
        if (!stopped) setStatus(next);
      } catch (e) { if (!stopped) setError(String(e)); }
      finally { pending = false; }
    };
    const interval = window.setInterval(poll, 350);
    return () => { stopped = true; window.clearInterval(interval); };
  }, [activeSession, api, id]);
  useEffect(() => {
    if (!compareRunning) {
      setCompareElapsedSec(0);
      return;
    }
    const timer = window.setInterval(() => {
      setCompareElapsedSec(Math.max(0, Math.round((Date.now() - compareRunning.startedAt) / 1000)));
    }, 1000);
    return () => window.clearInterval(timer);
  }, [compareRunning]);
  useEffect(() => {
    if (!jobId) return;
    const interval = window.setInterval(() => {
      void api<JobState>(root + "/jobs/" + jobId).then(next => {
        setJob(next);
        if (next.status !== "running") {
          window.clearInterval(interval);
          if (next.status === "completed") {
            const cmp = next.result as CompareJobResult | undefined;
            if (cmp && (cmp.metrics || cmp.compare_view_file)) {
              const attemptIdx = cmp.attempt ?? next.attempt ?? compareAttemptRef.current ?? 0;
              setCompareByAttempt(old => ({ ...old, [attemptIdx]: { jobId, result: cmp } }));
            }
          }
          compareAttemptRef.current = null;
          setCompareRunning(null);
          refresh();
        }
      }).catch(e => {
        setError(e.message);
        compareAttemptRef.current = null;
        setCompareRunning(null);
      });
    }, 450);
    return () => window.clearInterval(interval);
  }, [api, jobId, jobPollNonce, refresh]);

  function set<K extends keyof Config>(key: K, value: Config[K]) {
    setCfg(old => ({ ...old, [key]: value }));
  }
  const run = useCallback(async (path: string, body: unknown, useJob = false) => {
    setBusy(true); setError("");
    try {
      const result = await api<Status>(root + path, body);
      if (useJob) {
        setJob({ status: "running" });
        setJobId(result.id);
        setJobPollNonce(n => n + 1);
      }
      else { setId(result.id); setStatus(result); refresh(); }
      return result;
    } catch (e) {
      setError((e as Error).message);
      setCompareRunning(null);
    }
    finally { setBusy(false); }
  }, [api, refresh]);
  useEffect(() => {
    if (status?.dataset?.repo_id) {
      setExportSourceRepo(status.dataset.repo_id);
      setExportOutputRepo(prev => prev && prev.startsWith(status.dataset!.repo_id) ? prev : `${status.dataset!.repo_id}-follower`);
    }
  }, [status?.dataset]);
  const phase = status?.current_phase;
  const visibleSessions = sessions.filter(s => showCalibrationSessions || !s.settings.raw_only || s.id === id);
  const allDatasetChoices = (() => {
    const merged = new Map<string, { repo_id: string; episodes?: number; isKinematic: boolean }>();
    const kinSet = new Set<string>();
    for (const ds of followerOptions?.kinematic_datasets ?? []) {
      kinSet.add(ds.repo_id);
      merged.set(ds.repo_id, { repo_id: ds.repo_id, episodes: ds.total_episodes, isKinematic: true });
    }
    for (const ds of localDatasets) {
      if (!merged.has(ds.repo_id)) merged.set(ds.repo_id, { repo_id: ds.repo_id, isKinematic: kinSet.has(ds.repo_id) });
    }
    return Array.from(merged.values());
  })();
  const effectiveSelectedDataset = selectedDatasetRepo || allDatasetChoices[0]?.repo_id || "";
  const { usable: usableTakes, discarded: discardedTakes } = partitionSessionTakes(status?.episodes);
  const episodeLabelByAttempt = Object.fromEntries([
    ...usableTakes.map(item => [item.row.attempt, item.label]),
    ...discardedTakes.map(item => [item.row.attempt, item.label]),
  ]) as Record<number, string>;
  const eligibleTakes = usableTakes.map(item => item.row.attempt);
  const startCompareAttempt = useCallback((attemptIdx: number) => {
    const chosenModes = status?.settings.mode === "human-gripper" ? compareModes : [];
    compareAttemptRef.current = attemptIdx;
    setCompareRunning({ attempt: attemptIdx, modes: chosenModes, startedAt: Date.now() });
    void run("/sessions/" + id + "/evaluation/run", {
      command: "compare",
      attempt: attemptIdx,
      include_temporal: true,
      ...(status?.settings.mode === "human-gripper" ? { modes: compareModes } : {}),
    }, true);
  }, [compareModes, id, run, status?.settings.mode]);
  const renderCompareViewer = (cmp: CompareJobResult, targetJobId: string, viewKey?: string) => (
    <IkCompareViewer
      key={viewKey ?? targetJobId}
      api={api}
      baseUrl={baseUrl}
      sessionId={id}
      artifactBase={baseUrl + root + "/jobs/" + targetJobId + "/files/"}
      compareViewPath={cmp.compare_view_file ? `${root}/jobs/${targetJobId}/files/${cmp.compare_view_file}` : undefined}
      comparison={cmp}
      selectedIkMode={cfg.ik_mode}
      episodeLabel={cmp.attempt != null ? episodeLabelByAttempt[cmp.attempt] : undefined}
      onAdoptMode={mode => {
        set("ik_mode", mode);
        if (!rebuildRepo.trim() && status?.settings.repo_id) {
          setRebuildRepo(`${status.settings.repo_id}-${mode}`);
        }
        if (!selectedTakes.length && eligibleTakes.length) {
          setSelectedTakes(eligibleTakes);
        }
        rebuildCardRef.current?.scrollIntoView?.({ behavior: "smooth" });
      }}
      onOpenEditor={(attemptIdx, mode) => {
        set("ik_mode", mode);
        setEditingTake(attemptIdx);
      }}
    />
  );
  const effectiveRebuildFollowerRepo = rebuildFollowerRepo.trim() || (rebuildRepo.trim() ? `${rebuildRepo.trim()}-follower` : "");
  const effectiveExportSource = exportSourceRepo || status?.dataset?.repo_id || "";
  const effectiveExportOut = exportOutputRepo || (effectiveExportSource ? `${effectiveExportSource}-follower` : "");
  const selectedMark = phase === "recording" ? status?.settings.reference_points?.[status.reference_index] : undefined;
  const remainingSec = status?.remaining_s != null ? Math.ceil(status.remaining_s) : null;
  useEffect(() => {
    if (!soundCue || !phase) {
      lastCueRef.current = { phase };
      return;
    }
    const prev = lastCueRef.current;
    if (phase === "completed" && prev.phase && prev.phase !== "completed") {
      playCueTone(784, 140);
      window.setTimeout(() => playCueTone(1046, 200), 150);
      speakCue("Recording complete");
      lastCueRef.current = { phase };
      return;
    }
    if (!status?.recording_active) {
      lastCueRef.current = { phase };
      return;
    }
    if (prev.phase !== phase) {
      if (phase === "recording") {
        playCueTone(880, 140);
        window.setTimeout(() => playCueTone(1175, 180), 140);
        speakCue("Start");
      } else if (phase === "countdown") {
        playCueTone(523, 120);
        window.setTimeout(() => playCueTone(659, 140), 130);
        speakCue("Ready pose");
      } else if (phase === "resetting") {
        playCueTone(440, 120);
        window.setTimeout(() => playCueTone(523, 150), 130);
        speakCue("Reset table");
      } else if (prev.phase === "recording" && (phase === "validating" || phase === "saving")) {
        playCueTone(520, 100);
        window.setTimeout(() => playCueTone(660, 140), 120);
      }
      lastCueRef.current = { phase, tick: undefined };
    }
    if ((phase === "countdown" || phase === "resetting") && remainingSec != null && remainingSec >= 1 && remainingSec <= 3) {
      if (lastCueRef.current.tick !== remainingSec) {
        lastCueRef.current = { phase, tick: remainingSec };
        playCueTone(660, 90);
      }
    }
  }, [phase, remainingSec, soundCue, status?.recording_active]);
  useEffect(() => {
    if (!id || !phase || pivotOpen) return;
    const keydown = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement;
      if (event.repeat || event.ctrlKey || event.metaKey ||
          target?.closest("input, textarea, select, button, [contenteditable], [role='textbox']")) return;
      const action = keyboardAction(phase, event.key);
      if (action === "next" && selectedMark) return;
      if (action) { event.preventDefault(); void run("/sessions/" + id + "/" + action, {}); }
    };
    window.addEventListener("keydown", keydown);
    return () => window.removeEventListener("keydown", keydown);
  }, [id, phase, pivotOpen, run, selectedMark]);
  function start() {
    try {
      if (cfg.mode === "mujoco") {
        const { park, calibration, source_ip, side, obstacles, cube_scene, ...rest } = cfg;
        void run("/start", { ...rest, reference_id: "virtual", reference_points: [], fake: false, trim_end_s: 0,
          camera: { ...cameraDefaults, device: "simulation", fps: cfg.fps }, grippers: {}, wrist_cameras: {} });
        return;
      }
      const marks = cfg.reference_points.trim().split("\n").filter(Boolean).map(row => {
        const [side, ...xyz] = row.trim().split(/[\s,]+/);
        if (!["left", "right"].includes(side) || xyz.length !== 3 || xyz.some(value => !Number.isFinite(Number(value)))) {
          throw new Error("Enter each reference mark as: left X Y Z, in metres.");
        }
        return { side, robot_point_m: xyz.map(Number) };
      });
      const { park, calibration, source_ip, side, obstacles, cube_scene, ...rest } = cfg;
      void run("/start", { ...rest, calibration: calibration || null, obstacles: obstacles.trim() || null,
        cube_scene: cfg.mode === "human-gripper" ? cube_scene.trim() || null : null,
        source_ip: source_ip || null, side: side || null, park: side ? park.trim().split(/\s+/).map(Number) : null,
        reference_points: marks });
    } catch (e) { setError((e as Error).message); }
  }
  function captureCalibrationTake(options?: {
    task: string; referenceId: string; seconds: number; side: "left" | "right"; pivotMode?: "strict" | "mocopi";
  }) {
    const { park, calibration, source_ip, side, obstacles, cube_scene, ...rest } = cfg;
    return run("/start", { ...rest, mode: "mocopi", raw_only: true, repo_id: "local/calibration-raw",
      num_episodes: 1, trim_end_s: 0, resume_dataset: false, grippers: {}, reference_points: [],
      source_ip: source_ip || null, ...(options && {
        task: options.task, reference_id: options.referenceId, episode_time_s: options.seconds, side: options.side,
        countdown_s: 3, reset_time_s: 0, preview: false, fake: cfg.mode === "mocopi" && cfg.fake,
        ...(options.pivotMode ? { pivot_mode: options.pivotMode } : {}),
      }) });
  }
  const cubePaths = JSON.stringify([cfg.side, cfg.obstacles, cfg.cube_scene]);
  async function checkCubeSetup() {
    setBusy(true);
    setCheckedCube(null);
    setError("");
    try {
      const setup = await api<CubeSetup>(root + "/cube-setup/check", {
        side: cfg.side, obstacles: cfg.obstacles.trim(), scene: cfg.cube_scene.trim(),
      });
      setCheckedCube({ paths: cubePaths, setup });
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  async function markContact() {
    if (!status || !selectedMark) return;
    setBusy(true);
    setMarkError(null);
    try {
      setStatus(await api<Status>(root + "/sessions/" + id + "/mark", {}));
    } catch (e) {
      setMarkError({ session: id, attempt: status.attempted_episodes, message: (e as Error).message });
    } finally { setBusy(false); }
  }
  function openPivotGuide() {
    setError("");
    setPivotOpen(true);
  }
  async function deleteSessionById(targetId: string) {
    if (!targetId || isRunning || busy) return;
    const target = sessions.find(s => s.id === targetId);
    const label = target ? formatSessionOptionLabel(target) : targetId;
    if (typeof window !== "undefined" && !window.confirm(`この収録セッションを削除しますか？（作成済み LeRobotDataset は削除されません）\n${label}`)) {
      return;
    }
    setBusy(true);
    setError("");
    try {
      await api<{ deleted: string }>(`${root}/sessions/${targetId}`, undefined, "DELETE");
      setSessions(old => old.filter(s => s.id !== targetId));
      if (id === targetId) {
        setId("");
        setStatus(null);
      }
      refresh();
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusy(false);
    }
  }
  const control = (name: string) => void run("/sessions/" + id + "/" + name, {});
  const calibrationFields = {
    cad: ["closed_cad_deg", "view_mapping"], pivot: ["fit", "validation"], calibrate: ["recipe", "fit", "validation", "closed_cad_deg", "view_mapping"], rigidity: ["measurement"],
  }[calibrationJob.command] ?? [];
  const savedGripperEndpoints = !calibrationJob.closed_cad_deg.trim();
  const selectedCalibration = calibrations.find(cal => cal.path === cfg.calibration);
  const recordingCalibration = calibrations.find(cal =>
    cal.gripper_closure_for && cal.gripper_closure_for === selectedCalibration?.calibration_id
  ) ?? selectedCalibration;
  const gripperInvertDefaults = recordingCalibration?.gripper_invert_default;
  const workingClosedCounts = recordingCalibration?.working_closed_counts ?? {};
  const captureCalibration = calibrations.find(cal => cal.path === status?.settings.calibration);
  const playbackClosure = calibrations.find(cal =>
    cal.gripper_closure_for && cal.gripper_closure_for === captureCalibration?.calibration_id
  );
  const playbackCalibrations = status?.settings.mode === "human-gripper" ? calibrations
    .filter(cal => cal.path !== status.settings.calibration
      && cal.world.reference_id === status.settings.reference_id
      && cal.evidence === (status.settings.fake ? "fake" : "real")
      && (status.settings.side ? cal.sides.includes(status.settings.side) : cal.sides.length === 2))
    .map(cal => {
      const label = cal.gripper_closure_for ? "閉じ位置補正" : cal.manual_offset ? "Pivot なし（手入力）" : "保存済みの校正";
      return { path: cal.path, label: `${label} · ${cal.calibration_id.slice(0, 8)}` };
    })
    : [];
  const changeCamera = (role: ManagedCameraRole, camera: Camera) => setCfg(old => role === "head"
    ? { ...old, camera }
    : { ...old, wrist_cameras: { ...old.wrist_cameras, [role === "wrist_left" ? "left" : "right"]: camera } });
  const seedCameras = useCallback((defaults: Partial<Record<ManagedCameraRole, Camera>>, overwrite: boolean) => {
    setCfg(old => {
      const wrists = { ...old.wrist_cameras };
      for (const side of ["left", "right"] as const) {
        const preset = defaults[side === "left" ? "wrist_left" : "wrist_right"];
        if (preset && (overwrite || !wrists[side])) wrists[side] = { ...wristDefaults, ...preset };
      }
      return {
        ...old, wrist_cameras: wrists,
        camera: defaults.head && (overwrite || (!old.camera.device && old.camera.enabled))
          ? { ...cameraDefaults, ...defaults.head } : old.camera,
      };
    });
  }, []);
  const preview = status?.preview;
  const [virtualTargets, setVirtualTargets] = useState<number[]>(Array(16).fill(0));
  function setVirtualTarget(index: number, value: number) {
    const targets = virtualTargets.map((joint, i) => i === index ? value : joint);
    setVirtualTargets(targets);
    void api(root + "/sessions/" + id + "/target/set", targets).catch(e => setError(e.message));
  }
  const isRunning = Boolean(status?.recording_active);
  const busySetup = isRunning || busy;
  return (
    <main className="mx-auto max-w-[1500px] space-y-5 px-5 py-7 lg:px-9">
      <header className="flex flex-wrap items-end justify-between gap-3">
        <div><Link to="/" className="text-sm text-muted-foreground hover:underline">← LeLab（ホームへ戻る）</Link>
          <h1 className="mt-2 text-3xl font-semibold tracking-tight">Recording（データ収録）</h1>
          <p className="text-sm text-muted-foreground">Dual Scorpion With Camera · Simulation preview（カメラ付モデル・シミュレーション確認）</p></div>
        <div className="flex flex-wrap gap-2">
          {cfg.mode !== "mujoco" && <Button variant="outline" onClick={openPivotGuide}>机上校正ガイド（TCP定規実測）</Button>}
          <Button
            type="button"
            variant="outline"
            aria-expanded={studioOpen}
            onClick={() => {
              if (studioOpen) setStudioOpen(false);
              else openStudio();
            }}
          >
            {studioOpen ? "AprilTag・IMU・新IK スタジオを閉じる" : "AprilTag・IMU・新IK スタジオ"}
          </Button>
          <div className="rounded-lg border px-3 py-2 text-sm">Simulation preview · Capture does not move the robot（プレビューのみ・収録中に実機は動きません）</div>
        </div>
      </header>
      <TablePivotWizard open={pivotOpen} setOpen={setPivotOpen} initialSide={cfg.side === "left" ? "left" : "right"}
        initialMode="stationary" defaultPivotProfile="mocopi" defaultDeskMode="neutral_pose" defaultOffsetMode="manual"
        initialReference={cfg.reference_id} api={api} baseUrl={baseUrl} status={status}
        blocked={busySetup || cameraTestBusy || job?.status === "running"} captureError={error}
        capture={captureCalibrationTake} stop={() => control("stop")}
        tracking={{
          host: cfg.host,
          port: cfg.port,
          source_ip: cfg.source_ip,
          tracking_mode: cfg.tracking_mode,
          sensor_id: cfg.side ? cfg.grippers[cfg.side]?.sensor_id : undefined,
          mount_id: cfg.side ? cfg.grippers[cfg.side]?.mount_id : undefined,
          motor_calibration: cfg.side ? cfg.grippers[cfg.side]?.motor_calibration : undefined,
          grippers: {
            left: cfg.grippers.left,
            right: cfg.grippers.right,
          },
        }}
        applyCalibration={applied => {
          setCfg(old => {
            const calibratedSides = applied.sides?.length ? applied.sides : [applied.side];
            const nextGrippers = { ...old.grippers };
            for (const s of calibratedSides) {
              const current = nextGrippers[s] ?? { port: "", motor_calibration: "", sensor_id: "", mount_id: "" };
              const motorCal = applied.motorCalibrationPaths?.[s]
                || (s === applied.side ? applied.motorCalibrationPath : undefined)
                || "";
              nextGrippers[s] = {
                ...current,
                motor_calibration: current.motor_calibration || motorCal,
                sensor_id: current.sensor_id || (s === applied.side ? applied.sensorId : `mocopi-${s}-wrist`),
                mount_id: current.mount_id || applied.mountId,
              };
            }
            return {
              ...old,
              mode: "human-gripper",
              side: calibratedSides.length > 1 ? "" : calibratedSides[0],
              calibration: applied.calibrationPath,
              reference_id: applied.referenceId,
              reference_points: applied.referencePoints,
              grippers: nextGrippers,
            };
          });
          refresh();
        }}
        continueCalibration={(side, reference, fit, validation, pivotProfile) => {
          setCfg(old => ({ ...old, mode: "human-gripper", side, reference_id: reference }));
          setCalibrationJob(old => ({
            ...old,
            command: "calibrate",
            side,
            fit,
            validation,
            pivot_mode: pivotProfile ?? "mocopi",
            max_contact_mm: pivotProfile === "mocopi" ? "50" : "",
            closed_cad_deg: "",
            view_mapping: "",
          }));
          const form = tableCalibration.current;
          if (form) { form.open = true; form.scrollIntoView({ block: "start" }); }
        }} />
      {(() => {
        const errInfo = formatSessionError(error || status?.error);
        if (!errInfo) return null;
        return (
          <div role="alert" className="space-y-1 rounded-lg border border-red-500/40 bg-red-500/10 p-3 text-sm text-red-300">
            <p className="font-medium">{errInfo.message}</p>
            {errInfo.hint && <p className="text-xs text-red-200/90">{errInfo.hint}</p>}
          </div>
        );
      })()}
      <section className={panel + " space-y-3"}>
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h2 className="text-base font-semibold">Dataset / 保存済み収録データの選択</h2>
          {status && (
            <span className="text-xs text-muted-foreground">
              選択中: <code className="rounded bg-muted px-1">{status.settings.repo_id}</code> · 有効 {usableTakes.length}本
              {discardedTakes.length > 0 ? ` · 対象外 ${discardedTakes.length}件` : ""}
            </span>
          )}
        </div>
        <div className="grid gap-4 lg:grid-cols-2">
          <div className="space-y-2 rounded-lg border border-border/70 p-3">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="text-xs font-medium text-muted-foreground">
                ① 収録済みセッション（IK比較・動画カット・Dataset出力対象）
              </span>
              <label className="flex items-center gap-1 text-[11px] text-muted-foreground">
                <input
                  type="checkbox"
                  checked={showCalibrationSessions}
                  onChange={e => setShowCalibrationSessions(e.target.checked)}
                />
                校正用データ (calibration-raw) も表示
              </label>
            </div>
            <div className="flex flex-wrap items-center gap-2">
              <select
                aria-label="Recover recording"
                className={inputStyle + " min-w-0 flex-1"}
                value={id}
                onChange={e => {
                  setStatus(null);
                  setId(e.target.value);
                }}
              >
                <option value="">収録済みデータセット／セッションを選択…</option>
                {visibleSessions.map(s => (
                  <option key={s.id} value={s.id}>
                    {formatSessionOptionLabel(s)}
                  </option>
                ))}
              </select>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={!id || isRunning || busy}
                onClick={() => void deleteSessionById(id)}
              >
                削除
              </Button>
            </div>
          </div>
          <div className="space-y-2 rounded-lg border border-border/70 p-3">
            <span className="block text-xs font-medium text-muted-foreground">
              ② 出力済み LeRobotDataset（確認・編集・ACT学習・追記）
            </span>
            <div className="flex flex-wrap items-center gap-2">
              <select
                aria-label="Select local dataset"
                className={inputStyle + " min-w-0 flex-1"}
                value={effectiveSelectedDataset}
                onChange={e => {
                  const nextRepo = e.target.value;
                  setSelectedDatasetRepo(nextRepo);
                  if (followerOptions?.kinematic_datasets.some(k => k.repo_id === nextRepo)) {
                    setExportSourceRepo(nextRepo);
                    setExportOutputRepo(nextRepo ? `${nextRepo}-follower` : "");
                  }
                }}
              >
                <option value="">ローカルの LeRobotDataset を選択…</option>
                {allDatasetChoices.map(ds => (
                  <option key={ds.repo_id} value={ds.repo_id}>
                    {ds.repo_id}
                    {ds.episodes != null ? ` · ${ds.episodes}話` : ""}
                    {ds.isKinematic ? " · CAD基準" : ""}
                  </option>
                ))}
              </select>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={!effectiveSelectedDataset}
                onClick={() => reviewEpisode(effectiveSelectedDataset, 0)}
              >
                映像・グラフ再生
              </Button>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={!effectiveSelectedDataset}
                onClick={() => navigate(`/edit-dataset?dataset=${encodeURIComponent(effectiveSelectedDataset)}`)}
              >
                編集 (/edit-dataset)
              </Button>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={!effectiveSelectedDataset}
                onClick={() => navigate("/training", { state: { datasetRepoId: effectiveSelectedDataset } })}
              >
                学習へ (/training)
              </Button>
              <Button
                type="button"
                size="sm"
                variant="ghost"
                disabled={!effectiveSelectedDataset || busySetup}
                onClick={() => set("repo_id", effectiveSelectedDataset)}
              >
                保存名に反映
              </Button>
            </div>
          </div>
        </div>
      </section>
      <div className="grid items-start gap-5 xl:grid-cols-[minmax(370px,0.85fr)_minmax(0,1.15fr)]">
        <fieldset disabled={busySetup} className={panel + " min-w-0 space-y-4"}>
          <h2 className="text-lg font-semibold">Recording settings（録画設定）</h2>
          <Field label="Recording mode（録画モード）">
            <select className={inputStyle} value={cfg.mode} onChange={e => e.target.value === "leader" ? navigate("/") : set("mode", e.target.value as Mode)}>
              <option value="leader">Leader / Follower（リーダー／フォロワー遠隔操作）</option><option value="mocopi">Mocopi（Mocopi 単体）</option>
              <option value="human-gripper">Mocopi + HumanGripper（人間グリッパー収録）</option><option value="mujoco">MuJoCo Simulation（仮想シミュレーション収録）</option>
            </select>
          </Field>
          <Field label="Task（タスク指示文）"><input className={inputStyle} value={cfg.task} onChange={e => set("task", e.target.value)} /></Field>
          <Field label="Dataset Repo ID（データセット保存名）">
            <input className={inputStyle} list="mc-local-datasets" value={cfg.repo_id} onChange={e => set("repo_id", e.target.value)} />
          </Field>
          <datalist id="mc-local-datasets">
            {allDatasetChoices.map(ds => (
              <option key={ds.repo_id} value={ds.repo_id} />
            ))}
          </datalist>
          <div className={fields}>{([
            ["num_episodes", "Episodes（目標エピソード数）"], ["episode_time_s", "Episode time (s)（1テイク最大秒数）"], ["reset_time_s", "Reset time (s)（環境リセット待機秒）"],
            ["countdown_s", "Initial countdown (s)（開始前待ち秒）"], ["fps", "Dataset FPS（記録フレームレート）"],
          ] as const).map(([key, title]) => <Field key={key} label={title}><input className={inputStyle} type="number" step="any"
            value={cfg[key]} onChange={e => set(key, Number(e.target.value))} /></Field>)}</div>
          {cfg.mode !== "mujoco" && <Field label="Exclude last seconds on timeout (s)（タイムアウト時・末尾カット秒数）">
            <input className={inputStyle} type="number" min={0} step="0.1" value={cfg.trim_end_s}
              onChange={e => set("trim_end_s", Number(e.target.value))} />
            <span className="text-xs">0 は全区間を保持。Next Episode（→キー）を押した場合はその時点までを保存します（後で動画エディタでも編集可能）。</span>
          </Field>}
          <div className="flex flex-wrap gap-3 text-sm">
            <label><input className="mr-1" type="checkbox" checked={cfg.preview} onChange={e => set("preview", e.target.checked)} /> Preview（リアルタイム3D・映像プレビュー）</label>
            <label><input className="mr-1" type="checkbox" checked={soundCue} onChange={e => setSoundCue(e.target.checked)} /> Voice/Beep cues（環境リセット・開始音声合図）</label>
            {cfg.mode !== "mocopi" && <label><input className="mr-1" type="checkbox" checked={cfg.resume_dataset} onChange={e => set("resume_dataset", e.target.checked)} /> Resume Dataset（既存データセットへ追記）</label>}
            {cfg.mode === "mocopi" && <label><input className="mr-1" type="checkbox" checked={cfg.fake} onChange={e => set("fake", e.target.checked)} /> Fake inputs（テスト用ダミー入力）</label>}
          </div>
          {cfg.mode === "human-gripper" && <>
            <Field label="Calibration JSON（校正JSONファイル）">
              <input list="mc-calibrations" className={inputStyle} value={cfg.calibration} onChange={e => {
                const found = calibrations.find(c => c.path === e.target.value);
                setCfg(old => ({ ...old, calibration: e.target.value, reference_id: found?.world.reference_id ?? old.reference_id }));
              }} />
            </Field>
            <datalist id="mc-calibrations">{calibrations.map(c => <option key={c.path} value={c.path}>
              {c.sides.join(" / ")} · {c.evidence}{c.gripper_closure_for ? " · 閉じ位置補正" : ""}
            </option>)}</datalist>
            {Object.keys(workingClosedCounts).length > 0 && <p className="text-xs text-muted-foreground">
              閉じ位置補正を適用 · {["left", "right"]
                .filter(side => workingClosedCounts[side] !== undefined)
                .map(side => `${side === "left" ? "左" : "右"} ${workingClosedCounts[side]}`).join(" / ")}
            </p>}
            <Button type="button" size="sm" variant="outline" disabled={!cfg.calibration} onClick={() =>
              void api(root + "/calibration?path=" + encodeURIComponent(recordingCalibration?.path ?? cfg.calibration))
                .then(setCalibrationData).catch(e => setError(e.message))}>Inspect calibration（校正内容を確認）</Button>
            {calibrationData !== null && <pre className="max-h-60 overflow-auto text-xs">{JSON.stringify(calibrationData, null, 2)}</pre>}
            <div className={fields}>
              <Field label="Active arms（使用する腕）"><select className={inputStyle} value={cfg.side} onChange={e => set("side", e.target.value)}>
                <option value="left">Left（左腕のみ）</option><option value="right">Right（右腕のみ）</option><option value="">Dual（両腕）</option>
              </select></Field>
              <Field label="IK mode（逆運動学ソルバ）"><select className={inputStyle} value={cfg.ik_mode} onChange={e => set("ik_mode", e.target.value)}>
                <option value="trajectory-opt">trajectory-opt（新7軸軌道最適化 · 最良/デフォルト）</option>
                <option value="temporal-7dof">temporal-7dof（連続7軸IK · ジンバル抑制）</option>
                <option value="hand-6dof">hand-6dof（手先の位置と向き6軸）</option>
                <option value="hand-6dof-upper-arm">hand-6dof-upper-arm（上腕姿勢ガイダンス付）</option>
                <option value="collision-aware">collision-aware（衝突回避付7軸）</option>
                <option value="position-only">position-only（手先位置3軸のみ）</option>
              </select></Field>
              <Field label="Conversion（IK変換タイミング）"><select className={inputStyle} value={cfg.conversion} onChange={e => set("conversion", e.target.value)}>
                <option value="defer">Compare &amp; edit first（録画後にIK比較・動画編集してから出力 · おすすめ）</option>
                <option value="batch">Auto convert at end（全テイク収録後に自動変換）</option>
                <option value="episode">Each episode（1テイク毎に変換）</option>
              </select></Field>
            </div>
            {cfg.side && <Field label="Idle arm · 8 CAD degrees（未使用アーム待機角度 8自由度）"><input className={inputStyle} value={cfg.park} onChange={e => set("park", e.target.value)} /></Field>}
            <Field label="World reference ID（基準座標ID）"><input className={inputStyle} value={cfg.reference_id} onChange={e => set("reference_id", e.target.value)} /></Field>
            <Field label="Base reference marks（基準点タッチ座標 · ニュートラル校正なら空欄可）">
              <textarea className={inputStyle} rows={3} placeholder={Array(3).fill(`${cfg.side || "left"} X Y Z`).join("\n")}
                value={cfg.reference_points} onChange={e => set("reference_points", e.target.value)} />
            </Field>
            <Field label="Reference time limit (s)（基準点確認の制限秒）"><input className={inputStyle} type="number" value={cfg.reference_time_s}
              onChange={e => set("reference_time_s", Number(e.target.value))} /></Field>
            <Field label="Static workcell YAML（机・障害物環境YAML）"><input className={inputStyle} value={cfg.obstacles} onChange={e => set("obstacles", e.target.value)} /></Field>
            {cfg.side && <div className="space-y-2 rounded-lg border border-border p-3">
              <Field label="Cube scene YAML (optional)（キューブ配置YAML · 任意）"><input className={inputStyle} value={cfg.cube_scene}
                onChange={e => set("cube_scene", e.target.value)} />
                <span className="text-xs">片腕のCube操作では、実測した机、Cubeの寸法と開始・配置位置を指定します。</span>
              </Field>
              <Button size="sm" variant="outline" disabled={!cfg.obstacles.trim() || !cfg.cube_scene.trim()}
                onClick={() => void checkCubeSetup()}>Check Cube setup（キューブ環境を確認）</Button>
              {checkedCube?.paths === cubePaths && <p role="status" className="text-sm">
                {checkedCube.setup.table_name} · 天板 Z {checkedCube.setup.table_top_m.toFixed(3)} m · 開始 XY ({checkedCube.setup.cube_start_xy_m.join(", ")}) → 配置 XY ({checkedCube.setup.cube_goal_xy_m.join(", ")}) m
              </p>}
            </div>}
          </>}
          {cfg.mode === "mocopi" && <Field label="World reference ID（基準座標ID）"><input className={inputStyle} value={cfg.reference_id} onChange={e => set("reference_id", e.target.value)} /></Field>}
          {cfg.mode !== "mujoco" ? <details className="space-y-4 rounded-lg border p-3">
            <summary className="cursor-pointer text-sm font-medium">Physical cameras（物理カメラ設定）</summary>
            <MocopiCameraSettings api={api} cameras={{ head: cfg.camera, wrist_left: cfg.wrist_cameras.left ?? wristDefaults,
              wrist_right: cfg.wrist_cameras.right ?? wristDefaults }} change={changeCamera} seed={seedCameras}
              fake={cfg.fake && cfg.mode === "mocopi"} fps={cfg.fps} onBusy={setCameraTestBusy} />
          </details> : <p className="text-sm text-muted-foreground">Virtual overview and wrist cameras from MuJoCo.（MuJoCo仮想俯瞰・手首カメラを使用）</p>}
          {cfg.mode !== "mujoco" && <details className="space-y-4 rounded-lg border p-3">
            <summary className="cursor-pointer text-sm font-medium">Devices and tracking（センサー・トラッキング接続設定）</summary>
            <div className="flex flex-wrap gap-2"><Button type="button" size="sm" variant="outline" onClick={() => void refreshPorts()}>List serial ports（シリアルポート再一覧）</Button></div>
            <div className={fields}>
              <Field label="UDP listen IP（Mocopi 受信IP）"><input className={inputStyle} value={cfg.host} onChange={e => set("host", e.target.value)} /></Field>
              <Field label="UDP port（受信ポート番号）"><input className={inputStyle} type="number" value={cfg.port} onChange={e => set("port", Number(e.target.value))} /></Field>
              <Field label="Sender IP (optional)（送信元IP制限 · 任意）"><input className={inputStyle} value={cfg.source_ip} onChange={e => set("source_ip", e.target.value)} /></Field>
              <Field label="Tracking mode（センサー装着モード）"><select className={inputStyle} value={cfg.tracking_mode} onChange={e => set("tracking_mode", e.target.value)}><option value="upper_body">Upper body（上半身モード · 上腕装着）</option><option value="standard">Standard（全身標準モード）</option></select></Field>
            </div>
            {cfg.mode === "human-gripper" && (["left", "right"] as const).map(side => {
              if (cfg.side && cfg.side !== side) return null;
              const gripper: Gripper = cfg.grippers[side] ?? { port: "", motor_calibration: "", sensor_id: "", mount_id: "" };
              const portOptions = gripper.port && !ports.includes(gripper.port) ? [gripper.port, ...ports] : ports;
              const autoInvert = gripperInvertDefaults?.[side];
              return <div key={side} className="space-y-3 border-t pt-3">
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <h3 className="text-sm font-medium">{side === "left" ? "Left (HumanGripper_L)（左手グリッパー）" : "Right (HumanGripper_R)（右手グリッパー）"}</h3>
                  <Button type="button" size="sm" variant="outline" onClick={() => setFindingPortSide(side)}>
                    Find port（ポート自動検出）
                  </Button>
                </div>
                <div className="grid gap-3 sm:grid-cols-2">
                  <Field label="port（シリアルポート）">
                    <select className={inputStyle + " w-full"} value={gripper.port}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, port: e.target.value } })}>
                      <option value="">Select a port (or click Find port)（ポートを選択）</option>
                      {portOptions.map(p => <option key={p} value={p}>{p}</option>)}
                    </select>
                  </Field>
                  <Field label="motor calibration（モーター校正ファイル名）">
                    <input className={inputStyle + " w-full"} value={gripper.motor_calibration}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, motor_calibration: e.target.value } })} />
                  </Field>
                  <Field label="sensor id（センサー識別ID）">
                    <input className={inputStyle + " w-full"} value={gripper.sensor_id}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, sensor_id: e.target.value } })} />
                  </Field>
                  <Field label="mount id（マウント治具ID）">
                    <input className={inputStyle + " w-full"} value={gripper.mount_id}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, mount_id: e.target.value } })} />
                  </Field>
                  <Field label="開閉方向 (Gripper direction)">
                    <select className={inputStyle + " w-full"}
                      value={gripper.invert === undefined ? "auto" : gripper.invert ? "inverted" : "calibrated"}
                      onChange={e => {
                        const direction = e.target.value;
                        set("grippers", { ...cfg.grippers, [side]: {
                          ...gripper, invert: direction === "auto" ? undefined : direction === "inverted",
                        } });
                      }}>
                      <option value="auto">Automatic（自動判定）{autoInvert === undefined ? "" : autoInvert ? " (反転)" : " (校正どおり)"}</option>
                      <option value="calibrated">As calibrated（校正どおり）</option>
                      <option value="inverted">Invert open / close（開閉を反転）</option>
                    </select>
                  </Field>
                </div>
              </div>;
            })}
          </details>}
          <div className="flex flex-wrap items-center gap-2">
            <Button onClick={start} disabled={cameraTestBusy && cfg.mode !== "mujoco"}>Start Recording（録画開始）</Button>
            <label className="flex items-center gap-1.5 text-xs text-muted-foreground">開始前待ち
              <select aria-label="開始前待ち時間" className={inputStyle + " py-1 text-xs"}
                value={[0, 3, 5, 8, 10].includes(cfg.countdown_s) ? String(cfg.countdown_s) : "custom"}
                onChange={e => { if (e.target.value !== "custom") set("countdown_s", Number(e.target.value)); }}>
                <option value="0">0秒</option>
                <option value="3">3秒</option>
                <option value="5">5秒（おすすめ）</option>
                <option value="8">8秒</option>
                <option value="10">10秒</option>
                {![0, 3, 5, 8, 10].includes(cfg.countdown_s) && <option value="custom">{cfg.countdown_s}秒</option>}
              </select>
            </label>
            <label className="flex items-center gap-1 text-xs text-muted-foreground">
              <input type="checkbox" checked={soundCue} onChange={e => setSoundCue(e.target.checked)} />
              合図音
            </label>
          </div>
        </fieldset>
        <div className="space-y-5">
          <section className={panel + " space-y-4"}>
            <div className="flex items-center justify-between gap-2">
              <h2 className="text-lg font-semibold">Episode progress（収録進捗）</h2>
              <span className="rounded-full border bg-muted px-3 py-1 text-xs tracking-wide">{formatPhaseLabel(phase)}</span>
            </div>
            {(() => {
              const errInfo = formatSessionError(status?.error);
              if (!errInfo) return null;
              return (
                <div className="space-y-1 rounded-md border border-red-500/45 bg-red-500/10 px-3 py-2 text-xs text-red-200">
                  <p className="font-semibold text-red-300">デバイス初期化エラー: {errInfo.message}</p>
                  {errInfo.hint && <p>{errInfo.hint}</p>}
                </div>
              );
            })()}
            <div className="grid grid-cols-3 gap-2 md:grid-cols-6">
              {[
                ["Episode（進行）", status ? status.current_episode + "/" + status.total_episodes : "—"],
                ["Attempted（試行）", status?.attempted_episodes ?? 0], ["Saved（保存）", status?.saved_episodes ?? 0],
                ["Rejected（除外/編集待ち）", status?.rejected_episodes ?? 0], ["Converted（変換済）", status?.converted_episodes ?? 0],
                ["Failed（失敗）", status?.failed_episodes ?? 0],
              ].map(([name, amount]) => <div key={name} className="rounded-lg border p-2"><p className="text-xs text-muted-foreground">{name}</p><p className="text-xl tabular-nums">{amount}</p></div>)}
            </div>
            {status && (
              <p className="text-xs text-muted-foreground">
                Saved（合格保存数）が目標 {status.total_episodes} 件（1〜{status.total_episodes}、0始まりではありません）になるまで繰り返します。やり直し（←）や同期失敗テイクは Saved に含まれず Attempted（試行数）だけ増えます。
              </p>
            )}
            <div className="flex flex-wrap gap-4 text-sm text-muted-foreground">
              {status?.remaining_s != null && <span>Remaining（残り） {status.remaining_s.toFixed(1)} s</span>}
              {status && <span>Disk free（空き容量） {(status.disk_free_bytes / 1e9).toFixed(1)} GB</span>}
              <span>Right（→ 次へ） / Left（← やり直し） / Esc（中止） · Space（一時停止）</span>
            </div>
            {status && status.disk_free_bytes < 2e9 && (
              <p role="status" className="rounded border border-amber-500/50 bg-amber-500/10 px-3 py-2 text-xs text-amber-200">
                ディスク空き容量が残りわずかです（{(status.disk_free_bytes / 1e9).toFixed(2)} GB）。容量不足になると録画やデータセット変換が停止するため、不要なセッションやキャッシュを整理してください。
              </p>
            )}
            {isRunning && (phase === "preparing" || phase === "countdown" || phase === "resetting" || phase === "paused" || (phase === "recording" && !selectedMark)) && (
              <div role="status" aria-live="polite" className={`rounded-md border px-3 py-2.5 text-sm ${
                phase === "recording"
                  ? "border-emerald-600/50 bg-emerald-600/10"
                  : phase === "countdown" || phase === "resetting"
                    ? "border-amber-500/60 bg-amber-500/10"
                    : "border-border bg-muted/40"
              }`}>
                {phase === "preparing" && <p className="font-medium">デバイス接続中（Mocopi・カメラ・グリッパーの起動待ち）…</p>}
                {phase === "countdown" && <>
                  <p className="font-semibold">開始前カウントダウン · あと <span className="text-lg tabular-nums">{remainingSec ?? 0}</span> 秒</p>
                  <p className="text-xs text-muted-foreground">マウスから手を離し、両手のグリッパーを正面のニュートラル姿勢で構えてください（→ で即開始）。</p>
                </>}
                {phase === "resetting" && <>
                  <p className="font-semibold">環境リセット中 · あと <span className="text-lg tabular-nums">{remainingSec ?? 0}</span> 秒</p>
                  <p className="text-xs text-muted-foreground">物体を元の位置に戻してください。待機終了後は開始カウントダウン（{cfg.countdown_s} 秒・開始姿勢で静止）に入ってから次テイクを始めます（→ で即開始可）。</p>
                </>}
                {phase === "paused" && <>
                  <p className="font-semibold">一時停止中</p>
                  <p className="text-xs text-muted-foreground">再開（Space / Resume）すると環境リセット待機を経て次のテイクを始めます。</p>
                </>}
                {phase === "recording" && !selectedMark && <>
                  <p className="font-semibold">録画中 · 残り <span className="text-lg tabular-nums">{remainingSec ?? 0}</span> 秒</p>
                  <p className="text-xs text-muted-foreground">完了して次へ → [→] · やり直し（環境リセット待機あり）→ [←] · 一時停止 → [Space]</p>
                </>}
              </div>
            )}
            {selectedMark && status && <div className="space-y-2 rounded-md border border-amber-600/50 p-3 text-sm">
              <p>基準点 {status.reference_index + 1}/{status.reference_required} · {selectedMark.side === "right" ? "右" : "左"} · Base XYZ ({selectedMark.robot_point_m.join(", ")}) m</p>
              <p className="text-muted-foreground">接触点を保持して確認します。全点を通過するとタスク収録が始まります。</p>
              <Button size="sm" disabled={busy || status.remaining_s === 0} onClick={() => void markContact()}>Mark contact</Button>
              {markError?.session === id && markError.attempt === status.attempted_episodes && <p role="alert" className="text-destructive">{markError.message}</p>}
            </div>}
            {phase === "recording" && Boolean(status?.reference_required) && !selectedMark && <p role="status" className="text-sm">基準点確認完了 · タスク収録中</p>}
            <div className="flex flex-wrap gap-2">
              {isRunning && <>
                <Button variant="outline" disabled={busy || Boolean(selectedMark) || !["recording","countdown","resetting"].includes(phase!)} onClick={() => control("next")}>{phase === "resetting" ? "Skip Reset（待機スキップ）" : "Next Episode（完了して次へ）"}</Button>
                <Button variant="outline" disabled={busy || phase !== "recording"} onClick={() => control("rerecord")}>Re-record Episode（撮り直し）</Button>
                <Button variant="outline" disabled={busy || !["recording","countdown","resetting","paused"].includes(phase!)} onClick={() => control(phase === "paused" ? "resume" : "pause")}>{phase === "paused" ? "Resume（再開）" : "Pause（一時停止）"}</Button>
                <Button variant="destructive" disabled={busy} onClick={() => control("stop")}>Stop Recording（録画停止）</Button>
              </>}
              {!isRunning && status && <>
                <Button variant="outline" onClick={() => control("restart")}>Resume Session（セッション再開）</Button>
                <Button variant="outline" disabled={status.settings.raw_only || status.saved_episodes === status.converted_episodes} onClick={() => control("export")}>Convert Saved Episodes（保存済テイクを変換）</Button>
                {status.episodes.some(row => row.can_retry_ik) && <Button variant="outline" disabled={busy}
                  onClick={() => control("retry-ik")}>IK 不合格テイクを再変換</Button>}
              </>}
              {!isRunning && status?.dataset && <Button variant="outline"
                onClick={() => void run("/sessions/" + id + "/verify/dataset", {}, true)}>Verify Dataset（データセット検証）</Button>}
              {status?.dataset && <Button onClick={() => navigate("/upload", { state: { datasetInfo: {
                dataset_repo_id: status.dataset!.repo_id, num_episodes: status.dataset!.episodes,
                single_task: status.settings.task, fps: status.settings.fps, source: "local",
              } } })}>Review / Upload Dataset（アップロード/確認）</Button>}
            </div>
          </section>
          <section className={panel + " space-y-4"}>
            <div className="flex items-center justify-between"><h2 className="text-lg font-semibold">MuJoCo preview（仮想プレビュー）</h2><span className="text-xs text-muted-foreground">{preview?.ik_mode ?? "Waiting for tracking（受信待機中）"}</span></div>
            {status?.cube_setup && <p className="text-sm text-muted-foreground">衝突判定にセッションの机 {status.cube_setup.table_name}（天板 Z {status.cube_setup.table_top_m.toFixed(3)} m）を使用</p>}
            <div className="h-[320px] overflow-hidden rounded-lg bg-muted/40">
              <UrdfViewer pinBundledModel robotModel="dual_scorpion" recordedFrame={{ joints: preview?.joints ?? {}, motor_positions: {} }} />
            </div>
            {preview?.error && <p className="text-sm text-amber-500">{preview.error}</p>}
            {preview?.updated_at && (!isRunning || Date.now() / 1000 - preview.updated_at > 1.8) && <p className="text-sm text-muted-foreground">Preview paused or stale（プレビュー停止中／未更新）</p>}
            {status?.settings.mode === "mujoco" && isRunning && <div className="grid grid-cols-2 gap-2">
              {virtualTargets.map((value, index) => <label key={index} className="text-xs">
                {index < 8 ? "Right（右）" : "Left（左）"} {index % 8 === 7 ? "gripper（手先）" : "joint " + (index % 8 + 1)} · {value}°
                <input className="block w-full" aria-label={"Virtual joint " + (index + 1)} type="range"
                  min={-90} max={90} step={1} value={value}
                  onChange={e => setVirtualTarget(index, Number(e.target.value))} />
              </label>)}
            </div>}
            <div className="grid grid-cols-2 gap-3 md:grid-cols-3">
              {Object.entries(preview?.images ?? {}).map(([name, data]) => <figure key={name}><img className="max-h-56 w-full rounded-lg object-contain" src={"data:image/jpeg;base64," + data} alt={name + " camera"} /><figcaption className="text-xs text-muted-foreground">{name.replace(/_/g, " ")}</figcaption></figure>)}
            </div>
            <div className="grid gap-2 text-sm md:grid-cols-2">
              {Object.entries(status?.device_status ?? {}).map(([name, data]) => <div className="rounded border p-2" key={name}>
                <b>{name}</b> · {data.hz.toFixed(1)} Hz · age（経過） {data.age_s.toFixed(2)} s
                {data.count != null && <div>Count（エンコーダ値） {data.count} · physical（実角） {data.physical_deg?.toFixed(1)}° · CAD {data.joint_deg?.toFixed(1)}°</div>}
                {data.gaps != null && <div>Frame gaps（欠落） {data.gaps} · invalid（異常） {data.invalid} · epoch {data.epoch} · bones {data.bones?.join(", ")}</div>}
                {data.read_duration_s != null && <div>Read latency（読込遅延） {(data.read_duration_s * 1000).toFixed(1)} ms</div>}
                {data.width && <div>Saved（保存解像度） {data.width}×{data.height} · {data.actual_fourcc ?? data.fourcc} · writer {data.writer?.queue_size ?? "—"}/{data.writer?.queue_capacity ?? "—"}</div>}
                {data.error && <div className="text-red-400">{data.error}</div>}
              </div>)}
              {Object.entries(preview?.tcp ?? {}).map(([side, detail]) => <div key={side}>{side} TCP（{side === "left" ? "左" : "右"}手先誤差） · {(detail.position_error_m * 1000).toFixed(1)} mm · {detail.orientation_error_deg.toFixed(1)}°</div>)}
              {preview?.contacts && <p className={preview.contacts.length ? "text-red-400" : ""}>Model contacts（モデル接触数） {preview.contacts.length}</p>}
            </div>
          </section>
        </div>
      </div>
      <details ref={tableCalibration} className={panel + " space-y-3"}>
        <summary className="cursor-pointer text-lg font-semibold">[開発中 / 旧方式] Table calibration（旧 Pivot 机上校正 · 詳細設定）</summary>
        <p className="text-sm text-muted-foreground">通常は上の「机上校正ガイド（TCP定規実測）」を使用してください。以下は旧 Pivot スイープ用のマニュアル手順です。</p>
        <div className="flex flex-wrap gap-2">
          <Button variant="outline" size="sm" onClick={openPivotGuide}>机上校正ガイド（TCP定規実測）</Button>
          <Button variant="outline" size="sm" disabled={busySetup || !cfg.reference_id} onClick={() => void captureCalibrationTake()}>Record calibration take（校正用テイク収録）</Button>
        </div>
        {status?.settings.raw_only && status.saved_episodes > 0 && <p className="text-sm">Raw folder（保存先） · {status.episodes.find(row => row.status === "accepted")?.raw}</p>}
        <div className={fields}>
          <Field label="Calibration step（校正ステップ）"><select className={inputStyle} value={calibrationJob.command}
            onChange={e => setCalibrationJob(old => ({ ...old, command: e.target.value }))}><option value="cad">CAD contact guide（接触点ガイド生成）</option>
            <option value="pivot">Fit and validate pivot takes（Pivot フィッティング検証）</option><option value="calibrate">Build calibration from measured recipe（レシピから校正作成）</option>
            <option value="rigidity">Independent rigidity validation（剛性独立検証）</option></select></Field>
          <Field label="Calibration side（校正する側）"><select className={inputStyle} value={calibrationJob.side}
            onChange={e => setCalibrationJob(old => ({ ...old, side: e.target.value }))}><option value="left">Left（左）</option><option value="right">Right（右）</option></select></Field>
          {["pivot", "calibrate"].includes(calibrationJob.command) && <>
            <Field label="Pivot mode（許容誤差モード）"><select className={inputStyle} value={calibrationJob.pivot_mode}
              onChange={e => setCalibrationJob(old => ({ ...old, pivot_mode: e.target.value as "strict" | "mocopi" }))}>
              <option value="mocopi">Mocopi 補正（50 mm）</option>
              <option value="strict">高精度厳密（5 mm）</option>
            </select></Field>
            <Field label="Max contact (mm, optional)（接触誤差上限 · 任意）"><input className={inputStyle} type="number" step="any"
              placeholder={calibrationJob.pivot_mode === "mocopi" ? "50" : "5"}
              value={calibrationJob.max_contact_mm}
              onChange={e => setCalibrationJob(old => ({ ...old, max_contact_mm: e.target.value }))} /></Field>
          </>}
          {calibrationFields.map(field => <Field key={field} label={field === "closed_cad_deg" ? "Closed CAD angle (optional)（閉時CAD角度 · 任意）" :
            field === "view_mapping" ? "With Camera mapping (auto-detect if blank)（機体マッピング · 空欄自動）" : field.replace(/_/g, " ")}><input className={inputStyle}
            type={field === "closed_cad_deg" ? "number" : "text"} step={field === "closed_cad_deg" ? "any" : undefined}
            value={calibrationJob[field as keyof typeof calibrationJob]} onChange={e => setCalibrationJob(old => ({ ...old, [field]: e.target.value }))} /></Field>)}
        </div>
        {savedGripperEndpoints && ["cad", "calibrate"].includes(calibrationJob.command) && <p className="text-xs text-muted-foreground">
          空欄のままにすると保存済みの With Camera グリッパー端角度を使用します。
        </p>}
        <Button disabled={busy || (calibrationJob.command === "calibrate" && !calibrationJob.recipe)} onClick={() => void run("/calibration-jobs", {
          ...calibrationJob,
          max_contact_mm: calibrationJob.max_contact_mm.trim() ? Number(calibrationJob.max_contact_mm) : null,
          closed_cad_deg: savedGripperEndpoints ? null : Number(calibrationJob.closed_cad_deg),
          calibration: cfg.calibration || null,
        }, true)}>Run calibration step（校正ステップ実行）</Button>
        {calibrationJob.command === "calibrate" && <TableCalibrationMeasurements
          useSavedGripper={savedGripperEndpoints}
          disabled={busy || !calibrationJob.fit || !calibrationJob.validation}
          error={setError} submit={measurements => {
            const extra = measurements as { max_registration_mm?: string; max_orientation_deg?: string };
            const maxReg = extra.max_registration_mm?.trim() ? Number(extra.max_registration_mm) : null;
            const maxOri = extra.max_orientation_deg?.trim() ? Number(extra.max_orientation_deg) : null;
            void run("/calibration-jobs", {
              ...calibrationJob,
              measurements,
              max_contact_mm: calibrationJob.max_contact_mm.trim() ? Number(calibrationJob.max_contact_mm) : null,
              max_registration_mm: maxReg,
              max_orientation_deg: maxOri,
              closed_cad_deg: savedGripperEndpoints ? null : Number(calibrationJob.closed_cad_deg),
            }, true);
          }} />}
        {job?.status === "completed" && calibrationJob.command === "cad" && <img className="max-w-3xl rounded" alt="CAD contact guide" src={baseUrl + root + "/jobs/" + jobId + "/files/cad/" + calibrationJob.side + "-contact.png"} />}
        {job?.status === "completed" && calibrationJob.command === "pivot" && <img className="max-w-3xl rounded" alt="Pivot validation plot" src={baseUrl + root + "/jobs/" + jobId + "/files/pivot/pivot.png"} />}
      </details>
      <section className={panel + " space-y-4"}>
        <div className="flex flex-wrap items-center justify-between gap-2"><h2 className="text-lg font-semibold">Episode review（エピソード確認・編集・再生）</h2>
          {status?.settings.mode === "human-gripper" && !status.cube_setup &&
            <input aria-label="Cube scene YAML for this session" placeholder="Cube scene YAML（キューブ配置YAML）" className={inputStyle} value={cubeScene} onChange={e => setCubeScene(e.target.value)} />}</div>
        {!isRunning && status?.settings.mode === "human-gripper" && (
          <div ref={rebuildCardRef} className="space-y-3 rounded-lg border border-sky-500/35 bg-sky-500/5 p-3 text-xs">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div>
                <h3 className="text-sm font-semibold text-foreground">
                  録画後の比較 → 動画カット修正 → LeRobotDataset 出力
                </h3>
                <p className="text-muted-foreground">
                  ① 各テイクの「各 IK 手法を比較（3D SIM ＋ グラフ）」で動きを見比べ、② 必要なら「エピソードを編集（カット/保存）」で不要区間を切り、③ 下で採用 IK とテイクを選んで出力します。
                </p>
              </div>
              <div className="flex flex-wrap gap-1.5">
                <Button
                  type="button"
                  size="sm"
                  variant="outline"
                  disabled={eligibleTakes.length === 0}
                  onClick={() => setSelectedTakes(eligibleTakes)}
                >
                  採用可能テイクを全選択 ({eligibleTakes.length})
                </Button>
                {selectedTakes.length > 0 && (
                  <Button type="button" size="sm" variant="ghost" onClick={() => setSelectedTakes([])}>
                    選択解除
                  </Button>
                )}
              </div>
            </div>
            <div className="flex flex-wrap items-center gap-2 border-y border-border/60 py-2">
              <span className="font-medium text-muted-foreground">比較に含める IK 手法:</span>
              <Button
                type="button"
                size="sm"
                variant="outline"
                className="h-6 px-2 text-[11px]"
                onClick={() => setCompareModes(["trajectory-opt", "temporal-7dof", "hand-6dof"])}
              >
                高速3種（約35秒）
              </Button>
              <Button
                type="button"
                size="sm"
                variant="outline"
                className="h-6 px-2 text-[11px]"
                onClick={() => setCompareModes(DEFAULT_COMPARE_IK_MODES)}
              >
                主要5種（詳細）
              </Button>
              {ALL_COMPARE_IK_MODES.map(mode => (
                <label key={mode} className="flex items-center gap-1">
                  <input
                    type="checkbox"
                    checked={compareModes.includes(mode)}
                    onChange={e =>
                      setCompareModes(old =>
                        e.target.checked
                          ? [...old, mode]
                          : old.length > 1
                            ? old.filter(item => item !== mode)
                            : old,
                      )
                    }
                  />
                  <span>{mode}</span>
                </label>
              ))}
            </div>
            <div className="grid gap-2 sm:grid-cols-2 lg:grid-cols-4">
              <label className="grid gap-1">
                <span>採用 IK 手法</span>
                <select className={inputStyle} value={cfg.ik_mode} onChange={e => set("ik_mode", e.target.value)}>
                  {ALL_COMPARE_IK_MODES.map(mode => (
                    <option key={mode} value={mode}>{mode}</option>
                  ))}
                </select>
              </label>
              <label className="grid gap-1">
                <span>出力 Repo ID（CAD 基準）</span>
                <input
                  aria-label="Rebuild dataset Repo ID"
                  placeholder={status?.settings.repo_id ? `${status.settings.repo_id}-${cfg.ik_mode}` : "New Repo ID（再作成データセット名）"}
                  className={inputStyle}
                  value={rebuildRepo}
                  onChange={e => setRebuildRepo(e.target.value)}
                />
              </label>
              {rebuildAlsoFollower && (
                <>
                  <label className="grid gap-1">
                    <span>Follower 出力 Repo ID (ACT 用)</span>
                    <input
                      aria-label="Follower output Repo ID"
                      placeholder={rebuildRepo.trim() ? `${rebuildRepo.trim()}-follower` : "local/task-follower"}
                      className={inputStyle}
                      value={rebuildFollowerRepo}
                      onChange={e => setRebuildFollowerRepo(e.target.value)}
                    />
                  </label>
                  <label className="grid gap-1">
                    <span>実機 Mapping YAML</span>
                    <select className={inputStyle} value={exportMapping} onChange={e => setExportMapping(e.target.value)}>
                      <option value="">Mapping YAML を選択</option>
                      {followerOptions?.mappings.map(m => (
                        <option key={m.name} value={m.name}>{m.name}{m.verified ? "（検証済）" : ""}</option>
                      ))}
                    </select>
                  </label>
                </>
              )}
            </div>
            <div className="flex flex-wrap items-center gap-3">
              <Button
                variant="default"
                size="sm"
                disabled={busy || job?.status === "running" || !rebuildRepo.trim() || !selectedTakes.length || (rebuildAlsoFollower && !exportMapping)}
                onClick={() => void run("/sessions/" + id + "/rebuild/dataset", {
                  repo_id: rebuildRepo.trim(),
                  attempts: selectedTakes,
                  ik_mode: cfg.ik_mode,
                  overwrite: rebuildOverwrite,
                  ...(rebuildAlsoFollower && exportMapping
                    ? {
                        follower_output_repo_id: effectiveRebuildFollowerRepo,
                        mapping: exportMapping,
                        limits: exportLimits.trim() || null,
                      }
                    : {}),
                }, true)}
              >
                Rebuild selected takes using {cfg.ik_mode}（選択テイクからデータセット再構築）
              </Button>
              <label className="flex items-center gap-1.5 text-muted-foreground">
                <input
                  type="checkbox"
                  checked={rebuildAlsoFollower}
                  onChange={e => setRebuildAlsoFollower(e.target.checked)}
                />
                ACT 学習用 Follower Dataset も一括作成する（推奨）
              </label>
              <label className="flex items-center gap-1.5 text-muted-foreground">
                <input
                  type="checkbox"
                  checked={rebuildOverwrite}
                  onChange={e => setRebuildOverwrite(e.target.checked)}
                />
                同名データセットを上書き
              </label>
            </div>
          </div>
        )}
        {!status && (
          <p className="rounded-lg border border-dashed p-4 text-sm text-muted-foreground">
            上の「Dataset / 保存済み収録データの選択」から収録済みセッションまたは出力済み LeRobotDataset を選んでください（新しく録画を始める場合は左の「Start Recording」を押します）。
          </p>
        )}
        {(() => {
          const BADGE_CLASSES = {
            emerald: "border-emerald-500/40 bg-emerald-500/15 text-emerald-200",
            sky: "border-sky-500/40 bg-sky-500/15 text-sky-200",
            amber: "border-amber-500/45 bg-amber-500/15 text-amber-200",
            rose: "border-rose-500/40 bg-rose-500/15 text-rose-200",
            slate: "border-border bg-muted/60 text-muted-foreground",
          } as const;
          const renderAttemptBody = (row: Attempt, episodeLabel: string) => {
            if (!status) return null;
            const friendlyReason = formatTakeReason(row);
            return (
              <div className="space-y-2.5 pt-2 text-sm">
                <p className="text-xs text-muted-foreground">
                  {status.settings.task} · {row.duration_s?.toFixed(2) ?? "—"} 秒 · {row.frame_count ?? "—"} フレーム
                  {row.trim_end_s ? ` · 末尾除外 ${row.trim_end_s} s` : ""}
                </p>
                {friendlyReason && (
                  <p
                    role="status"
                    className={`rounded border px-3 py-2 text-xs ${
                      row.can_retry_ik
                        ? "border-amber-500/40 bg-amber-500/10 text-amber-200"
                        : "border-border/70 bg-muted/40 text-muted-foreground"
                    }`}
                  >
                    {friendlyReason}
                  </p>
                )}
                {!isRunning && status.settings.mode === "human-gripper" && isUsableTake(row) && (
                  <label className="inline-flex items-center gap-1.5 text-xs font-medium">
                    <input
                      type="checkbox"
                      checked={selectedTakes.includes(row.attempt)}
                      onChange={e =>
                        setSelectedTakes(old =>
                          e.target.checked ? [...old, row.attempt] : old.filter(item => item !== row.attempt),
                        )
                      }
                    />
                    Include in rebuilt Dataset（再構築データセットに含める）
                  </label>
                )}
                <div className="flex flex-wrap gap-2">
                  {((status.settings.mode === "mocopi" && row.status === "converted") ||
                    (status.settings.mode === "human-gripper" && row.quality?.passes && row.reference)) && (
                    <Button
                      size="sm"
                      variant="default"
                      disabled={busy || isRunning || job?.status === "running"}
                      onClick={() => startCompareAttempt(row.attempt)}
                    >
                      {compareRunning?.attempt === row.attempt
                        ? `IK 比較計算中… (${job?.progress?.elapsed_s ?? compareElapsedSec}秒)`
                        : "各 IK 手法を比較（3D SIM ＋ グラフ）"}
                    </Button>
                  )}
                  {!isRunning && status.settings.mode !== "mujoco" && ["accepted", "converted", "rejected", "failed"].includes(row.status) && (
                    <Button
                      size="sm"
                      variant={editingTake === row.attempt ? "secondary" : "outline"}
                      onClick={() => setEditingTake(current => (current === row.attempt ? null : row.attempt))}
                    >
                      {editingTake === row.attempt ? "エピソード編集を閉じる" : "エピソードを編集（カット/保存）"}
                    </Button>
                  )}
                  {status.settings.mode !== "mujoco" && ["accepted", "converted", "rejected", "failed"].includes(row.status) && (
                    <Button
                      size="sm"
                      variant="outline"
                      onClick={() => setPlaybackTake(current => (current === row.attempt ? null : row.attempt))}
                    >
                      {playbackTake === row.attempt ? "再生を閉じる" : "テイクを再生"}
                    </Button>
                  )}
                  {row.dataset_episode_index != null && status.dataset && (
                    <Button
                      size="sm"
                      variant="outline"
                      onClick={() => reviewEpisode(status.dataset!.repo_id, row.dataset_episode_index!)}
                    >
                      View video and channels（データセット映像/グラフ再生）
                    </Button>
                  )}
                  <Button size="sm" variant="outline" onClick={() => openStudio(row.attempt)}>
                    新トラッキング・Mode比較・動画
                  </Button>
                  {row.plan && (["replay", "cube"] as const).map(command => (
                    <Button
                      key={command}
                      size="sm"
                      variant="outline"
                      disabled={busy || isRunning || job?.status === "running" || (command === "cube" && !status.cube_setup && !cubeScene.trim())}
                      onClick={() =>
                        void run("/sessions/" + id + "/evaluation/run", {
                          command,
                          attempt: row.attempt,
                          scene: command === "cube" && !status.cube_setup ? cubeScene.trim() : null,
                        }, true)
                      }
                    >
                      {command === "replay" ? "MuJoCo Replay（SIM再生検証）" : "Evaluate Cube（Cube評価）"}
                    </Button>
                  ))}
                  {status.settings.mode === "human-gripper" && row.plan && row.status === "converted" && (
                    <Button
                      size="sm"
                      variant="outline"
                      disabled={busy || isRunning || status.settings.fake || job?.status === "running"}
                      title={status.settings.fake ? "実機再生には実収録が必要です" : undefined}
                      onClick={() => setHardwareAttempt(row.attempt)}
                    >
                      実機再生（Real Robot）
                    </Button>
                  )}
                  {!isRunning && row.status === "accepted" && !status.settings.raw_only && (
                    <Button
                      size="sm"
                      variant="ghost"
                      onClick={() => void run("/sessions/" + id + "/attempt/" + row.attempt + "/exclude", {})}
                    >
                      変換対象から除外
                    </Button>
                  )}
                </div>
                {playbackTake === row.attempt && (
                  <MocopiTakePlayback
                    key={`${id}/${row.attempt}/${row.plan ?? ""}/${row.duration_s ?? ""}/${row.frame_count ?? ""}`}
                    api={api}
                    baseUrl={baseUrl}
                    path={`${root}/sessions/${id}/attempt/${row.attempt}/playback`}
                    initialCalibration={row.quality?.passes && row.reference ? playbackClosure?.path : undefined}
                    calibrations={row.quality?.passes && row.reference ? playbackCalibrations : []}
                  />
                )}
                {editingTake === row.attempt && (
                  <MocopiEpisodeEditor
                    key={`editor/${id}/${row.attempt}`}
                    api={api}
                    baseUrl={baseUrl}
                    sessionId={id}
                    attempt={row.attempt}
                    ikMode={cfg.ik_mode}
                    episodeLabel={episodeLabel}
                    canCheckIk={Boolean(status.settings.calibration)}
                    onSaved={nextStatus => {
                      if (nextStatus) setStatus(nextStatus as Status);
                      const nextEpisodes = (nextStatus as Status | undefined)?.episodes;
                      const editedRow = nextEpisodes?.find(item => item.attempt === row.attempt) ?? row;
                      const canAutoRecompare =
                        Boolean(compareByAttempt[row.attempt]) &&
                        ((status.settings.mode === "mocopi" && editedRow.status === "converted") ||
                          (status.settings.mode === "human-gripper" && Boolean(editedRow.quality?.passes && editedRow.reference)));
                      setCompareByAttempt(old => {
                        if (!(row.attempt in old)) return old;
                        const copy = { ...old };
                        delete copy[row.attempt];
                        return copy;
                      });
                      if ((job?.result as CompareJobResult | undefined)?.attempt === row.attempt) {
                        setJob(null);
                        setJobId("");
                      }
                      refresh();
                      if (canAutoRecompare) {
                        startCompareAttempt(row.attempt);
                      }
                    }}
                    onClose={() => setEditingTake(null)}
                  />
                )}
                {compareRunning?.attempt === row.attempt && (() => {
                  const prog = job?.progress;
                  const modes = prog?.modes?.length ? prog.modes : compareRunning.modes;
                  const total = Math.max(prog?.total ?? modes.length, 1);
                  const step = Math.min(prog?.step ?? 0, total);
                  const doneSet = new Set(prog?.completed_modes ?? []);
                  const pct = Math.max(6, Math.round((step / total) * 100));
                  const stageLabel =
                    prog?.stage === "plotting"
                      ? "比較グラフを生成中..."
                      : prog?.stage === "encoding_video"
                        ? "同期再生用の動画・3Dデータを書き出し中..."
                        : prog?.current_mode
                          ? `${prog.current_mode} を計算中...`
                          : "IK 比較を準備中...";
                  return (
                    <div role="status" aria-live="polite" className="mt-2 space-y-2 rounded-lg border border-sky-500/50 bg-sky-500/10 p-3 text-xs">
                      <div className="flex flex-wrap items-center justify-between gap-2">
                        <span className="inline-flex items-center gap-2 font-semibold text-sky-200">
                          <span className="h-3.5 w-3.5 animate-spin rounded-full border-2 border-sky-400 border-t-transparent" />
                          IK 並列比較を実行中（{episodeLabel}） · {stageLabel}
                        </span>
                        <span className="font-mono tabular-nums text-sky-200">
                          {step} / {total} 完了 · 経過 {prog?.elapsed_s ?? compareElapsedSec}秒
                        </span>
                      </div>
                      <div className="h-2 w-full overflow-hidden rounded-full bg-background/60">
                        <div className="h-full rounded-full bg-sky-400 transition-all duration-300" style={{ width: `${pct}%` }} />
                      </div>
                      {modes.length > 0 && (
                        <div className="flex flex-wrap gap-1.5">
                          {modes.map(m => {
                            const isDone = doneSet.has(m) || (prog?.stage === "plotting" || prog?.stage === "encoding_video");
                            const isCurrent = !isDone && prog?.current_mode === m;
                            return (
                              <span
                                key={m}
                                className={`rounded border px-2 py-0.5 text-[11px] ${
                                  isDone
                                    ? "border-emerald-500/40 bg-emerald-500/15 text-emerald-200"
                                    : isCurrent
                                      ? "border-sky-400 bg-sky-500/25 font-semibold text-sky-100"
                                      : "border-border/70 bg-background/40 text-muted-foreground"
                                }`}
                              >
                                {isDone ? "✓ " : isCurrent ? "⏳ " : ""}
                                {m}
                              </span>
                            );
                          })}
                        </div>
                      )}
                    </div>
                  );
                })()}
                {compareByAttempt[row.attempt] && (
                  <div className="space-y-2">
                    <div className="flex justify-end">
                      <Button
                        type="button"
                        size="sm"
                        variant="ghost"
                        className="h-6 text-xs text-muted-foreground"
                        onClick={() =>
                          setCompareByAttempt(old => {
                            const copy = { ...old };
                            delete copy[row.attempt];
                            return copy;
                          })
                        }
                      >
                        比較結果を閉じる
                      </Button>
                    </div>
                    {renderCompareViewer(
                      compareByAttempt[row.attempt].result,
                      compareByAttempt[row.attempt].jobId,
                      `${compareByAttempt[row.attempt].jobId}/${row.duration_s ?? ""}/${row.frame_count ?? ""}`,
                    )}
                  </div>
                )}
                <details className="rounded border border-border/60 bg-muted/20 px-2.5 py-1.5 text-xs">
                  <summary className="cursor-pointer text-muted-foreground">
                    カメラ品質・詳細メトリクス・生パス ({row.raw})
                  </summary>
                  <div className="space-y-2 pt-2">
                    {row.quality?.camera && (
                      <div className="grid gap-2 md:grid-cols-3">
                        {Object.entries(row.quality.camera).map(([role, quality]) => (
                          <CameraQuality key={role} role={role} quality={quality} />
                        ))}
                      </div>
                    )}
                    <pre className="max-h-52 overflow-auto rounded bg-muted/50 p-2 text-xs">
                      {JSON.stringify({ calibration: row.calibration_id, quality: row.quality, metrics: row.metrics }, null, 2)}
                    </pre>
                  </div>
                </details>
              </div>
            );
          };

          if (!status) return null;
          return (
            <div className="space-y-3">
              {usableTakes.length > 0 ? (
                usableTakes.map(({ row, label, episodeNumber }) => {
                  const badge = describeTakeBadge(row);
                  return (
                    <div className="rounded-lg border p-3.5" key={row.attempt}>
                      <div className="flex flex-wrap items-center justify-between gap-2">
                        <div className="flex flex-wrap items-center gap-2">
                          <span className="text-sm font-semibold">{label}</span>
                          <span className={`rounded border px-2 py-0.5 text-[11px] font-medium ${BADGE_CLASSES[badge.tone]}`}>
                            {badge.text}
                          </span>
                          <span className="text-xs text-muted-foreground tabular-nums">
                            {row.duration_s?.toFixed(1) ?? "—"} s · {row.frame_count ?? "—"} frames
                            {episodeNumber !== row.attempt + 1 ? ` · 録画順 #${row.attempt + 1}` : ""}
                          </span>
                        </div>
                      </div>
                      {renderAttemptBody(row, label)}
                    </div>
                  );
                })
              ) : (
                <p className="rounded border border-dashed px-3 py-2.5 text-xs text-muted-foreground">
                  有効なエピソードがまだありません（下の「撮影失敗・除外テイク」を確認するか、録画をやり直してください）。
                </p>
              )}
              {discardedTakes.length > 0 && (
                <details
                  className="rounded-lg border border-border/70 bg-muted/15 p-3"
                  open={usableTakes.length === 0}
                >
                  <summary className="cursor-pointer text-xs font-medium text-muted-foreground">
                    撮影失敗・除外テイク ({discardedTakes.length}件) — 同期ズレや撮り直しで対象外（クリックして詳細・再生）
                  </summary>
                  <div className="mt-3 space-y-2">
                    {discardedTakes.map(({ row, label }) => {
                      const badge = describeTakeBadge(row);
                      return (
                        <details
                          className="rounded border border-border/70 bg-background/40 p-2.5"
                          key={row.attempt}
                          onToggle={event => {
                            if (!event.currentTarget.open && playbackTake === row.attempt) setPlaybackTake(null);
                            if (!event.currentTarget.open && editingTake === row.attempt) setEditingTake(null);
                          }}
                        >
                          <summary className="flex cursor-pointer flex-wrap items-center gap-2 text-xs">
                            <span className="font-medium">{label}</span>
                            <span className={`rounded border px-1.5 py-0.5 text-[11px] ${BADGE_CLASSES[badge.tone]}`}>
                              {badge.text}
                            </span>
                            {row.duration_s != null && (
                              <span className="text-muted-foreground tabular-nums">{row.duration_s.toFixed(1)} s</span>
                            )}
                          </summary>
                          {renderAttemptBody(row, label)}
                        </details>
                      );
                    })}
                  </div>
                </details>
              )}
            </div>
          );
        })()}
        {episode && (() => {
          const viewerRepo = episodeReviewRepo || status?.dataset?.repo_id;
          if (!viewerRepo) return null;
          const matchingTake = status?.dataset?.repo_id === viewerRepo
            ? status.episodes.find(r => r.dataset_episode_index === episode.episode_index)
            : undefined;
          const hwCallback = status?.settings.mode === "human-gripper" && !status.settings.fake && matchingTake?.plan && matchingTake.status === "converted"
            ? () => setHardwareAttempt(matchingTake.attempt)
            : undefined;
          return <EpisodeViewer key={`${viewerRepo}/${episode.episode_index}`}
            simulationOnly={episode.robot_type !== "dual_scorpion_follower" && episode.robot_type !== "so101_dual_follower"}
            repoId={viewerRepo} detail={episode}
            onHardwareReplay={hwCallback}
            onNavigate={index => reviewEpisode(viewerRepo, index)} />;
        })()}
        {(status?.dataset || (followerOptions?.kinematic_datasets?.length ?? 0) > 0) && !isRunning && (
          <div className="space-y-3 rounded-lg border border-sky-500/30 bg-sky-500/5 p-3 text-xs">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div>
                <h3 className="text-sm font-semibold text-foreground">ACT 学習用変換（CAD 角度 → 実機 Follower モーター角）</h3>
                <p className="text-muted-foreground">
                  変換直後の <code className="rounded bg-muted px-1">dual_scorpion_kinematic</code> は URDF/CAD 角度のままのため、ACT 学習・実機推論前に実機の符号/オフセット（Mapping YAML）およびグリッパー %（0〜100%）へ変換します。
                </p>
              </div>
            </div>
            <div className="grid gap-2.5 sm:grid-cols-2 lg:grid-cols-4">
              <label className="grid min-w-0 gap-1">元データセット (CAD角度)
                <input className={inputStyle} list="kinematic-datasets-list" value={effectiveExportSource}
                  onChange={e => {
                    const v = e.target.value;
                    setExportSourceRepo(v);
                    setExportOutputRepo(v ? `${v}-follower` : "");
                  }} />
                <datalist id="kinematic-datasets-list">
                  {followerOptions?.kinematic_datasets.map(ds => <option key={ds.repo_id} value={ds.repo_id} />)}
                </datalist>
              </label>
              <label className="grid min-w-0 gap-1">出力 Repo ID (Follower用)
                <input className={inputStyle} placeholder="local/my-task-follower" value={effectiveExportOut}
                  onChange={e => setExportOutputRepo(e.target.value)} />
              </label>
              <label className="grid min-w-0 gap-1">機体 Mapping YAML
                <select className={inputStyle} value={exportMapping} onChange={e => setExportMapping(e.target.value)}>
                  <option value="">Mapping YAML を選択</option>
                  {followerOptions?.mappings.map(m => (
                    <option key={m.name} value={m.name}>{m.name}{m.verified ? "（検証済）" : ""}</option>
                  ))}
                </select>
              </label>
              <label className="grid min-w-0 gap-1">グリッパー曲線 YAML（任意）
                <input className={inputStyle} list="limits-yaml-list" placeholder="空欄=Mapping内の開閉角を使用"
                  value={exportLimits} onChange={e => setExportLimits(e.target.value)} />
                <datalist id="limits-yaml-list">
                  {followerOptions?.limits.map(item => <option key={item.name} value={item.path} />)}
                </datalist>
              </label>
              <label className="grid min-w-0 gap-1 sm:col-span-2 lg:col-span-2">変換方式（矯正設定）
                <select
                  className={inputStyle}
                  value={exportConversionMode}
                  onChange={e => setExportConversionMode(e.target.value as "mapped_ik_bounded" | "mapped_raw" | "identity_raw")}
                >
                  <option value="mapped_ik_bounded">標準（Mapping YAML + 実機可動域内で自動 IK 再最適化）</option>
                  <option value="mapped_raw">IK 再最適化なし（Mapping YAML のみ・超過分だけ端点安全クランプ）</option>
                  <option value="identity_raw">無矯正（Mapping なし・CAD 角度そのまま出力・超過分のみ安全クランプ）</option>
                </select>
              </label>
            </div>
            <div className="flex flex-wrap items-center gap-3">
              <Button size="sm" disabled={busy || job?.status === "running" || !effectiveExportSource || !effectiveExportOut || (exportConversionMode !== "identity_raw" && !exportMapping)}
                onClick={() => void run("/datasets/export-follower", {
                  source_repo_id: effectiveExportSource,
                  output_repo_id: effectiveExportOut,
                  mapping: exportMapping,
                  limits: exportLimits.trim() || null,
                  overwrite: exportOverwrite,
                  conversion_mode: exportConversionMode,
                }, true)}>
                ACT 学習用（実機モーター角）へ変換
              </Button>
              <label className="flex items-center gap-1.5 text-muted-foreground">
                <input type="checkbox" checked={exportOverwrite} onChange={e => setExportOverwrite(e.target.checked)} />
                同名の変換済みデータセットを上書き
              </label>
            </div>
          </div>
        )}
        {job && <div ref={compareSectionRef} className="rounded-lg border p-3 text-sm"><b>Job（実行ジョブ） {job.status}</b>{job.error && <p role="alert">{job.error}</p>}
          {job.status === "completed" && (job.result as RebuildDatasetResult | undefined)?.repo_id && (() => {
            const rebuilt = job.result as RebuildDatasetResult;
            return (
              <div className="my-2 space-y-2 rounded-md border border-emerald-500/40 bg-emerald-500/10 p-3 text-xs">
                <p className="font-semibold text-emerald-300">
                  LeRobotDataset 出力完了: {rebuilt.repo_id}（{rebuilt.episodes ?? "—"} エピソード · IK: {rebuilt.ik_mode ?? cfg.ik_mode}）
                </p>
                {!rebuilt.follower_export && (
                  <div className="flex flex-wrap gap-2">
                    <Button
                      type="button"
                      size="sm"
                      variant="outline"
                      onClick={() => navigate(`/edit-dataset?dataset=${encodeURIComponent(rebuilt.repo_id ?? "")}`)}
                    >
                      SIM 再生・3D確認画面を開く (/edit-dataset)
                    </Button>
                  </div>
                )}
                {rebuilt.follower_export && (
                  <>
                    <p className="font-semibold text-emerald-200">
                      実機 Follower ACT データセット作成完了: {rebuilt.follower_export.exported_repo_id}（{rebuilt.follower_export.episodes} エピソード）
                    </p>
                    <div className="flex flex-wrap gap-2">
                      <Button
                        type="button"
                        size="sm"
                        variant="outline"
                        onClick={() => navigate(`/edit-dataset?dataset=${encodeURIComponent(rebuilt.follower_export!.exported_repo_id)}`)}
                      >
                        実機・SIM 再生で確認する (/edit-dataset)
                      </Button>
                      <Button
                        type="button"
                        size="sm"
                        onClick={() => navigate("/training", { state: { datasetRepoId: rebuilt.follower_export!.exported_repo_id } })}
                      >
                        このデータセットで ACT 学習へ進む (/training)
                      </Button>
                    </div>
                  </>
                )}
              </div>
            );
          })()}
          {job.status === "completed" && (job.result as FollowerExportResult | undefined)?.kind === "follower-export" && (() => {
            const exp = job.result as FollowerExportResult;
            return (
              <div className="my-2 space-y-2 rounded-md border border-emerald-500/40 bg-emerald-500/10 p-3 text-xs">
                <p className="font-semibold text-emerald-300">
                  実機 Follower 用データセット作成完了: {exp.exported_repo_id}（{exp.episodes} エピソード · 方式: {exp.conversion_mode ?? "mapped_ik_bounded"} · カメラ: {Object.values(exp.cameras).join(", ")}）
                </p>
                {exp.hardware_limits_verified && (
                  <p className="text-emerald-200">
                    実機校正可動域チェック合格
                    {exp.re_solved_episodes?.length
                      ? ` · ${exp.re_solved_episodes.length} エピソードを実機可動域内で自動 IK 再最適化しました`
                      : exp.clamped_values_count
                        ? ` · IK再最適化なし（超過 ${exp.clamped_values_count} 箇所のみ端点で安全クランプ）`
                        : "（超過 0 件）"}
                  </p>
                )}
                {!!exp.warnings?.length && (
                  <p className="text-amber-300">警告（可動域境界付近等）: {exp.warnings.slice(0, 3).join(" / ")}</p>
                )}
                <div className="flex flex-wrap gap-2">
                  <Button
                    type="button"
                    size="sm"
                    variant="outline"
                    onClick={() => navigate(`/edit-dataset?dataset=${encodeURIComponent(exp.exported_repo_id)}`)}
                  >
                    実機・SIM 再生で確認する (/edit-dataset)
                  </Button>
                  <Button type="button" size="sm" onClick={() => navigate("/training", { state: { datasetRepoId: exp.exported_repo_id } })}>
                    このデータセットで ACT 学習へ進む (/training)
                  </Button>
                </div>
              </div>
            );
          })()}
          {Array.isArray((job.result as { files?: string[] } | undefined)?.files) &&
            <ul className="flex flex-wrap gap-3 py-2">{(job.result as { files: string[] }).files.map(name =>
              <li key={name}><a className="underline" href={baseUrl + root + "/jobs/" + jobId + "/files/" + name}>{name.split("/").pop()}</a></li>)}</ul>}
          {job.result != null && (() => {
            const cmp = job.result as CompareJobResult;
            const renderedInline = cmp.attempt != null && Boolean(compareByAttempt[cmp.attempt]);
            return (
              <>
                {!renderedInline && renderCompareViewer(cmp, jobId)}
                <CubeResult result={job.result} />
                <details><summary>Job details（詳細結果 JSON）</summary><pre className="mt-2 max-h-64 overflow-auto text-xs">{JSON.stringify(job.result, null, 2)}</pre></details>
              </>
            );
          })()}</div>}
      </section>
      {studioOpen && <div className="space-y-2">
        <div className="flex items-center justify-between rounded-lg border border-border bg-card px-4 py-2">
          <span className="text-sm font-medium">AprilTag · 6軸IMU · 新7軸IK 統合スタジオ（表示中）</span>
          <Button type="button" size="sm" variant="outline" onClick={() => setStudioOpen(false)}>スタジオを閉じる</Button>
        </div>
        <TrackingStudioPanel
          api={api}
          baseUrl={baseUrl}
          headCamera={cfg.camera}
          sessionId={id}
          selectedAttempt={studioAttempt}
          legacyCalibrationPath={recordingCalibration?.path ?? cfg.calibration}
          captureSetup={{ grippers: cfg.grippers, wrist_cameras: cfg.wrist_cameras, mocopi: {
            host: cfg.host, port: cfg.port, source_ip: cfg.source_ip || null, reference_id: cfg.reference_id,
          } }}
        />
      </div>}
      {id && <HardwareReplayDialog key={id} api={api} baseUrl={baseUrl} session={id} attempt={hardwareAttempt}
        close={() => setHardwareAttempt(null)} />}
      <PortDetectionModal
        open={findingPortSide !== null}
        onOpenChange={nextOpen => { if (!nextOpen) setFindingPortSide(null); }}
        robotType="human-gripper"
        targetLabel={findingPortSide === "left" ? "HumanGripper_L" : "HumanGripper_R"}
        onPortDetected={detectedPort => {
          const side = findingPortSide;
          if (!side) return;
          void refreshPorts().then(({ byId }) => {
            const stablePort = byId[detectedPort] ?? detectedPort;
            setCfg(old => {
              const current = old.grippers[side] ?? { port: "", motor_calibration: "", sensor_id: "", mount_id: "" };
              return { ...old, grippers: { ...old.grippers, [side]: { ...current, port: stablePort } } };
            });
          });
        }}
      />
    </main>
  );
}

function CubeResult({ result }: { result: unknown }) {
  const report = result as { mode?: string; attempt: number; grasp_success: boolean; lift_success: boolean;
    place_success: boolean; placement_error_m: number; unexpected_contact_samples: number };
  if (report.mode !== "dynamic_mujoco_only") return null;
  return <div className="space-y-1 pb-2 text-sm">
    <p className="font-medium">MuJoCo Cube 評価 · テイク {report.attempt + 1}</p>
    <p>{[["把持", report.grasp_success], ["持ち上げ", report.lift_success], ["配置", report.place_success]]
      .map(([label, success]) => `${label} ${success ? "合格" : "不合格"}`).join(" · ")}</p>
    <p>最終位置のずれ {(report.placement_error_m * 1000).toFixed(1)} mm · 意図しない接触 {report.unexpected_contact_samples} サンプル</p>
  </div>;
}
