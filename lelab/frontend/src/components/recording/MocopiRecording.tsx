import { useCallback, useEffect, useRef, useState } from "react";
import { Link, useNavigate } from "react-router-dom";
import { Button } from "@/components/ui/button";
import { useApi } from "@/contexts/ApiContext";
import MocopiCameraSettings, { CameraQuality, type CameraMetrics } from "./MocopiCameraSettings";
import MocopiTakePlayback from "./MocopiTakePlayback";
import type { ManagedCamera as Camera, ManagedCameraRole } from "@/lib/cameraConfig";
import HardwareReplayDialog from "./HardwareReplayDialog";
import TableCalibrationMeasurements from "./TableCalibrationMeasurements";
import TablePivotWizard from "./TablePivotWizard";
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
type Stored = { id: string; phase: string; saved_episodes: number; settings: Status["settings"] };
type Calibration = {
  path: string; calibration_id: string; evidence: string; sides: string[]; world: { reference_id: string };
  gripper_invert_default?: Record<string, boolean>;
  manual_offset?: boolean;
  gripper_closure_for?: string | null;
  working_closed_counts?: Record<string, number>;
};

const cameraDefaults: Camera = { device: "", name: "Head camera", enabled: true, width: 640, height: 480, fps: 30, fourcc: "MJPG", rotation: 0 };
const wristDefaults: Camera = { ...cameraDefaults, name: "", enabled: false };
const fallback: Config = {
  mode: "human-gripper", repo_id: "local/hg-run", task: "Pick and place the cube", reference_id: "",
  num_episodes: 10, episode_time_s: 30, trim_end_s: 0, reset_time_s: 10, countdown_s: 5, fps: 30,
  calibration: "", side: "left", park: "0 0 0 0 0 0 0 0", obstacles: "", cube_scene: "", ik_mode: "hand-6dof",
  conversion: "batch", reference_points: "", reference_time_s: 40, preview: true, fake: false, resume_dataset: false,
  host: "0.0.0.0", port: 12351, source_ip: "", tracking_mode: "upper_body",
  camera: cameraDefaults, grippers: {}, wrist_cameras: {},
};
function playCueTone(freq: number, durationMs = 110) {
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
    const ik_mode = saved.ik_mode === "default" ? "hand-6dof" : saved.ik_mode ?? fallback.ik_mode;
    return { ...fallback, ...saved, camera, wrist_cameras, ik_mode };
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
  const [job, setJob] = useState<{ status: string; result?: unknown; error?: string } | null>(null);
  const [cubeScene, setCubeScene] = useState("");
  const [checkedCube, setCheckedCube] = useState<{ paths: string; setup: CubeSetup } | null>(null);
  const [markError, setMarkError] = useState<{ session: string; attempt: number; message: string } | null>(null);
  const [hardwareAttempt, setHardwareAttempt] = useState<number | null>(null);
  const [rebuildRepo, setRebuildRepo] = useState("");
  const [selectedTakes, setSelectedTakes] = useState<number[]>([]);
  const [episode, setEpisode] = useState<EpisodeDetail | null>(null);
  const [playbackTake, setPlaybackTake] = useState<number | null>(null);
  const reviewEpisode = useCallback((repoId: string, index: number) => {
    void getEpisode(baseUrl, fetchWithHeaders, repoId, index)
      .then(setEpisode).catch(e => setError(e.message));
  }, [baseUrl, fetchWithHeaders]);
  const [calibrationData, setCalibrationData] = useState<unknown>(null);

  const api = useCallback(async <T,>(path: string, body?: unknown): Promise<T> => {
    const response = await fetchWithHeaders(baseUrl + path, body === undefined ? undefined : {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
    });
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
    void api<Stored[]>(root + "/sessions").then(setSessions).catch(e => setError(e.message));
    void api<Calibration[]>(root + "/calibrations").then(setCalibrations).catch(e => setError(e.message));
    void refreshPorts();
  }, [api, refreshPorts]);
  useEffect(refresh, [refresh]);
  useEffect(() => { localStorage.setItem("lelab.mocopi.settings", JSON.stringify(cfg)); }, [cfg]);
  useEffect(() => {
    localStorage.setItem("lelab.mocopi.session", id);
    setEpisode(null);
    setPlaybackTake(null);
    setSelectedTakes([]);
    setHardwareAttempt(null);
    setJobId("");
    setJob(null);
    if (!id) return;
    let stopped = false;
    void api<Status>(root + "/sessions/" + id)
      .then(next => { if (!stopped) setStatus(next); })
      .catch(e => { if (!stopped) setError(String(e)); });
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
    if (!jobId) return;
    const interval = window.setInterval(() => {
      void api<{ status: string; result?: unknown; error?: string }>(root + "/jobs/" + jobId).then(next => {
        setJob(next);
        if (next.status !== "running") { window.clearInterval(interval); refresh(); }
      }).catch(e => setError(e.message));
    }, 450);
    return () => window.clearInterval(interval);
  }, [api, jobId, refresh]);

  function set<K extends keyof Config>(key: K, value: Config[K]) {
    setCfg(old => ({ ...old, [key]: value }));
  }
  const run = useCallback(async (path: string, body: unknown, useJob = false) => {
    setBusy(true); setError("");
    try {
      const result = await api<Status>(root + path, body);
      if (useJob) { setJob({ status: "running" }); setJobId(result.id); }
      else { setId(result.id); setStatus(result); refresh(); }
      return result;
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }, [api, refresh]);
  const phase = status?.current_phase;
  const selectedMark = phase === "recording" ? status?.settings.reference_points?.[status.reference_index] : undefined;
  const remainingSec = status?.remaining_s != null ? Math.ceil(status.remaining_s) : null;
  useEffect(() => {
    if (!soundCue || !status?.recording_active || !phase) {
      lastCueRef.current = { phase };
      return;
    }
    const prev = lastCueRef.current;
    if (prev.phase !== phase) {
      if (phase === "recording") {
        playCueTone(880, 180);
      } else if (prev.phase === "recording" && (phase === "resetting" || phase === "validating" || phase === "saving" || phase === "completed")) {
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
        <div><Link to="/" className="text-sm text-muted-foreground hover:underline">← LeLab</Link>
          <h1 className="mt-2 text-3xl font-semibold tracking-tight">Recording</h1>
          <p className="text-sm text-muted-foreground">Dual Scorpion With Camera · Simulation preview</p></div>
        <div className="flex flex-wrap gap-2">
          {cfg.mode !== "mujoco" && <Button variant="outline" onClick={openPivotGuide}>机上校正ガイド</Button>}
          <div className="rounded-lg border px-3 py-2 text-sm">Simulation preview · Capture does not move the robot</div>
        </div>
      </header>
      <TablePivotWizard open={pivotOpen} setOpen={setPivotOpen} initialSide={cfg.side === "left" ? "left" : "right"}
        initialMode="pivot" defaultPivotProfile="mocopi" defaultDeskMode="neutral_pose"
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
      {(error || status?.error) && <p role="alert" className="rounded-lg border border-red-500/40 bg-red-500/10 p-3 text-sm text-red-300">{error || status?.error}</p>}
      <div className="grid items-start gap-5 xl:grid-cols-[minmax(370px,0.85fr)_minmax(0,1.15fr)]">
        <fieldset disabled={busySetup} className={panel + " min-w-0 space-y-4"}>
          <h2 className="text-lg font-semibold">Recording settings</h2>
          <Field label="Recording mode">
            <select className={inputStyle} value={cfg.mode} onChange={e => e.target.value === "leader" ? navigate("/") : set("mode", e.target.value as Mode)}>
              <option value="leader">Leader / Follower</option><option value="mocopi">Mocopi</option>
              <option value="human-gripper">Mocopi + HumanGripper</option><option value="mujoco">MuJoCo Simulation</option>
            </select>
          </Field>
          <Field label="Task"><input className={inputStyle} value={cfg.task} onChange={e => set("task", e.target.value)} /></Field>
          <Field label="Dataset Repo ID"><input className={inputStyle} value={cfg.repo_id} onChange={e => set("repo_id", e.target.value)} /></Field>
          <div className={fields}>{([
            ["num_episodes", "Episodes"], ["episode_time_s", "Episode time (s)"], ["reset_time_s", "Reset time (s)"],
            ["countdown_s", "Initial countdown (s)"], ["fps", "Dataset FPS"],
          ] as const).map(([key, title]) => <Field key={key} label={title}><input className={inputStyle} type="number" step="any"
            value={cfg[key]} onChange={e => set(key, Number(e.target.value))} /></Field>)}</div>
          {cfg.mode !== "mujoco" && <Field label="Exclude last seconds on timeout (s)">
            <input className={inputStyle} type="number" min={0} step="0.1" value={cfg.trim_end_s}
              onChange={e => set("trim_end_s", Number(e.target.value))} />
            <span className="text-xs">0 keeps the full task. Next Episode keeps footage up to the time you press it.</span>
          </Field>}
          <div className="flex flex-wrap gap-3 text-sm">
            <label><input className="mr-1" type="checkbox" checked={cfg.preview} onChange={e => set("preview", e.target.checked)} /> Preview</label>
            {cfg.mode !== "mocopi" && <label><input className="mr-1" type="checkbox" checked={cfg.resume_dataset} onChange={e => set("resume_dataset", e.target.checked)} /> Resume Dataset</label>}
            {cfg.mode === "mocopi" && <label><input className="mr-1" type="checkbox" checked={cfg.fake} onChange={e => set("fake", e.target.checked)} /> Fake inputs</label>}
          </div>
          {cfg.mode === "human-gripper" && <>
            <Field label="Calibration JSON">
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
                .then(setCalibrationData).catch(e => setError(e.message))}>Inspect calibration</Button>
            {calibrationData !== null && <pre className="max-h-60 overflow-auto text-xs">{JSON.stringify(calibrationData, null, 2)}</pre>}
            <div className={fields}>
              <Field label="Active arms"><select className={inputStyle} value={cfg.side} onChange={e => set("side", e.target.value)}>
                <option value="left">Left</option><option value="right">Right</option><option value="">Dual</option>
              </select></Field>
              <Field label="IK mode"><select className={inputStyle} value={cfg.ik_mode} onChange={e => set("ik_mode", e.target.value)}>
                <option value="hand-6dof">hand-6dof（手先の位置と向き）</option>
                {["hand-6dof-upper-arm", "collision-aware", "position-only"].map(k => <option key={k}>{k}</option>)}
              </select></Field>
              <Field label="Conversion"><select className={inputStyle} value={cfg.conversion} onChange={e => set("conversion", e.target.value)}>
                <option value="batch">Capture first</option><option value="episode">Each episode</option>
              </select></Field>
            </div>
            {cfg.side && <Field label="Idle arm · 8 CAD degrees"><input className={inputStyle} value={cfg.park} onChange={e => set("park", e.target.value)} /></Field>}
            <Field label="World reference ID"><input className={inputStyle} value={cfg.reference_id} onChange={e => set("reference_id", e.target.value)} /></Field>
            <Field label="Base reference marks · optional for neutral-pose calibration">
              <textarea className={inputStyle} rows={3} placeholder={Array(3).fill(`${cfg.side || "left"} X Y Z`).join("\n")}
                value={cfg.reference_points} onChange={e => set("reference_points", e.target.value)} />
            </Field>
            <Field label="Reference time limit (s)"><input className={inputStyle} type="number" value={cfg.reference_time_s}
              onChange={e => set("reference_time_s", Number(e.target.value))} /></Field>
            <Field label="Static workcell YAML"><input className={inputStyle} value={cfg.obstacles} onChange={e => set("obstacles", e.target.value)} /></Field>
            {cfg.side && <div className="space-y-2 rounded-lg border border-border p-3">
              <Field label="Cube scene YAML (optional)"><input className={inputStyle} value={cfg.cube_scene}
                onChange={e => set("cube_scene", e.target.value)} />
                <span className="text-xs">片腕のCube操作では、実測した机、Cubeの寸法と開始・配置位置を指定します。</span>
              </Field>
              <Button size="sm" variant="outline" disabled={!cfg.obstacles.trim() || !cfg.cube_scene.trim()}
                onClick={() => void checkCubeSetup()}>Check Cube setup</Button>
              {checkedCube?.paths === cubePaths && <p role="status" className="text-sm">
                {checkedCube.setup.table_name} · 天板 Z {checkedCube.setup.table_top_m.toFixed(3)} m · 開始 XY ({checkedCube.setup.cube_start_xy_m.join(", ")}) → 配置 XY ({checkedCube.setup.cube_goal_xy_m.join(", ")}) m
              </p>}
            </div>}
          </>}
          {cfg.mode === "mocopi" && <Field label="World reference ID"><input className={inputStyle} value={cfg.reference_id} onChange={e => set("reference_id", e.target.value)} /></Field>}
          {cfg.mode !== "mujoco" ? <details className="space-y-4 rounded-lg border p-3">
            <summary className="cursor-pointer text-sm font-medium">Physical cameras</summary>
            <MocopiCameraSettings api={api} cameras={{ head: cfg.camera, wrist_left: cfg.wrist_cameras.left ?? wristDefaults,
              wrist_right: cfg.wrist_cameras.right ?? wristDefaults }} change={changeCamera} seed={seedCameras}
              fake={cfg.fake && cfg.mode === "mocopi"} fps={cfg.fps} onBusy={setCameraTestBusy} />
          </details> : <p className="text-sm text-muted-foreground">Virtual overview and wrist cameras from MuJoCo.</p>}
          {cfg.mode !== "mujoco" && <details className="space-y-4 rounded-lg border p-3">
            <summary className="cursor-pointer text-sm font-medium">Devices and tracking</summary>
            <div className="flex flex-wrap gap-2"><Button type="button" size="sm" variant="outline" onClick={() => void refreshPorts()}>List serial ports</Button></div>
            <div className={fields}>
              <Field label="UDP listen IP"><input className={inputStyle} value={cfg.host} onChange={e => set("host", e.target.value)} /></Field>
              <Field label="UDP port"><input className={inputStyle} type="number" value={cfg.port} onChange={e => set("port", Number(e.target.value))} /></Field>
              <Field label="Sender IP (optional)"><input className={inputStyle} value={cfg.source_ip} onChange={e => set("source_ip", e.target.value)} /></Field>
              <Field label="Tracking mode"><select className={inputStyle} value={cfg.tracking_mode} onChange={e => set("tracking_mode", e.target.value)}><option value="upper_body">Upper body</option><option value="standard">Standard</option></select></Field>
            </div>
            {cfg.mode === "human-gripper" && (["left", "right"] as const).map(side => {
              if (cfg.side && cfg.side !== side) return null;
              const gripper: Gripper = cfg.grippers[side] ?? { port: "", motor_calibration: "", sensor_id: "", mount_id: "" };
              const portOptions = gripper.port && !ports.includes(gripper.port) ? [gripper.port, ...ports] : ports;
              const autoInvert = gripperInvertDefaults?.[side];
              return <div key={side} className="space-y-3 border-t pt-3">
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <h3 className="text-sm font-medium">{side === "left" ? "Left (HumanGripper_L)" : "Right (HumanGripper_R)"}</h3>
                  <Button type="button" size="sm" variant="outline" onClick={() => setFindingPortSide(side)}>
                    Find port
                  </Button>
                </div>
                <div className="grid gap-3 sm:grid-cols-2">
                  <Field label="port">
                    <select className={inputStyle + " w-full"} value={gripper.port}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, port: e.target.value } })}>
                      <option value="">Select a port (or click Find port)</option>
                      {portOptions.map(p => <option key={p} value={p}>{p}</option>)}
                    </select>
                  </Field>
                  <Field label="motor calibration">
                    <input className={inputStyle + " w-full"} value={gripper.motor_calibration}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, motor_calibration: e.target.value } })} />
                  </Field>
                  <Field label="sensor id">
                    <input className={inputStyle + " w-full"} value={gripper.sensor_id}
                      onChange={e => set("grippers", { ...cfg.grippers, [side]: { ...gripper, sensor_id: e.target.value } })} />
                  </Field>
                  <Field label="mount id">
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
                      <option value="auto">Automatic{autoInvert === undefined ? "" : autoInvert ? " (inverted)" : " (as calibrated)"}</option>
                      <option value="calibrated">As calibrated</option>
                      <option value="inverted">Invert open / close</option>
                    </select>
                  </Field>
                </div>
              </div>;
            })}
          </details>}
          <div className="flex flex-wrap items-center gap-2">
            <Button onClick={start} disabled={cameraTestBusy && cfg.mode !== "mujoco"}>Start Recording</Button>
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
            <select aria-label="Recover recording" className={inputStyle} value={id} onChange={e => { setStatus(null); setId(e.target.value); }}>
              <option value="">Open a saved session</option>
              {sessions.map(s => <option key={s.id} value={s.id}>{s.settings.repo_id} · {s.saved_episodes} · {s.phase}</option>)}
            </select>
          </div>
        </fieldset>
        <div className="space-y-5">
          <section className={panel + " space-y-4"}>
            <div className="flex items-center justify-between gap-2">
              <h2 className="text-lg font-semibold">Episode progress</h2>
              <span className="rounded-full border bg-muted px-3 py-1 text-xs uppercase tracking-wide">{phase ?? "idle"}</span>
            </div>
            <div className="grid grid-cols-3 gap-2 md:grid-cols-6">
              {[
                ["Episode", status ? status.current_episode + "/" + status.total_episodes : "—"],
                ["Attempted", status?.attempted_episodes ?? 0], ["Saved", status?.saved_episodes ?? 0],
                ["Rejected", status?.rejected_episodes ?? 0], ["Converted", status?.converted_episodes ?? 0],
                ["Failed", status?.failed_episodes ?? 0],
              ].map(([name, amount]) => <div key={name} className="rounded-lg border p-2"><p className="text-xs text-muted-foreground">{name}</p><p className="text-xl tabular-nums">{amount}</p></div>)}
            </div>
            <div className="flex flex-wrap gap-4 text-sm text-muted-foreground">
              {status?.remaining_s != null && <span>Remaining {status.remaining_s.toFixed(1)} s</span>}
              {status && <span>Disk free {(status.disk_free_bytes / 1e9).toFixed(1)} GB</span>}
              <span>Right / Left / Esc · Space pauses</span>
            </div>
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
                  <p className="text-xs text-muted-foreground">物体を元の位置に戻し、残り 3 秒までに両手のグリッパーを正面で構えてください（→ でリセット終了）。</p>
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
                <Button variant="outline" disabled={busy || Boolean(selectedMark) || !["recording","countdown","resetting"].includes(phase!)} onClick={() => control("next")}>{phase === "resetting" ? "Skip Reset" : "Next Episode"}</Button>
                <Button variant="outline" disabled={busy || phase !== "recording"} onClick={() => control("rerecord")}>Re-record Episode</Button>
                <Button variant="outline" disabled={busy || !["recording","countdown","resetting","paused"].includes(phase!)} onClick={() => control(phase === "paused" ? "resume" : "pause")}>{phase === "paused" ? "Resume" : "Pause"}</Button>
                <Button variant="destructive" disabled={busy} onClick={() => control("stop")}>Stop Recording</Button>
              </>}
              {!isRunning && status && <>
                <Button variant="outline" onClick={() => control("restart")}>Resume Session</Button>
                <Button variant="outline" disabled={status.settings.raw_only || status.saved_episodes === status.converted_episodes} onClick={() => control("export")}>Convert Saved Episodes</Button>
                {status.episodes.some(row => row.can_retry_ik) && <Button variant="outline" disabled={busy}
                  onClick={() => control("retry-ik")}>IK 不合格テイクを再変換</Button>}
              </>}
              {!isRunning && status?.dataset && <Button variant="outline"
                onClick={() => void run("/sessions/" + id + "/verify/dataset", {}, true)}>Verify Dataset</Button>}
              {status?.dataset && <Button onClick={() => navigate("/upload", { state: { datasetInfo: {
                dataset_repo_id: status.dataset!.repo_id, num_episodes: status.dataset!.episodes,
                single_task: status.settings.task, fps: status.settings.fps, source: "local",
              } } })}>Review / Upload Dataset</Button>}
            </div>
          </section>
          <section className={panel + " space-y-4"}>
            <div className="flex items-center justify-between"><h2 className="text-lg font-semibold">MuJoCo preview</h2><span className="text-xs text-muted-foreground">{preview?.ik_mode ?? "Waiting for tracking"}</span></div>
            {status?.cube_setup && <p className="text-sm text-muted-foreground">衝突判定にセッションの机 {status.cube_setup.table_name}（天板 Z {status.cube_setup.table_top_m.toFixed(3)} m）を使用</p>}
            <div className="h-[320px] overflow-hidden rounded-lg bg-muted/40">
              <UrdfViewer pinBundledModel robotModel="dual_scorpion" recordedFrame={{ joints: preview?.joints ?? {}, motor_positions: {} }} />
            </div>
            {preview?.error && <p className="text-sm text-amber-500">{preview.error}</p>}
            {preview?.updated_at && (!isRunning || Date.now() / 1000 - preview.updated_at > 1.8) && <p className="text-sm text-muted-foreground">Preview paused or stale</p>}
            {status?.settings.mode === "mujoco" && isRunning && <div className="grid grid-cols-2 gap-2">
              {virtualTargets.map((value, index) => <label key={index} className="text-xs">
                {index < 8 ? "Right" : "Left"} {index % 8 === 7 ? "gripper" : "joint " + (index % 8 + 1)} · {value}°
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
                <b>{name}</b> · {data.hz.toFixed(1)} Hz · age {data.age_s.toFixed(2)} s
                {data.count != null && <div>Count {data.count} · physical {data.physical_deg?.toFixed(1)}° · CAD {data.joint_deg?.toFixed(1)}°</div>}
                {data.gaps != null && <div>Frame gaps {data.gaps} · invalid {data.invalid} · epoch {data.epoch} · bones {data.bones?.join(", ")}</div>}
                {data.read_duration_s != null && <div>Read latency {(data.read_duration_s * 1000).toFixed(1)} ms</div>}
                {data.width && <div>Saved {data.width}×{data.height} · {data.actual_fourcc ?? data.fourcc} · writer {data.writer?.queue_size ?? "—"}/{data.writer?.queue_capacity ?? "—"}</div>}
                {data.error && <div className="text-red-400">{data.error}</div>}
              </div>)}
              {Object.entries(preview?.tcp ?? {}).map(([side, detail]) => <div key={side}>{side} TCP · {(detail.position_error_m * 1000).toFixed(1)} mm · {detail.orientation_error_deg.toFixed(1)}°</div>)}
              {preview?.contacts && <p className={preview.contacts.length ? "text-red-400" : ""}>Model contacts {preview.contacts.length}</p>}
            </div>
          </section>
        </div>
      </div>
      <details ref={tableCalibration} className={panel + " space-y-3"}>
        <summary className="cursor-pointer text-lg font-semibold">Table calibration</summary>
        <p className="text-sm text-muted-foreground">Calibrate in the Mocopi app first. For pivot takes keep the same fixed finger corner on the table-edge mark and tilt slowly in several directions.</p>
        <div className="flex flex-wrap gap-2">
          <Button variant="outline" size="sm" onClick={openPivotGuide}>机上校正ガイド</Button>
          <Button variant="outline" size="sm" disabled={busySetup || !cfg.reference_id} onClick={() => void captureCalibrationTake()}>Record calibration take</Button>
        </div>
        {status?.settings.raw_only && status.saved_episodes > 0 && <p className="text-sm">Raw folder · {status.episodes.find(row => row.status === "accepted")?.raw}</p>}
        <div className={fields}>
          <Field label="Calibration step"><select className={inputStyle} value={calibrationJob.command}
            onChange={e => setCalibrationJob(old => ({ ...old, command: e.target.value }))}><option value="cad">CAD contact guide</option>
            <option value="pivot">Fit and validate pivot takes</option><option value="calibrate">Build calibration from measured recipe</option>
            <option value="rigidity">Independent rigidity validation</option></select></Field>
          <Field label="Calibration side"><select className={inputStyle} value={calibrationJob.side}
            onChange={e => setCalibrationJob(old => ({ ...old, side: e.target.value }))}><option value="left">Left</option><option value="right">Right</option></select></Field>
          {["pivot", "calibrate"].includes(calibrationJob.command) && <>
            <Field label="Pivot mode"><select className={inputStyle} value={calibrationJob.pivot_mode}
              onChange={e => setCalibrationJob(old => ({ ...old, pivot_mode: e.target.value as "strict" | "mocopi" }))}>
              <option value="mocopi">Mocopi 補正（50 mm）</option>
              <option value="strict">高精度厳密（5 mm）</option>
            </select></Field>
            <Field label="Max contact (mm, optional)"><input className={inputStyle} type="number" step="any"
              placeholder={calibrationJob.pivot_mode === "mocopi" ? "50" : "5"}
              value={calibrationJob.max_contact_mm}
              onChange={e => setCalibrationJob(old => ({ ...old, max_contact_mm: e.target.value }))} /></Field>
          </>}
          {calibrationFields.map(field => <Field key={field} label={field === "closed_cad_deg" ? "Closed CAD angle (optional)" :
            field === "view_mapping" ? "With Camera mapping (auto-detect if blank)" : field.replace(/_/g, " ")}><input className={inputStyle}
            type={field === "closed_cad_deg" ? "number" : "text"} step={field === "closed_cad_deg" ? "any" : undefined}
            value={calibrationJob[field as keyof typeof calibrationJob]} onChange={e => setCalibrationJob(old => ({ ...old, [field]: e.target.value }))} /></Field>)}
        </div>
        {savedGripperEndpoints && ["cad", "calibrate"].includes(calibrationJob.command) && <p className="text-xs text-muted-foreground">
          Leave the angle blank to use the saved With Camera gripper endpoints.
        </p>}
        <Button disabled={busy || (calibrationJob.command === "calibrate" && !calibrationJob.recipe)} onClick={() => void run("/calibration-jobs", {
          ...calibrationJob,
          max_contact_mm: calibrationJob.max_contact_mm.trim() ? Number(calibrationJob.max_contact_mm) : null,
          closed_cad_deg: savedGripperEndpoints ? null : Number(calibrationJob.closed_cad_deg),
          calibration: cfg.calibration || null,
        }, true)}>Run calibration step</Button>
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
      <section className={panel + " space-y-3"}>
        <div className="flex flex-wrap items-center justify-between gap-2"><h2 className="text-lg font-semibold">Episode review</h2>
          {status?.settings.mode === "human-gripper" && !status.cube_setup &&
            <input aria-label="Cube scene YAML for this session" placeholder="Cube scene YAML" className={inputStyle} value={cubeScene} onChange={e => setCubeScene(e.target.value)} />}</div>
        {!isRunning && status?.settings.mode === "human-gripper" && <div className="flex flex-wrap gap-2">
          <input aria-label="Rebuild dataset Repo ID" placeholder="New Repo ID" className={inputStyle}
            value={rebuildRepo} onChange={e => setRebuildRepo(e.target.value)} />
          <Button variant="outline" disabled={busy || !rebuildRepo || !selectedTakes.length}
            onClick={() => void run("/sessions/" + id + "/rebuild/dataset", {
              repo_id: rebuildRepo, attempts: selectedTakes, ik_mode: cfg.ik_mode,
            }, true)}>Rebuild selected takes using {cfg.ik_mode}</Button>
        </div>}
        {status?.episodes.slice().reverse().map(row => <details className="rounded-lg border p-3" key={row.attempt}
          onToggle={event => { if (!event.currentTarget.open && playbackTake === row.attempt) setPlaybackTake(null); }}>
          <summary className="cursor-pointer text-sm">Take {row.attempt + 1} · {row.status}{row.dataset_episode_index != null ? " · Dataset episode " + row.dataset_episode_index : ""}{row.reason ? " · " + row.reason : ""}</summary>
          <div className="space-y-2 pt-2 text-sm">
            <p>{status.settings.task} · {row.raw} · {row.frame_count ?? "—"} camera frames · {row.duration_s?.toFixed(2) ?? "—"} s</p>
            {row.quality?.camera && <div className="grid gap-2 md:grid-cols-3">{Object.entries(row.quality.camera).map(([role, quality]) =>
              <CameraQuality key={role} role={role} quality={quality} />)}</div>}
            <pre className="max-h-52 overflow-auto rounded bg-muted/50 p-2 text-xs">{JSON.stringify({ calibration: row.calibration_id, quality: row.quality, metrics: row.metrics }, null, 2)}</pre>
            {!isRunning && status.settings.mode === "human-gripper" && ["accepted", "converted"].includes(row.status) &&
              <label className="block"><input type="checkbox" checked={selectedTakes.includes(row.attempt)}
                onChange={e => setSelectedTakes(old => e.target.checked ? [...old, row.attempt] : old.filter(item => item !== row.attempt))} />
                {" "}Include in rebuilt Dataset</label>}
            {!isRunning && row.status === "accepted" && !status.settings.raw_only &&
              <Button size="sm" variant="outline" onClick={() => void run("/sessions/" + id + "/attempt/" + row.attempt + "/exclude", {})}>Exclude from conversion</Button>}
            {row.dataset_episode_index != null && status.dataset && <Button size="sm" variant="outline"
              onClick={() => reviewEpisode(status.dataset!.repo_id, row.dataset_episode_index!)}>View video and channels</Button>}
            {status.settings.mode !== "mujoco" && ["accepted", "converted", "rejected", "failed"].includes(row.status) &&
              <Button size="sm" variant="outline"
                onClick={() => setPlaybackTake(current => current === row.attempt ? null : row.attempt)}>
                {playbackTake === row.attempt ? "再生を閉じる" : "テイクを再生"}
              </Button>}
            {playbackTake === row.attempt && <MocopiTakePlayback key={`${id}/${row.attempt}/${row.plan ?? ""}`}
              api={api} baseUrl={baseUrl} path={`${root}/sessions/${id}/attempt/${row.attempt}/playback`}
              initialCalibration={row.quality?.passes && row.reference ? playbackClosure?.path : undefined}
              calibrations={row.quality?.passes && row.reference ? playbackCalibrations : []} />}
            {Boolean(row.trim_end_s) && <p>Dataset tail excluded · {row.trim_end_s} s</p>}
            <div className="flex flex-wrap gap-2">
              {((status.settings.mode === "mocopi" && row.status === "converted") ||
                (status.settings.mode === "human-gripper" && row.quality?.passes && row.reference)) &&
                <Button size="sm" variant="outline" disabled={busy || isRunning || job?.status === "running"}
                  onClick={() => void run("/sessions/" + id + "/evaluation/run", { command: "compare", attempt: row.attempt }, true)}>IK 比較</Button>}
              {row.plan && (["replay", "cube"] as const).map(command => <Button key={command}
                size="sm" variant="outline" disabled={busy || isRunning || job?.status === "running" || (command === "cube" && !status.cube_setup && !cubeScene.trim())}
                onClick={() => void run("/sessions/" + id + "/evaluation/run", { command, attempt: row.attempt,
                  scene: command === "cube" && !status.cube_setup ? cubeScene.trim() : null }, true)}>
                {command === "replay" ? "MuJoCo Replay" : "Evaluate Cube"}
              </Button>)}
              {status.settings.mode === "human-gripper" && row.plan && row.status === "converted" &&
                <Button size="sm" variant="outline" disabled={busy || isRunning || status.settings.fake || job?.status === "running"}
                  title={status.settings.fake ? "実機再生には実収録が必要です" : undefined}
                  onClick={() => setHardwareAttempt(row.attempt)}>実機再生</Button>}
            </div>
          </div>
        </details>)}
        {status?.dataset && episode && <EpisodeViewer key={episode.episode_index} simulationOnly
          repoId={status.dataset.repo_id} detail={episode}
          onNavigate={index => reviewEpisode(status.dataset!.repo_id, index)} />}
        {job && <div className="rounded-lg border p-3 text-sm"><b>Job {job.status}</b>{job.error && <p role="alert">{job.error}</p>}
          {Array.isArray((job.result as { files?: string[] } | undefined)?.files) &&
            <ul className="flex gap-3 py-2">{(job.result as { files: string[] }).files.map(name =>
              <li key={name}><a className="underline" href={baseUrl + root + "/jobs/" + jobId + "/files/" + name}>{name.split("/").pop()}</a></li>)}</ul>}
          {job.result != null && <>
            <IKComparison result={job.result} artifactBase={baseUrl + root + "/jobs/" + jobId + "/files/"} />
            <CubeResult result={job.result} />
            <details><summary>Job details</summary><pre className="mt-2 max-h-64 overflow-auto text-xs">{JSON.stringify(job.result, null, 2)}</pre></details>
          </>}</div>}
      </section>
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

type IKStats = { rmse?: number; p95?: number; max?: number };
type ArmMetrics = {
  position_error_m?: IKStats; orientation_error_deg?: IKStats; upper_arm_direction_error_deg?: IKStats; success_rate?: number;
  ik_success_rate?: number; stats?: Record<string, IKStats>; velocity_deg_s?: IKStats;
  acceleration_deg_s2?: IKStats; jerk_deg_s3?: IKStats;
};
function IKComparison({ result, artifactBase }: { result: unknown; artifactBase: string }) {
  const comparison = result as { attempt?: number; plot?: string; metrics?: Record<string, {
    arms?: Record<string, ArmMetrics>; left?: ArmMetrics; right?: ArmMetrics; collision_rate?: number; ik_time_ms?: IKStats;
  }> };
  if (!comparison.metrics) return null;
  const number = (x?: number | null) => x == null ? "—" : x.toFixed(2);
  const columns = ["IK", "Arm", "TCP RMSE (mm)", "TCP P95 (mm)", "TCP max (mm)", "Orientation RMSE (°)",
    "Upper arm RMSE (°)", "IK success (%)", "Contact (%)", "Velocity P95 (°/s)", "Acceleration P95 (°/s²)",
    "Jerk P95 (°/s³)", "IK time P95 (ms)"];
  return <div className="my-3 overflow-x-auto">
    <table className="w-full border-collapse text-left text-xs tabular-nums">
      <caption className="pb-2 text-left font-medium">IK比較結果{comparison.attempt != null && ` · テイク ${comparison.attempt + 1}`}</caption>
      <thead><tr>{columns.map(column => <th key={column} scope="col" className="border-b p-2">{column}</th>)}</tr></thead>
      <tbody>{Object.entries(comparison.metrics).flatMap(([mode, values]) =>
        (["left", "right"] as const).map(side => {
          const arm = values.arms?.[side] ?? values[side];
          if (!arm) return null;
          const position = (key: keyof IKStats) => arm.position_error_m?.[key] != null
            ? arm.position_error_m[key]! * 1000 : arm.stats?.tcp_position_error_mm?.[key];
          const rate = arm.success_rate ?? arm.ik_success_rate;
          return <tr key={mode + side} className="border-b">
            <th scope="row" className="whitespace-nowrap p-2 font-medium">{mode}</th><td className="p-2">{side}</td>
            {[position("rmse"), position("p95"), position("max"),
              arm.orientation_error_deg?.rmse ?? arm.stats?.tcp_orientation_error_deg?.rmse,
              arm.upper_arm_direction_error_deg?.rmse ?? arm.stats?.upper_arm_orientation_error_deg?.rmse,
              rate == null ? null : rate * 100,
              values.collision_rate == null ? null : values.collision_rate * 100,
              arm.velocity_deg_s?.p95 ?? arm.stats?.joint_speed_abs_deg_s?.p95,
              arm.acceleration_deg_s2?.p95 ?? arm.stats?.joint_acceleration_abs_deg_s2?.p95,
              arm.jerk_deg_s3?.p95, values.ik_time_ms?.p95,
            ].map((value, index) => <td key={index} className="p-2">{number(value)}</td>)}
          </tr>;
        }))}</tbody>
    </table>
    {comparison.plot && <img className="mt-4 max-h-96 max-w-full rounded border" alt="IK 比較グラフ" src={artifactBase + comparison.plot} />}
  </div>;
}
