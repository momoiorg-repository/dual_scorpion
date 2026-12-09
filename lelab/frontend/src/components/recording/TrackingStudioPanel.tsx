import { useCallback, useEffect, useState } from "react";
import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import { Button } from "@/components/ui/button";
import type { ManagedCamera as Camera } from "@/lib/cameraConfig";
import CharucoCalibrationGuide from "./CharucoCalibrationGuide";
import LiveSensorMonitor, {
  MultiSensorTelemetryView,
  type EncoderTelemetry,
  type ImuStreamTelemetry,
  type MocopiTelemetry,
  type WristCameraTelemetry,
} from "./LiveSensorMonitor";
import OpticalCalibrationControls, { MarkerBoardEditor, MultiMarkerMountCalibration } from "./OpticalCalibrationControls";
import TrackingGuidedWizard, { type WizardTargetMode } from "./TrackingGuidedWizard";
import WitMotionSetup from "./WitMotionSetup";
import TrackingReview from "./TrackingReview";

type ProfileItem = { name: string; path: string; meta: Record<string, unknown> };
type TrackingState = {
  detector_backend: string;
  active_live_monitor_id?: string | null;
  witmotion_addresses?: Record<string, string>;
  bleak_available?: boolean;
  cad_tcp_defaults?: Record<string, { tcp_to_contact_m: number[]; tcp_to_grasp_m: number[] }>;
  profiles: {
    intrinsics: ProfileItem[];
    extrinsics: ProfileItem[];
    imu: ProfileItem[];
    base: ProfileItem[];
    boards: ProfileItem[];
    tcp?: ProfileItem[];
    mocopi_world?: ProfileItem[];
    setups?: ProfileItem[];
    encoders?: ProfileItem[];
  };
  tracking_modes: { id: string; label: string; requires_mocopi: boolean }[];
  tcp_offset_modes: { id: string; label: string }[];
  ik_modes: { id: string; label: string }[];
};

type ConvertResult = {
  job_id: string;
  tracking_mode: string;
  ik_mode: string;
  tcp_offset_mode: string;
  summary: {
    frames: number;
    collision_frames: number;
    collision_rate: number;
    sides: Record<
      string,
      {
        tracking_availability: number;
        horizontal_span_xy_mm: number;
        ik_pos_rmse_mm: number;
        ik_ori_rmse_deg: number;
        max_joint_vel_deg_s: number;
        rms_joint_jerk_deg_s3: number;
      }
    >;
  };
  video_url: string | null;
  plan_path: string;
  csv_url: string;
  plan_url: string;
  dataset_manifest: Record<string, unknown> | null;
  dataset_error?: string | null;
  review_url?: string;
};

type ConversionJob = { job_id: string; status: string; total: number;
  results: { attempt: number | string | null; result: ConvertResult | null; error: string | null }[] };
type OpticalTake = {
  capture_id: string;
  raw_dir: string;
  repo_id: string | null;
  task: string;
  recorded_at: string;
  tracking_mode: CaptureMode;
  active_sides: Side[];
  status: "complete" | "error";
  frames: number;
  selection: "accepted" | "discarded" | "pending";
};

type CompareResult = {
  job_id: string;
  summary: {
    modes: Record<
      string,
      {
        collision_rate: number;
        sides: Record<
          string,
          {
            tracking_availability: number;
            horizontal_span_xy_mm: number;
            ik_tcp_position_error_m: { rmse: number };
            ik_tcp_orientation_error_deg: { rmse: number };
            max_joint_velocity_deg_s: number;
            rms_joint_jerk_deg_s3: number;
          }
        >;
      }
    >;
  };
  skipped: Record<string, string>;
  plot_url: string;
  csv_url: string;
  json_url: string;
};

type CaptureStatus = {
  capture_id: string;
  active: boolean;
  phase: string;
  raw_dir: string;
  hud: {
    elapsed_s?: number;
    frames?: number;
    imu_samples?: number;
    imu_devices?: Record<string, unknown>;
    imu_streams?: Record<string, ImuStreamTelemetry>;
    wrist_cameras?: Record<string, WristCameraTelemetry>;
    encoders?: Record<string, EncoderTelemetry>;
    mocopi?: MocopiTelemetry;
    camera_moved?: boolean;
    mocopi_frames?: number;
    detected_tags?: number[];
    sides?: Record<
      string,
      {
        valid: boolean;
        status: string;
        confidence: number;
        reprojection_rmse_px: number | null;
        world_xyz_m: number[] | null;
      }
    >;
  };
  error: string | null;
  convert_result: ConvertResult | null;
};

const inputStyle = "min-w-0 rounded-md border border-border bg-background px-2.5 py-1.5 text-sm";
type Side = "left" | "right";
type MarkerVisibility = {
  id: number;
  target?: string;
  rigidity?: string;
  size_mm?: number;
  frames: number;
  enabled: boolean;
  detection_rate?: number;
  median_short_edge_px: number | null;
  median_incidence_deg?: number | null;
  median_reprojection_rmse_px?: number | null;
  mean_pose_confidence?: number | null;
};
type MarkerDiagnostic = {
  marker_id: number;
  target: string;
  rigidity: string | null;
  enabled: boolean;
  size_mm: number | null;
  detected: boolean;
  min_edge_px: number | null;
  area_px2: number | null;
  incidence_deg: number | null;
  reprojection_rmse_px: number | null;
  ambiguity: boolean | null;
  pose_confidence: number | null;
};
type ImuTrackMetric = {
  available: boolean;
  reason?: string;
  rmse_3d_deg?: number;
  max_3d_deg?: number;
  tilt_rmse_deg?: number;
  tilt_max_deg?: number;
  yaw_rmse_deg?: number;
  yaw_max_deg?: number;
  yaw_drift_deg?: number;
};
type ImuOrientationEvalResult = {
  side: "left" | "right";
  frames: number;
  duration_s: number;
  imu_samples: number;
  onboard_9axis: ImuTrackMetric;
  imu_6axis: ImuTrackMetric;
  apriltag_eskf: ImuTrackMetric;
  magnetic_interference_suspected: boolean;
  recommended_mode: string;
  summary: string;
  report_url?: string;
  series: Record<string, number>[];
};
type VisibilityCheck = {
  frames: number;
  duration_s: number;
  camera_moved: boolean;
  table_verified_frames: number;
  table_markers: MarkerVisibility[];
  sides: Partial<
    Record<
      Side,
      {
        valid_frames: number;
        detection_rate?: number;
        longest_untracked_ms: number;
        mean_pose_confidence?: number;
        median_reprojection_rmse_px?: number | null;
        markers: MarkerVisibility[];
      }
    >
  >;
};
type CaptureMode = "mode_c_apriltag" | "mode_d_apriltag_imu" | "mode_e_apriltag_imu_mocopi";
type ImuSource = "udp" | "serial" | "wt901blecl";
const panel = "rounded-xl border border-border bg-card p-5";
const calibrationSections = new Map([
  ["charuco", "charuco-calibration"],
  ["table", "tracking-table-extrinsics"],
  ["gripper", "tracking-gripper-calibration"],
]);
const TABS = [
  { id: "wizard", label: "0. 全16工程 Wizard" },
  { id: "apriltag", label: "1. AprilTag 生成・検出" },
  { id: "calibration", label: "2. カメラ・座標校正" },
  { id: "imu", label: "3. 6軸 IMU" },
  { id: "capture", label: "4. 光学収録 (Mode C/D/E)" },
  { id: "analyze", label: "5. 再変換・比較・評価" },
] as const;

type TabId = (typeof TABS)[number]["id"];

export default function TrackingStudioPanel({
  api,
  baseUrl,
  headCamera,
  sessionId,
  selectedAttempt,
  legacyCalibrationPath,
  captureSetup,
  initialTab,
}: {
  api: <T,>(path: string, body?: unknown) => Promise<T>;
  baseUrl: string;
  headCamera: Camera;
  sessionId?: string;
  selectedAttempt?: number | null;
  legacyCalibrationPath?: string;
  captureSetup?: {
    grippers: Record<string, unknown>; wrist_cameras: Record<string, Camera>;
    mocopi: { host: string; port: number; source_ip: string | null; reference_id: string };
  };
  initialTab?: TabId;
}) {
  const root = "/mocopi-recording/tracking";
  const calibrationLink = new URLSearchParams(window.location.search).get("calibration");
  const calibrationSection = calibrationSections.get(calibrationLink ?? "");
  const [tab, setTab] = useState<TabId>(initialTab ?? (calibrationSection ? "calibration" : "apriltag"));
  const [state, setState] = useState<TrackingState | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");

  // Selected profile paths
  const [intrinsicsPath, setIntrinsicsPath] = useState("");
  const [extrinsicsPath, setExtrinsicsPath] = useState("");
  const [imuLeftPath, setImuLeftPath] = useState("");
  const [imuRightPath, setImuRightPath] = useState("");
  const [baseRegPath, setBaseRegPath] = useState("");
  const [boardPath, setBoardPath] = useState(() => localStorage.getItem("lelab.tracking.board") ?? "");
  const [measuredMount, setMeasuredMount] = useState<{ path: string; side: Side }>();
  const [tcpPaths, setTcpPaths] = useState<Record<Side, string>>({ left: "", right: "" });
  const [mocopiRegPath, setMocopiRegPath] = useState("");
  const [profileName, setProfileName] = useState("");
  const [profilePath, setProfilePath] = useState("");
  const [encoderProfile, setEncoderProfile] = useState("");
  const [encoderViewMapping, setEncoderViewMapping] = useState("");
  const [collectionInput, setCollectionInput] = useState("");
  const [collectionResult, setCollectionResult] = useState<{ report_url: string } | null>(null);

  // Tab 1: AprilTag sheet + detect test
  const [sheetDpi, setSheetDpi] = useState(300);
  const [sheetPack, setSheetPack] = useState<{
    job_id: string;
    board_sha256: string;
    marker_count: number;
    table_marker_ids: number[];
    urls: Record<string, string>;
  } | null>(null);
  const [detectSource, setDetectSource] = useState<"camera" | "take" | "path">("camera");
  const [detectImagePath, setDetectImagePath] = useState("");
  const [detectFrameIdx, setDetectFrameIdx] = useState(0);
  const [detectResult, setDetectResult] = useState<{
    count: number;
    detections: {
      marker_id: number;
      area_px2: number;
      min_edge_px?: number;
      target?: string;
      rigidity?: string | null;
      enabled?: boolean;
      size_mm?: number | null;
      incidence_deg?: number;
      reprojection_rmse_px?: number;
      body_reprojection_rmse_px?: number;
      pose_confidence?: number | null;
    }[];
    marker_diagnostics?: MarkerDiagnostic[];
    body_estimates: Record<
      string,
      { valid: boolean; status: string; confidence: number; reprojection_rmse_px: number | null }
    >;
    annotated_url: string;
  } | null>(null);

  // Tab 2: Camera Intrinsics / Extrinsics / Robot Base
  const [intrName, setIntrName] = useState("head_camera");
  const [intrBoardType, setIntrBoardType] = useState<"charuco" | "chessboard">("charuco");
  const [intrSessionId, setIntrSessionId] = useState("");
  const [intrCapturedCount, setIntrCapturedCount] = useState(0);
  const [intrPreviewUrl, setIntrPreviewUrl] = useState("");
  const [intrFinished, setIntrFinished] = useState<{
    path: string;
    reprojection_error_px: number;
    image_size_wh: number[];
  } | null>(null);
  const [extResult, setExtResult] = useState<{
    path: string;
    board_path?: string;
    intrinsics_path?: string;
    reference_marker_id?: number;
    black_edge_sizes_mm?: number[];
    reprojection_error_px: number;
    detected_table_markers: number[];
    camera_world_xyz_m: number[];
    preview_url: string;
  } | null>(null);
  const [tableError, setTableError] = useState("");
  const [baseOriginXyz, setBaseOriginXyz] = useState("");
  const [baseEvidence, setBaseEvidence] = useState("");
  const [baseYawDeg, setBaseYawDeg] = useState(0);
  const [baseResult, setBaseResult] = useState<{ path: string; method: string } | null>(null);

  // Tab 3: IMU
  const [imuSourceType, setImuSourceType] = useState<ImuSource | "jsonl">("wt901blecl");
  const [imuHost, setImuHost] = useState("0.0.0.0");
  const [imuPort, setImuPort] = useState(12360);
  const [imuSerialPort, setImuSerialPort] = useState("");
  const [imuJsonlPath, setImuJsonlPath] = useState("");
  const [imuSide, setImuSide] = useState<"left" | "right">("left");
  const [imuFitRaw, setImuFitRaw] = useState("");
  const [imuCheckRaw, setImuCheckRaw] = useState("");
  const [imuLeverArm, setImuLeverArm] = useState("");
  const [imuMountResult, setImuMountResult] = useState<unknown>(null);
  const [imuProbe, setImuProbe] = useState<{
    connected: boolean;
    count: number;
    hz: number;
    latest: { accel_mps2: number[]; gyro_rads: number[] } | null;
  } | null>(null);
  const [imuCalResult, setImuCalResult] = useState<{
    path: string;
    sample_count: number;
    gravity_norm_mps2: number;
    gyro_noise_std_rads: number;
  } | null>(null);
  const [stationaryProfilePath, setStationaryProfilePath] = useState("");
  const [imuEvalRawDir, setImuEvalRawDir] = useState("");
  const [imuEvalResult, setImuEvalResult] = useState<ImuOrientationEvalResult | null>(null);
  const [wizardMode, setWizardMode] = useState<WizardTargetMode>("mode_d_apriltag_imu");
  const [liveMonitorActive, setLiveMonitorActive] = useState(false);

  // Tab 4: Live Mocopi-Optional Capture
  const [capRepoId, setCapRepoId] = useState("local/apriltag-demo");
  const [capTask, setCapTask] = useState("Pick and place the cube");
  const [capTrackMode, setCapTrackMode] = useState<CaptureMode>("mode_c_apriltag");
  const [capIkMode, setCapIkMode] = useState<"trajectory-opt" | "temporal-7dof" | "hand-6dof">("trajectory-opt");
  const [capOffsetMode, setCapOffsetMode] = useState("marker");
  const [capSides, setCapSides] = useState<"both" | "left" | "right">("both");
  const [visibility, setVisibility] = useState<{ settings: string; result: VisibilityCheck } | null>(null);
  const [checkingVisibility, setCheckingVisibility] = useState(false);
  const [capDuration, setCapDuration] = useState(20);
  const [capImuType, setCapImuType] = useState<"none" | ImuSource>("none");
  const [capRawOnly, setCapRawOnly] = useState(false);
  const [capExport, setCapExport] = useState(false);
  const [opticalTakes, setOpticalTakes] = useState<OpticalTake[]>([]);
  const [captureStatus, setCaptureStatus] = useState<CaptureStatus | null>(null);
  const [previewTick, setPreviewTick] = useState(0);

  // Tab 5: Convert / Compare / Experiments A-E
  const [anaAttempt, setAnaAttempt] = useState<number>(selectedAttempt ?? 0);
  const [anaRawDir, setAnaRawDir] = useState("");
  const [anaTrackMode, setAnaTrackMode] = useState("mode_c_apriltag");
  const [anaIkMode, setAnaIkMode] = useState("trajectory-opt");
  const [anaOffsetMode, setAnaOffsetMode] = useState("marker");
  const [anaFilterMode, setAnaFilterMode] = useState("raw");
  const [anaSides, setAnaSides] = useState<"both" | Side>("both");
  const [manualOffsetXyz, setManualOffsetXyz] = useState("");
  const [anaExportVideo, setAnaExportVideo] = useState(true);
  const [anaExportRepo, setAnaExportRepo] = useState("");
  const [convertRes, setConvertRes] = useState<ConvertResult | null>(null);
  const [conversion, setConversion] = useState<ConversionJob | null>(null);
  const [cmpTrackModes, setCmpTrackModes] = useState<string[]>([
    "mode_a_mocopi",
    "mode_c_apriltag",
    "mode_d_apriltag_imu",
  ]);
  const [cmpIkModes, setCmpIkModes] = useState<string[]>(["hand-6dof", "temporal-7dof", "trajectory-opt"]);
  const [compareRes, setCompareRes] = useState<CompareResult | null>(null);
  const [expKind, setExpKind] = useState<"A" | "B" | "C" | "D" | "E">("A");
  const [expAxis, setExpAxis] = useState<"x" | "y" | "xy">("x");
  const [expMeasuredDist, setExpMeasuredDist] = useState("");
  const [expSide, setExpSide] = useState<"left" | "right">("left");
  const [expRes, setExpRes] = useState<{ report_url?: string } | null>(null);

  useEffect(() => {
    if (selectedAttempt != null) {
      setAnaAttempt(selectedAttempt);
      setTab("analyze");
    }
  }, [selectedAttempt]);

  useEffect(() => {
    if (calibrationSection) document.getElementById(calibrationSection)?.scrollIntoView?.();
  }, [calibrationSection]);

  const refreshState = useCallback(async () => {
    try {
      const next = await api<TrackingState>(root + "/state");
      setState(next);
      const activeIntr = intrinsicsPath || next.profiles.intrinsics[0]?.path || "";
      const intrinsics = next.profiles.intrinsics.find(item => item.path === activeIntr) ?? next.profiles.intrinsics[0];
      const tableHash = next.profiles.boards.find(item => item.path === boardPath)?.meta.table_sha256;
      if (intrinsics) {
        setIntrinsicsPath(curr => curr || intrinsics.path);
      }
      if (intrinsics?.meta.calibration_id) {
        const matching = next.profiles.extrinsics.find(
          item =>
            item.meta.intrinsics_id === intrinsics.meta.calibration_id &&
            (!tableHash || item.meta.board_sha256 === tableHash),
        );
        if (matching) {
          setExtrinsicsPath(curr => curr || matching.path);
        }
      }
      const base = next.profiles.base.find(item => !tableHash || item.meta.table_sha256 === tableHash);
      if (base) setBaseRegPath(curr => curr || base.path);
      const leftImu = next.profiles.imu.find(i => i.meta?.side === "left" && i.meta?.valid === true);
      const rightImu = next.profiles.imu.find(i => i.meta?.side === "right" && i.meta?.valid === true);
      if (leftImu) setImuLeftPath(curr => curr || leftImu.path);
      if (rightImu) setImuRightPath(curr => curr || rightImu.path);
    } catch (e) {
      setError((e as Error).message);
    }
  }, [api, boardPath, intrinsicsPath]);

  useEffect(() => {
    void refreshState();
  }, [refreshState]);

  useEffect(() => {
    if ((tab !== "capture" && tab !== "analyze" && tab !== "imu") || captureStatus?.active) return;
    void api<OpticalTake[]>(root + "/captures").then(setOpticalTakes).catch(e => setError(e.message));
  }, [api, tab, captureStatus?.active]);

  // Poll active Mode C/D capture
  useEffect(() => {
    if (!captureStatus?.active) return;
    const id = captureStatus.capture_id;
    const timer = window.setInterval(() => {
      void api<CaptureStatus>(`${root}/capture/${id}`)
        .then(next => {
          setCaptureStatus(next);
          setPreviewTick(t => t + 1);
          if (!next.active && next.convert_result) {
            setConvertRes(next.convert_result);
          }
        })
        .catch(e => setError((e as Error).message));
    }, 350);
    return () => window.clearInterval(timer);
  }, [api, captureStatus?.active, captureStatus?.capture_id]);

  const conversionActive = conversion?.status === "running" || conversion?.status === "cancelling";
  useEffect(() => {
    if (!conversionActive || !conversion?.job_id) return;
    const timer = window.setInterval(() => {
      void api<ConversionJob>(`${root}/conversion-jobs/${conversion.job_id}`).then(result => {
        setConversion(result);
        const completed = [...result.results].reverse().find(row => row.result);
        if (completed?.result) setConvertRes(completed.result);
      }).catch(e => setError(e.message));
    }, 500);
    return () => window.clearInterval(timer);
  }, [api, conversionActive, conversion?.job_id]);

  async function runAction<T>(fn: () => Promise<T>): Promise<T | undefined> {
    setBusy(true);
    setError("");
    try {
      return await fn();
    } catch (e) {
      setError((e as Error).message);
      return undefined;
    } finally {
      setBusy(false);
    }
  }

  const cameraPayload = {
    device: headCamera.device,
    name: headCamera.name || "Head camera",
    enabled: true,
    width: headCamera.width || 1280,
    height: headCamera.height || 720,
    fps: headCamera.fps || 30,
    fourcc: headCamera.fourcc || "MJPG",
    rotation: headCamera.rotation || 0,
  };
  const jumpToStep = (targetTab: Exclude<TabId, "wizard">, elementId: string) => {
    setTab(targetTab);
    window.requestAnimationFrame(() => {
      const el = document.getElementById(elementId);
      if (!el) return;
      if (el instanceof HTMLDetailsElement) el.open = true;
      el.scrollIntoView?.({ behavior: "smooth", block: "start" });
    });
  };
  const imuBiasCandidates = (state?.profiles.imu ?? []).filter(p => p.meta?.side === imuSide);
  const selectedStationaryPath =
    stationaryProfilePath && imuBiasCandidates.some(p => p.path === stationaryProfilePath)
      ? stationaryProfilePath
      : imuCalResult?.path || imuBiasCandidates[0]?.path || "";
  const selectIntrinsics = (path: string) => {
    if (path !== intrinsicsPath) {
      setIntrinsicsPath(path);
      setExtrinsicsPath("");
      setExtResult(null);
    }
  };

  const activeSideList = capSides === "both" ? ["left", "right"] : [capSides];
  const visibilitySettings = JSON.stringify([cameraPayload, intrinsicsPath, extrinsicsPath, boardPath, capSides]);
  const visibilityResult = visibility?.settings === visibilitySettings ? visibility.result : null;
  const analysisSides = anaSides === "both" ? ["left", "right"] : [anaSides];
  const sharedProfiles = {
    intrinsics_path: intrinsicsPath || null, extrinsics_path: extrinsicsPath || null,
    board_path: boardPath || null, base_registration_path: baseRegPath || null,
    tcp_left_path: tcpPaths.left || null, tcp_right_path: tcpPaths.right || null,
    mocopi_registration_path: mocopiRegPath || null,
    imu_left_cal_path: imuLeftPath || null, imu_right_cal_path: imuRightPath || null,
    encoder_calibration_path: encoderProfile || legacyCalibrationPath || null,
  };
  const selectBoard = (path: string) => {
    setBoardPath(path); localStorage.setItem("lelab.tracking.board", path);
  };
  const captureOffsetDisabled = (id: string) => ["existing_pivot", "manual"].includes(id);
  const analysisOffsetDisabled = (id: string) => (anaTrackMode === "mode_a_mocopi" ?
    !["existing_pivot", "zero_offset"].includes(id) : id === "existing_pivot");
  const opticalTcpMissing = activeSideList.some(side => !tcpPaths[side as Side]);
  const missingRecordCalibration = !capRawOnly && (!baseRegPath || ((capOffsetMode === "optical_pivot" || capOffsetMode === "marker") && opticalTcpMissing));
  const imuCalMissing = !capRawOnly && capTrackMode !== "mode_c_apriltag" && activeSideList.some(side => !(side === "left" ? imuLeftPath : imuRightPath));
  const canExportCapture = !capRawOnly && !!sharedProfiles.encoder_calibration_path && capOffsetMode !== "zero_offset"
    && activeSideList.every(side => captureSetup?.grippers[side as Side]);
  const groupTakes = opticalTakes.filter(take => take.repo_id === capRepoId.trim());
  const acceptedTakes = groupTakes.filter(take => take.selection === "accepted");

  const reviewOpticalTake = (take: OpticalTake) => {
    setAnaRawDir(take.raw_dir);
    setAnaSides(take.active_sides.length === 1 ? take.active_sides[0] : "both");
    setAnaTrackMode(take.tracking_mode);
    setAnaFilterMode(take.tracking_mode === "mode_c_apriltag" ? "raw" : "eskf");
    setAnaOffsetMode(capOffsetMode || "marker");
    setTab("analyze");
  };

  const selectOpticalTake = (take: OpticalTake, selection: OpticalTake["selection"]) => runAction(async () => {
    const updated = await api<OpticalTake>(root + "/captures/" + take.capture_id + "/selection", { selection });
    setOpticalTakes(current => current.map(item => item.capture_id === take.capture_id ? updated : item));
  });

  const sourcePayload = () => {
    if (anaRawDir.trim()) return { raw_dir: anaRawDir.trim() };
    if (sessionId) return { session_id: sessionId, attempt: anaAttempt };
    throw new Error("保存済みセッションを開くか、raw フォルダパスを指定してください。");
  };

  const conversionOptions = (source: { raw_dir?: string; session_id?: string | null; attempt?: number }) => ({
    ...source, ...sharedProfiles, tracking_mode: anaTrackMode, ik_mode: anaIkMode,
    tcp_offset_mode: anaOffsetMode, filter_mode: anaFilterMode, active_sides: analysisSides,
    manual_tcp_offset_m: anaOffsetMode === "manual" ? manualOffsetXyz.split(",").map(Number) : null,
    legacy_calibration_path: anaTrackMode === "mode_a_mocopi" ? legacyCalibrationPath || null : null, export_video: anaExportVideo,
    export_dataset_repo_id: anaOffsetMode !== "zero_offset" ? anaExportRepo.trim() || null : null,
  });
  const startConversion = (scope: "selected" | "session" | "optical") => runAction(async () => {
    const source = scope === "selected" ? sourcePayload() : scope === "session" ? { session_id: sessionId } : {};
    const options = conversionOptions(source);
    const result = await api<ConversionJob>(root + "/conversion-jobs", {
      options: scope === "optical" ? { ...options, task: capTask } : options,
      all_saved_takes: scope === "session",
      capture_ids: scope === "optical" ? acceptedTakes.map(take => take.capture_id) : [],
    });
    setConversion(result);
    const completed = [...result.results].reverse().find(row => row.result);
    if (completed?.result) setConvertRes(completed.result);
  });

  return (
    <section className={panel + " space-y-4"} id="tracking-studio-panel">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h2 className="text-lg font-semibold">AprilTag · 6軸IMU · 新7軸IK 統合スタジオ</h2>
          <p className="text-xs text-muted-foreground">
            ターミナル操作不要 · AprilTag シート生成、カメラ外部/内部校正、IMU校正、Mode A〜E 変換・比較、MuJoCo 同期動画出力までを LeLab 上で実行できます。
          </p>
        </div>
        <div className="flex items-center gap-2 text-xs text-muted-foreground">
          <span>Detector: {state?.detector_backend ?? "loading…"}</span>
          <Button type="button" size="sm" variant="outline" onClick={() => void refreshState()}>
            プロファイル再読込
          </Button>
        </div>
      </div>

      {/* Shared profile selectors */}
      <div className="grid gap-3 rounded-lg border bg-muted/20 p-3 sm:grid-cols-2 lg:grid-cols-4">
        <label className="grid gap-1 text-xs text-muted-foreground">
          <span>カメラ内部パラメータ (Intrinsics)</span>
          <select className={inputStyle} value={intrinsicsPath} onChange={e => selectIntrinsics(e.target.value)}>
            <option value="">未選択</option>
            {(state?.profiles.intrinsics ?? []).map(p => (
              <option key={p.path} value={p.path}>
                {p.name} (RMS {String(p.meta?.reprojection_error_px ?? "?")} px)
              </option>
            ))}
          </select>
        </label>
        <label className="grid gap-1 text-xs text-muted-foreground">
          <span>Head カメラ外部姿勢 (Extrinsics)</span>
          <select className={inputStyle} value={extrinsicsPath} onChange={e => setExtrinsicsPath(e.target.value)}>
            <option value="">未選択</option>
            {(state?.profiles.extrinsics ?? []).map(p => (
              <option key={p.path} value={p.path}>
                {p.name} (RMSE {String(p.meta?.reprojection_rmse_px ?? "?")} px)
              </option>
            ))}
          </select>
        </label>
        <label className="grid gap-1 text-xs text-muted-foreground">
          <span>左 IMU 外部・時刻校正</span>
          <select className={inputStyle} value={imuLeftPath} onChange={e => setImuLeftPath(e.target.value)}>
            <option value="">未選択</option>
            {(state?.profiles.imu ?? []).filter(p => p.meta.side === "left" && p.meta.valid).map(p => (
              <option key={p.path} value={p.path}>{p.name}</option>
            ))}
          </select>
        </label>
        <label className="grid gap-1 text-xs text-muted-foreground">
          <span>Robot Base 座標登録</span>
          <select className={inputStyle} value={baseRegPath} onChange={e => setBaseRegPath(e.target.value)}>
            <option value="">実測プロファイルを選択</option>
            {(state?.profiles.base ?? []).map(p => (
              <option key={p.path} value={p.path}>{p.name}</option>
            ))}
          </select>
        </label>
      </div>

      <div className="grid gap-2 sm:grid-cols-2 lg:grid-cols-5">
        <label className="grid gap-1 text-xs text-muted-foreground">右 IMU 外部・時刻校正
          <select className={inputStyle} value={imuRightPath} onChange={e => setImuRightPath(e.target.value)}>
            <option value="">未選択</option>
            {(state?.profiles.imu ?? []).filter(p => p.meta.side === "right" && p.meta.valid).map(p => <option key={p.path} value={p.path}>{p.name}</option>)}
          </select>
        </label>
        <label className="grid gap-1 text-xs text-muted-foreground">マーカーボード
          <select className={inputStyle} value={boardPath} onChange={e => selectBoard(e.target.value)}>
            <option value="">固定筐体と机の初期配置</option>
            {(state?.profiles.boards ?? []).map(p => <option value={p.path} key={p.path}>{p.name}</option>)}
          </select>
        </label>
        {(["left", "right"] as const).map(side => <label key={side} className="grid gap-1 text-xs text-muted-foreground">
          {side === "left" ? "左" : "右"}の実測 / CAD TCP
          <select className={inputStyle} value={tcpPaths[side]} onChange={e => setTcpPaths(current => ({ ...current, [side]: e.target.value }))}>
            <option value="">未選択</option>
            {(state?.profiles.tcp ?? []).filter(p => p.meta.side === side).map(p => (
              <option value={p.path} key={p.path}>
                {p.name} ({String(p.meta?.mode ?? "optical_pivot")})
              </option>
            ))}
          </select>
        </label>)}
        <label className="grid gap-1 text-xs text-muted-foreground">mocopi 共通 World 登録
          <select className={inputStyle} value={mocopiRegPath} onChange={e => setMocopiRegPath(e.target.value)}>
            <option value="">未選択</option>
            {(state?.profiles.mocopi_world ?? []).map(p => <option value={p.path} key={p.path}>{p.name}</option>)}
          </select>
        </label>
      </div>
      <details className="rounded border p-2 text-xs">
        <summary className="cursor-pointer font-medium">校正プロファイルの保存・再利用</summary>
        <div className="flex flex-wrap items-end gap-2 pt-2">
          <label className="grid gap-1">保存名<input className={inputStyle} value={profileName} onChange={e => setProfileName(e.target.value)} /></label>
          <Button type="button" size="sm" disabled={busy || !profileName.trim()} onClick={() => void runAction(async () => {
            const result = await api<{ path: string }>(root + "/calibration/profiles/save", { name: profileName, files: sharedProfiles });
            setProfilePath(result.path); await refreshState();
          })}>選択内容を保存</Button>
          <label className="grid gap-1">保存済みプロファイル
            <select className={inputStyle} value={profilePath} onChange={e => setProfilePath(e.target.value)}>
              <option value="">未選択</option>
              {(state?.profiles.setups ?? []).map(item => <option key={item.path} value={item.path}>{String(item.meta.name ?? item.name)}</option>)}
            </select>
          </label>
          <Button type="button" size="sm" variant="outline" disabled={busy || !profilePath} onClick={() => void runAction(async () => {
            const { files } = await api<{ files: Partial<Record<keyof typeof sharedProfiles, string>> }>(root + "/calibration/profiles/load", { path: profilePath });
            setIntrinsicsPath(files.intrinsics_path ?? ""); setExtrinsicsPath(files.extrinsics_path ?? "");
            selectBoard(files.board_path ?? ""); setBaseRegPath(files.base_registration_path ?? "");
            setImuLeftPath(files.imu_left_cal_path ?? ""); setImuRightPath(files.imu_right_cal_path ?? "");
            setTcpPaths({ left: files.tcp_left_path ?? "", right: files.tcp_right_path ?? "" });
            setMocopiRegPath(files.mocopi_registration_path ?? "");
            setEncoderProfile(files.encoder_calibration_path ?? "");
          })}>照合して読み込む</Button>
        </div>
      </details>

      {/* Tabs */}
      <div className="flex flex-wrap gap-2 border-b pb-2" role="tablist">
        {TABS.map(item => (
          <Button
            key={item.id}
            type="button"
            role="tab"
            aria-selected={tab === item.id}
            size="sm"
            variant={tab === item.id ? "default" : "outline"}
            onClick={() => setTab(item.id)}
          >
            {item.label}
          </Button>
        ))}
      </div>

      {error && (
        <p role="alert" className="rounded-lg border border-red-500/40 bg-red-500/10 p-3 text-sm text-red-300">
          {error}
        </p>
      )}

      {/* TAB 0: 16-STEP GUIDED WIZARD */}
      {tab === "wizard" && (
        <TrackingGuidedWizard
          mode={wizardMode}
          onModeChange={mode => {
            setWizardMode(mode);
            setCapTrackMode(mode);
            setAnaTrackMode(mode);
            if (mode !== "mode_c_apriltag" && capImuType === "none") setCapImuType("wt901blecl");
          }}
          activeSides={activeSideList as Side[]}
          headCamera={headCamera}
          wristCameraCount={Object.keys(captureSetup?.wrist_cameras ?? {}).length}
          gripperCount={Object.keys(captureSetup?.grippers ?? {}).length}
          hasEncoderProfile={Boolean(encoderProfile || legacyCalibrationPath)}
          hasSheetPack={Boolean(sheetPack)}
          hasBoardProfile={Boolean(boardPath || (state?.profiles.boards.length ?? 0) > 0)}
          hasIntrinsics={Boolean(intrinsicsPath)}
          hasExtrinsics={Boolean(extrinsicsPath)}
          hasLeftTcp={Boolean(tcpPaths.left)}
          hasRightTcp={Boolean(tcpPaths.right)}
          hasBaseReg={Boolean(baseRegPath)}
          hasMocopiReg={Boolean(mocopiRegPath)}
          hasMocopiRef={Boolean(captureSetup?.mocopi.reference_id)}
          witmotionAssignedSides={Object.keys(state?.witmotion_addresses ?? {})}
          imuStationarySides={Array.from(
            new Set((state?.profiles.imu ?? []).map(p => String(p.meta?.side ?? "")).filter(Boolean)),
          )}
          hasLeftImuCal={Boolean(imuLeftPath)}
          hasRightImuCal={Boolean(imuRightPath)}
          hasSavedSetupProfile={Boolean(profilePath || (state?.profiles.setups?.length ?? 0) > 0)}
          hasVisibilityCheck={Boolean(visibilityResult)}
          liveMonitorActive={liveMonitorActive}
          acceptedTakeCount={acceptedTakes.length}
          hasConvertResult={Boolean(convertRes)}
          hasDatasetManifest={Boolean(convertRes?.dataset_manifest)}
          hasEvalResult={Boolean(expRes)}
          hasCompareResult={Boolean(compareRes)}
          onJumpTo={(targetTab, elementId) => jumpToStep(targetTab, elementId)}
        />
      )}

      {/* TAB 1: APRILTAG */}
      {tab === "apriltag" && (
        <div className="space-y-4">
          <Button type="button" onClick={() => {
            setTab("calibration");
            window.requestAnimationFrame(() => document.getElementById("charuco-calibration")?.scrollIntoView?.());
          }}>印刷した ChArUco 用紙で校正する</Button>
          <MarkerBoardEditor api={api} boardPath={boardPath} onSaved={path => { selectBoard(path); void refreshState(); }} />
          <div id="tracking-mount-calibration" className="scroll-mt-6">
            <MultiMarkerMountCalibration api={api} baseUrl={baseUrl} camera={cameraPayload} boardPath={boardPath}
              intrinsicsPath={intrinsicsPath} extrinsicsPath={extrinsicsPath} onSaved={(path, side) => {
                selectBoard(path);
                setMeasuredMount({ path, side });
                if (extrinsicsPath) {
                  setTab("calibration");
                  window.requestAnimationFrame(() => document.getElementById("tracking-gripper-calibration")?.scrollIntoView?.());
                }
              }} />
          </div>
          <div id="tracking-apriltag-sheet" className="scroll-mt-6 flex flex-wrap items-end gap-3">
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>印刷解像度 (DPI)</span>
              <input
                className={inputStyle + " w-28"}
                type="number"
                value={sheetDpi}
                onChange={e => setSheetDpi(Number(e.target.value))}
              />
            </label>
            <Button
              type="button"
              disabled={busy}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<typeof sheetPack>(root + "/apriltag/generate", { dpi: sheetDpi, board_path: boardPath || null });
                  if (res) setSheetPack(res);
                })
              }
            >
              印刷用 AprilTag / ChArUco シートを生成 (原寸 100%)
            </Button>
          </div>
          {sheetPack && (
            <div className="space-y-2 rounded-lg border bg-muted/20 p-3 text-sm">
              <p>
                生成完了 · Board SHA256: <code className="text-xs">{sheetPack.board_sha256.slice(0, 12)}</code> · マーカ数:{" "}
                {sheetPack.marker_count} · 机基準タグ ID: {sheetPack.table_marker_ids.join(", ")}
              </p>
              <div className="flex flex-wrap gap-3">
                {Object.entries(sheetPack.urls).map(([k, url]) => (
                  <a
                    key={k}
                    className="rounded border px-2.5 py-1 text-xs underline hover:bg-muted"
                    href={baseUrl + url}
                    target="_blank"
                    rel="noreferrer"
                  >
                    ダウンロード: {k}
                  </a>
                ))}
              </div>
              {sheetPack.urls.charuco_png && (
                <img
                  src={baseUrl + sheetPack.urls.charuco_png}
                  alt="ChArUco calibration sheet preview"
                  className="max-h-48 rounded border bg-white p-1"
                />
              )}
            </div>
          )}

          <div className="space-y-3 border-t pt-4">
            <h3 className="text-sm font-semibold">カメラ / テイク画像での AprilTag 検出テスト</h3>
            <div className="flex flex-wrap items-end gap-3">
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>入力元</span>
                <select
                  className={inputStyle}
                  value={detectSource}
                  onChange={e => setDetectSource(e.target.value as "camera" | "take" | "path")}
                >
                  <option value="camera">接続中の Head カメラ ({headCamera.device || "未選択"})</option>
                  {sessionId && <option value="take">選択中セッション Take {anaAttempt + 1}</option>}
                  <option value="path">画像ファイルパス</option>
                </select>
              </label>
              {detectSource === "take" && (
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>フレーム番号</span>
                  <input
                    className={inputStyle + " w-24"}
                    type="number"
                    min={0}
                    value={detectFrameIdx}
                    onChange={e => setDetectFrameIdx(Number(e.target.value))}
                  />
                </label>
              )}
              {detectSource === "path" && (
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>画像パス</span>
                  <input
                    className={inputStyle + " w-72"}
                    value={detectImagePath}
                    onChange={e => setDetectImagePath(e.target.value)}
                  />
                </label>
              )}
              <Button
                type="button"
                variant="outline"
                disabled={busy}
                onClick={() =>
                  void runAction(async () => {
                    const body: Record<string, unknown> = {
                      intrinsics_path: intrinsicsPath || null,
                      extrinsics_path: extrinsicsPath || null,
                    };
                    if (detectSource === "camera") body.camera = cameraPayload;
                    else if (detectSource === "take") {
                      body.session_id = sessionId;
                      body.attempt = anaAttempt;
                      body.frame_index = detectFrameIdx;
                    } else body.image_path = detectImagePath;
                    const res = await api<typeof detectResult>(root + "/apriltag/detect-frame", { ...body, board_path: boardPath || null });
                    if (res) setDetectResult(res);
                  })
                }
              >
                検出テスト実行
              </Button>
            </div>
            {detectResult && (
              <div className="space-y-3">
                <div className="grid gap-3 md:grid-cols-2">
                  <img
                    src={baseUrl + detectResult.annotated_url}
                    alt="AprilTag detection overlay"
                    className="max-h-72 w-full rounded border object-contain"
                  />
                  <div className="space-y-2 text-xs">
                    <p className="font-medium">
                      検出タグ数: {detectResult.count} (IDs:{" "}
                      {detectResult.detections.map(d => d.marker_id).join(", ") || "なし"})
                    </p>
                    {Object.entries(detectResult.body_estimates).map(([side, est]) => (
                      <div key={side} className="rounded border p-2">
                        <b>{side}</b>: {est.valid ? "VALID" : "LOST"} · {est.status} · 信頼度{" "}
                        {(est.confidence * 100).toFixed(0)}% · RMSE{" "}
                        {est.reprojection_rmse_px != null ? `${est.reprojection_rmse_px.toFixed(2)} px` : "—"}
                      </div>
                    ))}
                  </div>
                </div>
                {(detectResult.marker_diagnostics?.length || detectResult.detections.length > 0) && (
                  <div className="overflow-x-auto rounded border">
                    <table className="w-full border-collapse text-left text-xs tabular-nums">
                      <thead>
                        <tr className="border-b bg-muted/30">
                          <th className="p-2">Tag ID</th>
                          <th className="p-2">対象</th>
                          <th className="p-2">寸法</th>
                          <th className="p-2">状態</th>
                          <th className="p-2">短辺 (px)</th>
                          <th className="p-2">観測角 (°)</th>
                          <th className="p-2">再投影誤差 (px)</th>
                          <th className="p-2">姿勢信頼度</th>
                        </tr>
                      </thead>
                      <tbody>
                        {(detectResult.marker_diagnostics ??
                          detectResult.detections.map(d => ({
                            marker_id: d.marker_id,
                            target: d.target ?? "—",
                            rigidity: d.rigidity ?? null,
                            enabled: d.enabled ?? true,
                            size_mm: d.size_mm ?? null,
                            detected: true,
                            min_edge_px: d.min_edge_px ?? null,
                            area_px2: d.area_px2,
                            incidence_deg: d.incidence_deg ?? null,
                            reprojection_rmse_px: d.body_reprojection_rmse_px ?? d.reprojection_rmse_px ?? null,
                            ambiguity: null,
                            pose_confidence: d.pose_confidence ?? null,
                          }))
                        ).map(row => (
                          <tr key={`${row.target}-${row.marker_id}`} className="border-b last:border-b-0">
                            <td className="p-2 font-medium">
                              ID {row.marker_id}
                              {!row.enabled && " (無効)"}
                            </td>
                            <td className="p-2">{row.target}</td>
                            <td className="p-2">{row.size_mm != null ? `${row.size_mm.toFixed(0)} mm` : "—"}</td>
                            <td className="p-2">
                              <span className={row.detected ? "text-emerald-400" : "text-muted-foreground"}>
                                {row.detected ? "検出" : "未検出"}
                              </span>
                            </td>
                            <td className="p-2">{row.min_edge_px != null ? row.min_edge_px.toFixed(1) : "—"}</td>
                            <td className="p-2">{row.incidence_deg != null ? `${row.incidence_deg.toFixed(1)}°` : "—"}</td>
                            <td className="p-2">
                              {row.reprojection_rmse_px != null ? row.reprojection_rmse_px.toFixed(2) : "—"}
                            </td>
                            <td className="p-2">
                              {row.pose_confidence != null ? `${(row.pose_confidence * 100).toFixed(0)}%` : "—"}
                            </td>
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  </div>
                )}
              </div>
            )}
          </div>
        </div>
      )}

      {/* TAB 2: CAMERA & BASE CALIBRATION */}
      {tab === "calibration" && (
        <div className="space-y-5">
          <CharucoCalibrationGuide api={api} baseUrl={baseUrl} camera={cameraPayload} disabled={busy}
            onSaved={result => { selectIntrinsics(result.path); void refreshState(); }} />
          <details id="tracking-encoder-calibration" className="scroll-mt-6 space-y-2 rounded border p-3 text-sm">
            <summary className="cursor-pointer font-medium">グリッパーのエンコーダ換算プロファイル</summary>
            <p className="text-xs">Hardware Setup のモーター校正と、現行 With Camera の左右グリッパー開閉端点を使います。</p>
            <label className="grid gap-1 text-xs">保存済みエンコーダ換算
              <select className={inputStyle} value={encoderProfile} onChange={e => setEncoderProfile(e.target.value)}>
                <option value="">既存の HumanGripper 校正を使用</option>
                {(state?.profiles.encoders ?? []).map(item => <option key={item.path} value={item.path}>{item.name}</option>)}
              </select>
            </label>
            <label className="grid gap-1 text-xs">現行モデル用の開閉端点 Mapping YAML (空欄で検索)
              <input className={inputStyle} value={encoderViewMapping} onChange={e => setEncoderViewMapping(e.target.value)} />
            </label>
            <Button type="button" size="sm" disabled={busy || !Object.keys(captureSetup?.grippers ?? {}).length}
              onClick={() => void runAction(async () => {
                const result = await api<{ path: string }>(root + "/calibration/encoders/save", {
                  devices: captureSetup?.grippers, view_mapping_path: encoderViewMapping.trim() || null,
                });
                setEncoderProfile(result.path); await refreshState();
              })}>設定済みのエンコーダから換算を保存</Button>
          </details>
          <details className="space-y-3 rounded-lg border p-3">
            <summary className="cursor-pointer text-sm font-semibold">手動校正・チェッカーボード</summary>
            <div className="flex flex-wrap items-end gap-3">
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>プロファイル名</span>
                <input className={inputStyle} value={intrName} onChange={e => setIntrName(e.target.value)} />
              </label>
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>ボード種別</span>
                <select
                  className={inputStyle}
                  value={intrBoardType}
                  onChange={e => setIntrBoardType(e.target.value as "charuco" | "chessboard")}
                >
                  <option value="charuco">ChArUco (推奨)</option>
                  <option value="chessboard">Checkerboard</option>
                </select>
              </label>
              <Button
                type="button"
                size="sm"
                disabled={busy}
                onClick={() =>
                  void runAction(async () => {
                    const res = await api<{ session_id: string }>(root + "/calibration/intrinsics/start", {
                      name: intrName,
                      board_type: intrBoardType,
                      camera: cameraPayload,
                    });
                    if (res) {
                      setIntrSessionId(res.session_id);
                      setIntrCapturedCount(0);
                    }
                  })
                }
              >
                校正セッション開始
              </Button>
              {intrSessionId && (
                <>
                  <Button
                    type="button"
                    size="sm"
                    variant="outline"
                    disabled={busy}
                    onClick={() =>
                      void runAction(async () => {
                        const res = await api<{ accepted: boolean; corners_found: number; captured: number; preview_url: string }>(
                          `${root}/calibration/intrinsics/${intrSessionId}/capture`,
                          { camera: cameraPayload },
                        );
                        if (res) {
                          setIntrCapturedCount(res.captured);
                          setIntrPreviewUrl(res.preview_url);
                        }
                      })
                    }
                  >
                    ボードを撮影 ({intrCapturedCount} 枚採用済み)
                  </Button>
                  <Button
                    type="button"
                    size="sm"
                    disabled={busy || intrCapturedCount < 5}
                    onClick={() =>
                      void runAction(async () => {
                        const res = await api<typeof intrFinished>(
                          `${root}/calibration/intrinsics/${intrSessionId}/finish`,
                          {},
                        );
                        if (res) {
                          setIntrFinished(res);
                          selectIntrinsics(res.path);
                        }
                      })
                    }
                  >
                    計算して保存 (5枚以上)
                  </Button>
                </>
              )}
            </div>
            {intrPreviewUrl && (
              <img src={baseUrl + intrPreviewUrl} alt="Intrinsics capture preview" className="max-h-48 rounded border" />
            )}
            {intrFinished && (
              <p className="text-xs text-emerald-400">
                保存完了: {intrFinished.path} · 再投影誤差 {intrFinished.reprojection_error_px.toFixed(3)} px · 解像度{" "}
                {intrFinished.image_size_wh.join("×")}
              </p>
            )}
          </details>

          <div id="tracking-table-extrinsics" className="scroll-mt-6 space-y-3 rounded-xl border border-primary/40 p-4">
            <h3 className="text-lg font-semibold">貼ってある机タグで座標を合わせる</h3>
            <p className="text-sm text-muted-foreground">用紙と手を外し、机に貼ったタグを2枚以上映します。約1秒の撮影から読み取れたタグを使います。黒枠の寸法はボード設定から読み込みます。</p>
            <Button type="button" disabled={busy || !intrinsicsPath || String(headCamera.device ?? "").trim() === ""}
              onClick={() => void runAction(async () => {
                setTableError("");
                const res = await api<NonNullable<typeof extResult> & { board_path: string }>(
                  root + "/calibration/extrinsics/fit-visible-table", {
                    intrinsics_path: intrinsicsPath, camera: cameraPayload, board_path: boardPath || null,
                  }
                ).catch((err: Error) => {
                  setTableError(err.message);
                  return null;
                });
                if (!res) return;
                selectBoard(res.board_path);
                setBaseRegPath("");
                setMocopiRegPath("");
                setBaseResult(null);
                if (res.intrinsics_path) setIntrinsicsPath(res.intrinsics_path);
                setExtResult(res);
                setExtrinsicsPath(res.path);
                void refreshState();
              })}>いまの配置を撮影して校正</Button>
            {tableError && <p role="alert" className="text-sm text-destructive">{tableError}</p>}
            <details className="space-y-2">
              <summary className="cursor-pointer text-sm">測量して保存した机の配置を使う</summary>
            <Button
              type="button"
              size="sm"
              variant="outline"
              disabled={busy || !intrinsicsPath}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<typeof extResult>(root + "/calibration/extrinsics/calibrate", {
                    intrinsics_path: intrinsicsPath,
                    camera: cameraPayload,
                    board_path: boardPath || null,
                    max_reprojection_error_px: 1.0,
                  });
                  if (res) {
                    setExtResult(res);
                    setExtrinsicsPath(res.path);
                    await refreshState();
                  }
                })
              }
            >
              机上 AprilTag からカメラ外部姿勢を校正・保存
            </Button>
            </details>
            {extResult && (
              <div className="grid gap-3 md:grid-cols-2">
                <img
                  src={baseUrl + extResult.preview_url}
                  alt="Extrinsic check"
                  className="max-h-56 rounded border object-contain"
                />
                <div className="space-y-1 text-xs">
                  <p className="font-semibold text-emerald-400">机の配置とカメラ姿勢を保存しました</p>
                  <p>検証での再投影誤差 {extResult.reprojection_error_px.toFixed(3)} px</p>
                  <p>採用した机タグ {extResult.detected_table_markers.join(", ")}</p>
                  {extResult.black_edge_sizes_mm?.length ? <p>校正に使った黒枠寸法 {extResult.black_edge_sizes_mm.join(", ")} mm</p> : null}
                  {extResult.intrinsics_path && <p>保存済みの ChArUco 写真でも確認し、レンズ補正を更新しました。</p>}
                  {extResult.reference_marker_id != null && <p>原点はタグ {extResult.reference_marker_id} の中心です。画像の赤い軸が +X、緑が +Y です。</p>}
                  <Button asChild size="sm" variant="outline"><a href="#tracking-gripper-calibration">次は固定筐体を校正</a></Button>
                </div>
              </div>
            )}
          </div>

          <OpticalCalibrationControls api={api} baseUrl={baseUrl} camera={cameraPayload} boardPath={boardPath}
            intrinsicsPath={intrinsicsPath} extrinsicsPath={extrinsicsPath} measuredMount={measuredMount}
            referenceId={captureSetup?.mocopi.reference_id ?? ""}
            onBoardSaved={path => { selectBoard(path); void refreshState(); }}
            onTcpSaved={(side, path) => {
              setTcpPaths(current => ({ ...current, [side]: path }));
              if (path.includes("-cad-") || path.includes("-pivot-")) {
                setCapOffsetMode("cad");
                setAnaOffsetMode("cad");
              } else if (path.includes("-marker-")) {
                setCapOffsetMode("marker");
                setAnaOffsetMode("marker");
              }
              void refreshState();
            }}
            onMocopiSaved={path => { setMocopiRegPath(path); void refreshState(); }} />

          <div id="tracking-base-registration" className="scroll-mt-6 space-y-3 rounded-lg border p-3">
            <h3 className="text-sm font-semibold">ステップ 3: Robot Base ↔ Table World 座標登録</h3>
            <div className="flex flex-wrap items-end gap-3">
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>Table Origin in Robot Base (X, Y, Z m)</span>
                <input
                  className={inputStyle}
                  value={baseOriginXyz}
                  onChange={e => setBaseOriginXyz(e.target.value)}
                />
              </label>
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>Yaw (deg)</span>
                <input
                  className={inputStyle + " w-24"}
                  type="number"
                  value={baseYawDeg}
                  onChange={e => setBaseYawDeg(Number(e.target.value))}
                />
              </label>
              <label className="grid gap-1 text-xs text-muted-foreground">実測に使った治具・参照点
                <input className={inputStyle} value={baseEvidence} onChange={e => setBaseEvidence(e.target.value)} />
              </label>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={busy || !baseOriginXyz.trim() || !baseEvidence.trim()}
                onClick={() =>
                  void runAction(async () => {
                    const xyz = baseOriginXyz.split(",").map(s => Number(s.trim()));
                    if (xyz.length !== 3 || xyz.some(v => !Number.isFinite(v))) {
                      throw new Error("X, Y, Z をカンマ区切りの数値で入力してください");
                    }
                    const res = await api<typeof baseResult>(root + "/calibration/base/register", {
                      table_origin_in_robot_base_m: xyz,
                      table_yaw_deg: baseYawDeg,
                      measurement_basis: baseEvidence,
                      board_path: boardPath || null,
                    });
                    if (res) {
                      setBaseResult(res);
                      setBaseRegPath(res.path);
                      await refreshState();
                    }
                  })
                }
              >
                座標変換を保存
              </Button>
            </div>
            {baseResult && <p className="text-xs text-emerald-400">保存完了: {baseResult.path}</p>}
          </div>
        </div>
      )}

      {/* TAB 3: 6-AXIS IMU */}
      {tab === "imu" && (
        <div id="tracking-imu-panel" className="scroll-mt-6 space-y-4">
          <div className="flex flex-wrap items-center justify-between gap-2 rounded border bg-muted/20 p-2.5 text-xs">
            <div className="flex flex-wrap gap-3">
              <span>① BLE 割当: <b>{Object.keys(state?.witmotion_addresses ?? {}).length}/2</b></span>
              <span>② 静止バイアス ({imuSide}): <b>{selectedStationaryPath ? "済" : "未"}</b></span>
              <span>③ 収録済み raw テイク: <b>{opticalTakes.length} 件</b></span>
              <span>④ マウント校正: <b>{(imuSide === "left" ? imuLeftPath : imuRightPath) ? "済" : "未"}</b></span>
            </div>
            <Button
              type="button"
              size="sm"
              variant="outline"
              onClick={() => {
                setCapImuType("wt901blecl");
                setCapRawOnly(true);
                setTab("capture");
              }}
            >
              収録タブで「生データ + WT901BLECL」をセットして開く
            </Button>
          </div>
          <WitMotionSetup
            api={api}
            bleakAvailable={state?.bleak_available}
            onSaved={() => {
              void refreshState();
            }}
          />
          <div className="grid gap-3 sm:grid-cols-2 lg:grid-cols-5">
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>アーム側</span>
              <select
                className={inputStyle}
                value={imuSide}
                onChange={e => setImuSide(e.target.value as "left" | "right")}
              >
                <option value="left">Left</option>
                <option value="right">Right</option>
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>接続方式</span>
              <select
                className={inputStyle}
                value={imuSourceType}
                onChange={e => setImuSourceType(e.target.value as ImuSource | "jsonl")}
              >
                <option value="udp">UDP JSON</option>
                <option value="wt901blecl">WT901BLECL 5.0 BLE</option>
                <option value="serial">USB Serial</option>
                <option value="jsonl">保存済み JSONL</option>
              </select>
            </label>
            {imuSourceType === "udp" && (
              <>
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>UDP Listen IP</span>
                  <input className={inputStyle} value={imuHost} onChange={e => setImuHost(e.target.value)} />
                </label>
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>UDP Port</span>
                  <input
                    className={inputStyle}
                    type="number"
                    value={imuPort}
                    onChange={e => setImuPort(Number(e.target.value))}
                  />
                </label>
              </>
            )}
            {imuSourceType === "serial" && (
              <label className="grid gap-1 text-xs text-muted-foreground">
                <span>シリアルポート</span>
                <input
                  className={inputStyle}
                  placeholder="/dev/ttyUSB0"
                  value={imuSerialPort}
                  onChange={e => setImuSerialPort(e.target.value)}
                />
              </label>
            )}
            {imuSourceType === "jsonl" && (
              <label className="grid gap-1 text-xs text-muted-foreground sm:col-span-2">
                <span>JSONL パス</span>
                <input
                  className={inputStyle}
                  value={imuJsonlPath}
                  onChange={e => setImuJsonlPath(e.target.value)}
                />
              </label>
            )}
          </div>
          <div id="tracking-imu-stationary" className="scroll-mt-6 flex flex-wrap gap-2">
            <Button
              type="button"
              variant="outline"
              disabled={busy}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<typeof imuProbe>(root + "/imu/probe", {
                    source_type: imuSourceType,
                    host: imuHost,
                    port: imuPort,
                    serial_port: imuSerialPort || null,
                    jsonl_path: imuJsonlPath || null,
                    side: imuSide,
                  });
                  if (res) setImuProbe(res);
                })
              }
            >
              IMU 接続テスト (Live Probe)
            </Button>
            <Button
              type="button"
              disabled={busy}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<typeof imuCalResult>(root + "/imu/calibrate-stationary", {
                    source_type: imuSourceType,
                    host: imuHost,
                    port: imuPort,
                    serial_port: imuSerialPort || null,
                    jsonl_path: imuJsonlPath || null,
                    side: imuSide,
                  });
                  if (res) {
                    setImuCalResult(res);
                    await refreshState();
                  }
                })
              }
            >
              静止バイアス・重力校正を実行 (静止 2秒)
            </Button>
          </div>
          {imuProbe && (
            <div className="rounded border p-3 text-xs">
              接続状態: <b>{imuProbe.connected ? "接続OK" : "未受信"}</b> · サンプル数: {imuProbe.count} ·{" "}
              {imuProbe.hz} Hz
              {imuProbe.latest && (
                <div className="mt-1 tabular-nums text-muted-foreground">
                  Accel (m/s²): [{imuProbe.latest.accel_mps2.map(v => v.toFixed(3)).join(", ")}] · Gyro (rad/s): [
                  {imuProbe.latest.gyro_rads.map(v => v.toFixed(4)).join(", ")}]
                </div>
              )}
            </div>
          )}
          {imuCalResult && (
            <p className="text-xs text-emerald-400">
              校正保存: {imuCalResult.path} · 重力ノルム {imuCalResult.gravity_norm_mps2.toFixed(3)} m/s² · Gyro ノイズ{" "}
              {imuCalResult.gyro_noise_std_rads.toFixed(5)} rad/s
            </p>
          )}
          <details id="tracking-imu-mount" className="scroll-mt-6 space-y-2 rounded border p-3 text-sm">
            <summary className="cursor-pointer">固定筐体から IMU への変換と時刻差を校正</summary>
            <p>収録タブで「生データだけ保存」と WT901BLECL を選びます。回転軸と速度を変えた別々の2テイクを収録し、ここに指定します。</p>
            <label className="grid gap-1 text-xs">静止バイアスプロファイル ({imuSide})
              <select
                className={inputStyle}
                value={selectedStationaryPath}
                onChange={e => setStationaryProfilePath(e.target.value)}
              >
                <option value="">静止バイアス校正を先に実行または選択</option>
                {imuCalResult?.path && !imuBiasCandidates.some(p => p.path === imuCalResult.path) && (
                  <option value={imuCalResult.path}>{imuCalResult.path}</option>
                )}
                {imuBiasCandidates.map(p => (
                  <option key={p.path} value={p.path}>{p.name}</option>
                ))}
              </select>
            </label>
            <label className="grid gap-1">推定用 raw フォルダ
              {opticalTakes.length > 0 && (
                <select className={inputStyle} value={imuFitRaw} onChange={e => setImuFitRaw(e.target.value)}>
                  <option value="">収録済みテイクから選択（または下に手入力）</option>
                  {opticalTakes.map(take => (
                    <option key={`fit-${take.capture_id}`} value={take.raw_dir}>
                      {take.recorded_at} · {take.frames} frames · {take.task || take.capture_id}
                    </option>
                  ))}
                </select>
              )}
              <input className={inputStyle} value={imuFitRaw} onChange={e => setImuFitRaw(e.target.value)} />
            </label>
            <label className="grid gap-1">検証用 raw フォルダ
              {opticalTakes.length > 0 && (
                <select className={inputStyle} value={imuCheckRaw} onChange={e => setImuCheckRaw(e.target.value)}>
                  <option value="">別の収録済みテイクから選択（または下に手入力）</option>
                  {opticalTakes.map(take => (
                    <option key={`chk-${take.capture_id}`} value={take.raw_dir}>
                      {take.recorded_at} · {take.frames} frames · {take.task || take.capture_id}
                    </option>
                  ))}
                </select>
              )}
              <input className={inputStyle} value={imuCheckRaw} onChange={e => setImuCheckRaw(e.target.value)} />
            </label>
            <div className="space-y-1">
              <label className="grid gap-1">ボード原点から IMU までの実測 XYZ m
                <input className={inputStyle} placeholder="例: 0, 0, 0" value={imuLeverArm} onChange={e => setImuLeverArm(e.target.value)} />
              </label>
              <div className="flex flex-wrap gap-1.5 text-xs">
                <Button type="button" size="sm" variant="outline" onClick={() => setImuLeverArm("0, 0, 0")}>
                  0, 0, 0 を入力 (位置差を無視してまず姿勢合わせ)
                </Button>
                <Button type="button" size="sm" variant="outline" onClick={() => setImuLeverArm(imuSide === "left" ? "0.015, -0.025, 0.055" : "-0.015, -0.025, 0.055")}>
                  {imuSide === "left" ? "左手" : "右手"} 筐体上面付近の目安を入力
                </Button>
              </div>
            </div>
            <Button type="button" size="sm" disabled={busy || !selectedStationaryPath || !imuFitRaw || !imuCheckRaw || !imuLeverArm}
              onClick={() => void runAction(async () => {
                const lever = imuLeverArm.split(",").map(Number);
                if (lever.length !== 3 || lever.some(v => !Number.isFinite(v))) throw new Error("実測 XYZ を m で入力してください");
                const result = await api<{ path: string; metrics: unknown }>(root + "/imu/calibrate-mount", {
                  side: imuSide, stationary_profile_path: selectedStationaryPath, board_path: boardPath || null,
                  fit_raw_dir: imuFitRaw, validation_raw_dir: imuCheckRaw, imu_lever_arm_m: lever,
                });
                if (imuSide === "left") setImuLeftPath(result.path); else setImuRightPath(result.path);
                setImuMountResult(result.metrics); await refreshState();
              })}>2テイクで検証・保存</Button>
            {imuMountResult != null && <pre className="max-h-48 overflow-auto text-xs">{JSON.stringify(imuMountResult, null, 2)}</pre>}
          </details>
          <details className="space-y-3 rounded border p-3 text-sm">
            <summary className="cursor-pointer font-medium">磁気干渉・Yaw 誤差を比較 (9軸内蔵 vs 6軸 vs AprilTag)</summary>
            <p className="text-xs text-muted-foreground">
              金属フレームやロボット近傍での磁気歪みにより 9軸内蔵 Yaw がズレていないか、AprilTag を基準に 9軸内蔵クォータニオン・6軸積分・ESKF 融合を比較検証します。
            </p>
            <div className="flex flex-wrap items-end gap-2 text-xs">
              <label className="grid min-w-64 flex-1 gap-1">
                <span>比較対象 raw フォルダ ({imuSide})</span>
                {opticalTakes.length > 0 && (
                  <select className={inputStyle} value={imuEvalRawDir} onChange={e => setImuEvalRawDir(e.target.value)}>
                    <option value="">収録済みテイクから選択</option>
                    {opticalTakes.map(take => (
                      <option key={`eval-${take.capture_id}`} value={take.raw_dir}>
                        {take.recorded_at} · {take.frames} frames · {take.task || take.capture_id}
                      </option>
                    ))}
                  </select>
                )}
                <input
                  className={inputStyle}
                  placeholder="例: raw テイクフォルダパス (captureStatus / imuFitRaw から入力可)"
                  value={imuEvalRawDir}
                  onChange={e => setImuEvalRawDir(e.target.value)}
                />
              </label>
              {(imuFitRaw || captureStatus?.raw_dir || anaRawDir) && (
                <Button
                  type="button"
                  size="sm"
                  variant="outline"
                  onClick={() => setImuEvalRawDir(captureStatus?.raw_dir || imuFitRaw || anaRawDir)}
                >
                  直近の raw フォルダを入力
                </Button>
              )}
              <Button
                type="button"
                size="sm"
                disabled={busy || !imuEvalRawDir.trim()}
                onClick={() =>
                  void runAction(async () => {
                    const calPath = imuSide === "left" ? imuLeftPath : imuRightPath;
                    const res = await api<ImuOrientationEvalResult>(root + "/imu/compare-orientations", {
                      side: imuSide,
                      raw_dir: imuEvalRawDir.trim(),
                      imu_cal_path: calPath || selectedStationaryPath || null,
                      board_path: boardPath || null,
                      intrinsics_path: intrinsicsPath || null,
                      extrinsics_path: extrinsicsPath || null,
                    });
                    if (res) setImuEvalResult(res);
                  })
                }
              >
                磁気干渉・Yaw誤差を比較 (9軸 vs 6軸 vs AprilTag)
              </Button>
            </div>
            {imuEvalResult && (
              <div className="space-y-3 text-xs">
                <p
                  role="status"
                  className={`rounded border p-2 font-medium ${
                    imuEvalResult.magnetic_interference_suspected
                      ? "border-amber-500/60 bg-amber-500/15 text-amber-200"
                      : "border-emerald-500/50 bg-emerald-500/10 text-emerald-300"
                  }`}
                >
                  {imuEvalResult.summary} ({imuEvalResult.frames} フレーム / {imuEvalResult.duration_s} s · 推奨:{" "}
                  {imuEvalResult.recommended_mode})
                </p>
                <div className="overflow-x-auto rounded border">
                  <table className="w-full border-collapse text-left text-xs tabular-nums">
                    <thead>
                      <tr className="border-b bg-muted/30">
                        <th className="p-2">手法</th>
                        <th className="p-2">Yaw RMSE (°)</th>
                        <th className="p-2">Yaw Max (°)</th>
                        <th className="p-2">Yaw ドリフト (°)</th>
                        <th className="p-2">Tilt RMSE (°)</th>
                        <th className="p-2">3D RMSE (°)</th>
                      </tr>
                    </thead>
                    <tbody>
                      {(
                        [
                          ["IMU 内蔵 9軸 (磁気含む)", imuEvalResult.onboard_9axis],
                          ["IMU 6軸のみ (Gyro+Accel)", imuEvalResult.imu_6axis],
                          ["AprilTag + 6軸 ESKF 融合", imuEvalResult.apriltag_eskf],
                        ] as const
                      ).map(([label, m]) => (
                        <tr key={label} className="border-b last:border-b-0">
                          <td className="p-2 font-medium">{label}</td>
                          <td className="p-2">{m.available ? m.yaw_rmse_deg?.toFixed(2) : m.reason ?? "N/A"}</td>
                          <td className="p-2">{m.available ? m.yaw_max_deg?.toFixed(2) : "—"}</td>
                          <td className="p-2">{m.available ? m.yaw_drift_deg?.toFixed(2) : "—"}</td>
                          <td className="p-2">{m.available ? m.tilt_rmse_deg?.toFixed(2) : "—"}</td>
                          <td className="p-2">{m.available ? m.rmse_3d_deg?.toFixed(2) : "—"}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
                {imuEvalResult.series.length > 1 && (
                  <div className="h-44 w-full rounded border bg-background/60 p-2">
                    <ResponsiveContainer width="100%" height="100%">
                      <LineChart data={imuEvalResult.series}>
                        <CartesianGrid strokeDasharray="3 3" opacity={0.25} />
                        <XAxis dataKey="t_s" tick={{ fontSize: 10 }} />
                        <YAxis tick={{ fontSize: 10 }} unit="°" />
                        <Tooltip />
                        <Legend wrapperStyle={{ fontSize: 10 }} />
                        <Line type="monotone" dataKey="onboard_9axis_yaw_err_deg" name="9軸 Yaw 誤差" stroke="#f59e0b" dot={false} />
                        <Line type="monotone" dataKey="imu_6axis_yaw_err_deg" name="6軸 Yaw 誤差" stroke="#38bdf8" dot={false} />
                        <Line type="monotone" dataKey="apriltag_eskf_yaw_err_deg" name="ESKF Yaw 誤差" stroke="#34d399" dot={false} />
                      </LineChart>
                    </ResponsiveContainer>
                  </div>
                )}
              </div>
            )}
          </details>
        </div>
      )}

      {/* TAB 4: DIRECT MOCOPI-OPTIONAL CAPTURE */}
      {tab === "capture" && (
        <div className="space-y-4">
          <div className="grid gap-3 sm:grid-cols-2 lg:grid-cols-4">
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>Dataset Repo ID</span>
              <input className={inputStyle} value={capRepoId} onChange={e => setCapRepoId(e.target.value)} />
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>タスク</span>
              <input className={inputStyle} value={capTask} onChange={e => setCapTask(e.target.value)} />
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>Tracking Mode</span>
              <select
                className={inputStyle}
                value={capTrackMode}
                onChange={e => {
                  const mode = e.target.value as CaptureMode;
                  setCapTrackMode(mode);
                  if (mode !== "mode_c_apriltag") setCapImuType("wt901blecl");
                }}
              >
                <option value="mode_c_apriltag">Mode C: Head Camera + AprilTag</option>
                <option value="mode_d_apriltag_imu">Mode D: AprilTag + 6軸 IMU Fusion</option>
                <option value="mode_e_apriltag_imu_mocopi">Mode E: AprilTag + IMU + mocopi 姿勢</option>
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>IK Mode（逆運動学ソルバ）</span>
              <select
                className={inputStyle}
                value={capIkMode}
                onChange={e =>
                  setCapIkMode(e.target.value as "trajectory-opt" | "temporal-7dof" | "hand-6dof")
                }
              >
                <option value="trajectory-opt">trajectory-opt (推奨)</option>
                <option value="temporal-7dof">temporal-7dof</option>
                <option value="hand-6dof">hand-6dof</option>
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>TCP Offset Mode（TCP 測定基準）</span>
              <select className={inputStyle} value={capOffsetMode} onChange={e => setCapOffsetMode(e.target.value)}>
                {(state?.tcp_offset_modes ?? []).map(m => (
                  <option key={m.id} value={m.id} disabled={captureOffsetDisabled(m.id)}>{m.label}{captureOffsetDisabled(m.id) ? " · 再変換専用" : ""}</option>
                ))}
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>有効アーム</span>
              <select
                className={inputStyle}
                value={capSides}
                onChange={e => setCapSides(e.target.value as "both" | "left" | "right")}
              >
                <option value="both">両腕 (Dual)</option>
                <option value="left">左腕のみ</option>
                <option value="right">右腕のみ</option>
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>最大録画時間 (秒)</span>
              <input
                className={inputStyle}
                type="number"
                min={1}
                value={capDuration}
                onChange={e => setCapDuration(Number(e.target.value))}
              />
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>IMU 入力</span>
              <select
                className={inputStyle}
                value={capImuType}
                onChange={e => setCapImuType(e.target.value as "none" | ImuSource)}
              >
                <option value="none">なし (Mode C)</option>
                <option value="wt901blecl">WT901BLECL 5.0 BLE</option>
                <option value="udp">UDP IMU</option>
                <option value="serial">Serial IMU</option>
              </select>
            </label>
          </div>
          <div className="flex flex-wrap gap-4 text-xs">
            <label><input type="checkbox" checked={capRawOnly} onChange={e => setCapRawOnly(e.target.checked)} /> 生データだけ保存</label>
            <label><input type="checkbox" checked={canExportCapture && capExport} disabled={!canExportCapture} onChange={e => setCapExport(e.target.checked)} /> 変換後に学習データセットを作成</label>
          </div>
          {missingRecordCalibration && <p className="text-xs">収録前に Robot Base と各アームの実測 / CAD TCP プロファイルを選んでください。</p>}
          {imuCalMissing && <p className="text-xs">対象アームの IMU 外部・時刻校正を選んでください。</p>}
          <section className="space-y-2 rounded border p-3 text-sm">
            <h3 className="font-semibold">収録前のタグの見え方</h3>
            <p>ボタンを押したら、普段どおりキューブをつかんで移動し、置きます。</p>
            <Button type="button" size="sm" variant="outline"
              disabled={busy || Boolean(captureStatus?.active) || !headCamera.device || !intrinsicsPath || !extrinsicsPath}
              onClick={() => void runAction(async () => {
                setVisibility(null);
                setCheckingVisibility(true);
                try {
                  const result = await api<VisibilityCheck>(root + "/apriltag/check-visibility", {
                    camera: cameraPayload, intrinsics_path: intrinsicsPath, extrinsics_path: extrinsicsPath,
                    board_path: boardPath || null, active_sides: activeSideList,
                  });
                  setVisibility({ settings: visibilitySettings, result });
                } finally { setCheckingVisibility(false); }
              })}>{checkingVisibility ? "確認中…" : "タグの見え方を約5秒測る"}</Button>
            {visibilityResult && <div className="space-y-2" role="status">
              <p>{visibilityResult.duration_s} 秒間 · 机タグのいずれかで確認できた画像 {visibilityResult.table_verified_frames}/{visibilityResult.frames} 枚</p>
              {visibilityResult.camera_moved && <p className="text-destructive">Head カメラと机タグの位置関係を確認し、机の校正をやり直してください。</p>}
              {Object.entries(visibilityResult.sides).map(([side, item]) => <p key={side}>
                {side === "left" ? "左" : "右"}グリッパーの姿勢有効率 {(item.valid_frames / visibilityResult.frames * 100).toFixed(1)}%
                {" · "}最長の見失い 約 {item.longest_untracked_ms} ms
                {item.mean_pose_confidence != null && ` · 平均姿勢信頼度 ${(item.mean_pose_confidence * 100).toFixed(0)}%`}
                {item.median_reprojection_rmse_px != null && ` · RMSE ${item.median_reprojection_rmse_px.toFixed(2)} px`}
              </p>)}
              <ul className="grid gap-1 text-xs sm:grid-cols-2">
                {[["机", visibilityResult.table_markers] as const, ...Object.entries(visibilityResult.sides).map(([side, item]) =>
                  [side === "left" ? "左" : "右", item.markers] as const)].flatMap(([group, markers]) => markers.map(marker =>
                  <li key={marker.id}>{group} タグ {marker.id} · {marker.frames}/{visibilityResult.frames} 枚
                    {marker.detection_rate != null && ` (${(marker.detection_rate * 100).toFixed(0)}%)`}
                    {marker.median_short_edge_px != null && ` · 短辺 ${marker.median_short_edge_px.toFixed(0)} px`}
                    {marker.median_incidence_deg != null && ` · 角度 ${marker.median_incidence_deg.toFixed(0)}°`}
                    {marker.median_reprojection_rmse_px != null && ` · RMSE ${marker.median_reprojection_rmse_px.toFixed(2)} px`}
                    {marker.mean_pose_confidence != null && ` · 信頼度 ${(marker.mean_pose_confidence * 100).toFixed(0)}%`}
                    {!marker.enabled && " · 参考"}
                  </li>))}
              </ul>
            </div>}
          </section>
          <LiveSensorMonitor
            api={api}
            baseUrl={baseUrl}
            activeSides={activeSideList as Side[]}
            cameraPayload={cameraPayload}
            wristCameras={captureSetup?.wrist_cameras ?? {}}
            grippers={captureSetup?.grippers ?? {}}
            encoderCalibrationPath={sharedProfiles.encoder_calibration_path}
            intrinsicsPath={intrinsicsPath || null}
            extrinsicsPath={extrinsicsPath || null}
            boardPath={boardPath || null}
            imuSourceType={capImuType}
            imuHost={imuHost}
            imuPort={imuPort}
            imuSerialPort={imuSerialPort}
            mocopi={captureSetup?.mocopi ?? null}
            initialMonitorId={state?.active_live_monitor_id ?? null}
            captureActive={Boolean(captureStatus?.active)}
            onMonitorStateChange={setLiveMonitorActive}
          />
          <div id="tracking-capture-controls" className="scroll-mt-6 flex flex-wrap gap-2">
            <Button
              type="button"
              disabled={busy || Boolean(captureStatus?.active) || !intrinsicsPath || !extrinsicsPath || !headCamera.device
                || missingRecordCalibration || imuCalMissing || (capTrackMode !== "mode_c_apriltag" && capImuType === "none")
                || (capTrackMode === "mode_e_apriltag_imu_mocopi" && (!mocopiRegPath || !captureSetup?.mocopi.reference_id))}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<CaptureStatus>(root + "/capture/start", {
                    repo_id: capRepoId,
                    task: capTask,
                    tracking_mode: capTrackMode,
                    ik_mode: capIkMode,
                    tcp_offset_mode: capOffsetMode,
                    active_sides: activeSideList,
                    fps: 30,
                    episode_time_s: capDuration,
                    camera: cameraPayload,
                    ...sharedProfiles,
                    raw_only: capRawOnly,
                    export_dataset: canExportCapture && capExport,
                    grippers: Object.fromEntries(Object.entries(captureSetup?.grippers ?? {}).filter(([side]) => activeSideList.includes(side))),
                    wrist_cameras: captureSetup?.wrist_cameras ?? {},
                    mocopi: capTrackMode === "mode_e_apriltag_imu_mocopi" ? captureSetup?.mocopi : null,
                    imu_source_type: capImuType,
                    imu_host: imuHost,
                    imu_port: imuPort,
                    imu_serial_port: imuSerialPort || null,
                  });
                  if (res) setCaptureStatus(res);
                })
              }
            >
              {captureStatus && !captureStatus.active ? "次のテイクを収録" : "収録開始"} ({capTrackMode})
            </Button>
            {captureStatus?.active && (
              <Button
                type="button"
                variant="destructive"
                disabled={busy}
                onClick={() =>
                  void runAction(async () => {
                    const res = await api<CaptureStatus>(`${root}/capture/${captureStatus.capture_id}/stop`, {});
                    if (res) {
                      setCaptureStatus(res);
                      if (res.convert_result) setConvertRes(res.convert_result);
                    }
                  })
                }
              >
                収録を停止
              </Button>
            )}
          </div>
          {captureStatus && (
            <div className="grid gap-3 rounded-lg border bg-muted/20 p-3 md:grid-cols-2">
              <img
                src={`${baseUrl}${root}/capture/${captureStatus.capture_id}/preview.jpg?t=${previewTick}`}
                alt="Live AprilTag HUD"
                className="max-h-72 w-full rounded border bg-black object-contain"
              />
              <div className="space-y-2 text-xs">
                <p>
                  フェーズ: <b>{captureStatus.phase}</b> · 経過 {captureStatus.hud.elapsed_s ?? 0} s · フレーム{" "}
                  {captureStatus.hud.frames ?? 0} · IMU {captureStatus.hud.imu_samples ?? 0}
                </p>
                <p>検出タグ IDs: {(captureStatus.hud.detected_tags ?? []).join(", ") || "なし"}</p>
                {captureStatus.hud.camera_moved && <p role="alert" className="text-destructive">Head Camera が移動しました。Table World を再校正してください。</p>}
                {captureStatus.hud.mocopi_frames != null && <p>mocopi {captureStatus.hud.mocopi_frames} フレーム</p>}
                {captureStatus.hud.imu_devices && Object.keys(captureStatus.hud.imu_devices).length > 0 &&
                  <details><summary>IMU 受信状態</summary><pre className="max-h-32 overflow-auto">{JSON.stringify(captureStatus.hud.imu_devices, null, 2)}</pre></details>}
                {!captureStatus.active && <Button type="button" size="sm" variant="outline" onClick={() => {
                  setAnaRawDir(captureStatus.raw_dir); setAnaSides(capSides); setTab("analyze");
                }}>このテイクをレビュー・再変換</Button>}
                {Object.entries(captureStatus.hud.sides ?? {}).map(([s, info]) => (
                  <div key={s} className="rounded border p-2">
                    <span className={info.valid ? "text-emerald-400 font-semibold" : "text-amber-400 font-semibold"}>
                      {s.toUpperCase()} · {info.valid ? "VALID" : "LOST"}
                    </span>{" "}
                    · 信頼度 {(info.confidence * 100).toFixed(0)}% · RMSE{" "}
                    {info.reprojection_rmse_px != null ? `${info.reprojection_rmse_px.toFixed(2)} px` : "—"}
                  </div>
                ))}
                {captureStatus.error && <p className="text-red-400">{captureStatus.error}</p>}
              </div>
              <div className="md:col-span-2">
                <MultiSensorTelemetryView
                  baseUrl={baseUrl}
                  frameTick={previewTick}
                  wristUrlForSide={side =>
                    captureStatus.hud.wrist_cameras?.[side]?.connected
                      ? `${root}/capture/${captureStatus.capture_id}/wrist/${side}.jpg`
                      : null
                  }
                  wristCameras={captureStatus.hud.wrist_cameras}
                  encoders={captureStatus.hud.encoders}
                  imuStreams={captureStatus.hud.imu_streams}
                  imuDevices={captureStatus.hud.imu_devices}
                  mocopi={captureStatus.hud.mocopi}
                  showHead={false}
                />
              </div>
            </div>
          )}
          {opticalTakes.length > 0 && <section className="space-y-2 rounded border p-3 text-sm">
            <h3 className="font-semibold">保存済み光学テイク</h3>
            {acceptedTakes.length > 0 && <Button type="button" size="sm" variant="outline"
              onClick={() => reviewOpticalTake(acceptedTakes[0])}>採用した {acceptedTakes.length} テイクを変換へ</Button>}
            <ul className="max-h-64 space-y-2 overflow-auto">
              {opticalTakes.map(take => <li key={take.capture_id} className="flex flex-wrap items-center gap-2 rounded border p-2">
                <span>{take.repo_id || take.task} · {take.frames} フレーム · {
                  take.selection === "accepted" ? "採用" : take.selection === "discarded" ? "棄却" :
                    take.status === "complete" ? "採否未決定" : "収録エラー"
                }</span>
                <Button type="button" size="sm" variant="outline" disabled={busy || take.status !== "complete"}
                  onClick={() => reviewOpticalTake(take)}>レビュー</Button>
                <Button type="button" size="sm" variant="outline" disabled={busy || take.status !== "complete" || take.selection === "accepted"}
                  onClick={() => void selectOpticalTake(take, "accepted")}>採用</Button>
                <Button type="button" size="sm" variant="outline" disabled={busy || take.selection === "discarded"}
                  onClick={() => void selectOpticalTake(take, "discarded")}>棄却</Button>
              </li>)}
            </ul>
          </section>}
        </div>
      )}

      {/* TAB 5: RECONVERT, COMPARE (EXP A-E) & MUJOCO VIDEO */}
      {tab === "analyze" && (
        <div id="tracking-analysis-controls" className="scroll-mt-6 space-y-4">
          <details className="space-y-2 rounded border p-3 text-sm">
            <summary className="cursor-pointer font-medium">Pick &amp; Place と Leader 方式の試行結果を集計</summary>
            <p className="text-xs">現場で観測した把持・配置と採否をテイクごとに入力します。実測とシミュレーションの試行は別の報告に保存します。</p>
            <textarea aria-label="収集試行 JSON" className={inputStyle + " w-full font-mono"} rows={5}
              placeholder='{"evidence":"measured","trials":[{"attempt_id":"take-01","method":"human_gripper","picked":true,"placed":true,"valid_episode":true,"duration_s":12}],"setup_s":{},"calibration_s":{},"hardware_cost_jpy":{}}'
              value={collectionInput} onChange={e => setCollectionInput(e.target.value)} />
            <Button type="button" size="sm" disabled={busy || !collectionInput.trim()} onClick={() => void runAction(async () => {
              setCollectionResult(await api<{ report_url: string }>(root + "/evaluate-collection", JSON.parse(collectionInput)));
            })}>試行数と成功率を集計する</Button>
            {collectionResult && <div><a className="underline" href={baseUrl + collectionResult.report_url} download>比較結果を保存</a>
              <pre className="max-h-48 overflow-auto text-xs">{JSON.stringify(collectionResult, null, 2)}</pre></div>}
          </details>
          <div className="grid gap-3 sm:grid-cols-2 lg:grid-cols-4">
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>対象 Take 番号 (保存済みセッション)</span>
              <input
                className={inputStyle}
                type="number"
                min={0}
                value={anaAttempt}
                onChange={e => setAnaAttempt(Number(e.target.value))}
              />
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground sm:col-span-3">
              <span>または raw フォルダ直接指定 (任意)</span>
              <input
                className={inputStyle}
                placeholder="空欄なら上のセッション Take を使用"
                value={anaRawDir}
                onChange={e => setAnaRawDir(e.target.value)}
              />
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>Tracking Mode</span>
              <select className={inputStyle} value={anaTrackMode} onChange={e => {
                setAnaTrackMode(e.target.value);
                if (e.target.value === "mode_a_mocopi") setAnaOffsetMode("existing_pivot");
                else if (anaOffsetMode === "existing_pivot") setAnaOffsetMode("optical_pivot");
              }}>
                {(state?.tracking_modes ?? []).map(m => (
                  <option key={m.id} value={m.id} disabled={m.id === "mode_b_mocopi_imu" || (m.id === "mode_e_apriltag_imu_mocopi" && !mocopiRegPath)}>
                    {m.label}{m.id === "mode_b_mocopi_imu" ? " · 手首と IMU World の独立校正が必要" : m.id === "mode_e_apriltag_imu_mocopi" && !mocopiRegPath ? " · mocopi 座標登録が必要" : ""}
                  </option>
                ))}
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>IK Mode（逆運動学ソルバ）</span>
              <select className={inputStyle} value={anaIkMode} onChange={e => setAnaIkMode(e.target.value)}>
                {(state?.ik_modes ?? []).map(m => (
                  <option key={m.id} value={m.id}>{m.label}</option>
                ))}
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>TCP Offset Mode（TCP 測定基準）</span>
              <select className={inputStyle} value={anaOffsetMode} onChange={e => setAnaOffsetMode(e.target.value)}>
                {(state?.tcp_offset_modes ?? []).map(m => (
                  <option key={m.id} value={m.id} disabled={analysisOffsetDisabled(m.id)}>{m.label}{analysisOffsetDisabled(m.id) ? " · この入力では利用不可" : ""}</option>
                ))}
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground">変換対象アーム
              <select className={inputStyle} value={anaSides} onChange={e => setAnaSides(e.target.value as Side | "both")}>
                <option value="both">両腕</option><option value="left">左のみ</option><option value="right">右のみ</option>
              </select>
            </label>
            {anaOffsetMode === "manual" && <label className="grid gap-1 text-xs text-muted-foreground">実測オフセット XYZ m
              <input className={inputStyle} value={manualOffsetXyz} onChange={e => setManualOffsetXyz(e.target.value)} />
            </label>}
            <label className="grid gap-1 text-xs text-muted-foreground">
              <span>時系列フィルタ</span>
              <select className={inputStyle} value={anaFilterMode} onChange={e => setAnaFilterMode(e.target.value)}>
                <option value="eskf">ESKF</option>
                <option value="offline_smoother">Offline Smoother</option>
                <option value="raw">Raw (フィルタなし比較用)</option>
              </select>
            </label>
            <label className="grid gap-1 text-xs text-muted-foreground sm:col-span-2">
              <span>16ch LeRobot Dataset 出力 Repo ID (任意)</span>
              <input
                className={inputStyle}
                placeholder="例: local/reconverted-v2 (空欄なら変換のみ)"
                value={anaExportRepo}
                onChange={e => setAnaExportRepo(e.target.value)}
              />
            </label>
            <label className="flex items-center gap-2 self-end pb-1 text-xs">
              <input
                type="checkbox"
                checked={anaExportVideo}
                onChange={e => setAnaExportVideo(e.target.checked)}
              />
              MuJoCo + 実映像 並置 MP4 を生成する
            </label>
          </div>

          <div className="flex flex-wrap gap-2">
            <Button
              type="button"
              disabled={busy || conversionActive || (!sessionId && !anaRawDir.trim())}
              onClick={() => void startConversion("selected")}
            >この設定で再変換・MuJoCo動画生成</Button>
            <Button type="button" variant="outline" disabled={busy || conversionActive || !sessionId}
              onClick={() => void startConversion("session")}>保存済みテイクを一括変換</Button>
            {acceptedTakes.length > 0 && <Button type="button" variant="outline" disabled={busy || conversionActive}
              onClick={() => void startConversion("optical")}>採用済みの光学テイクを一括変換</Button>}
            {conversionActive && <Button type="button" variant="outline" onClick={() => void runAction(async () => {
              setConversion(await api<ConversionJob>(`${root}/conversion-jobs/${conversion?.job_id}/cancel`, {}));
            })}>変換をキャンセル</Button>}
            <Button
              type="button"
              variant="outline"
              disabled={busy}
              onClick={() =>
                void runAction(async () => {
                  const res = await api<CompareResult>(root + "/compare-modes", {
                    ...sourcePayload(),
                    tracking_modes: cmpTrackModes,
                    ik_modes: cmpIkModes,
                    tcp_offset_mode: anaOffsetMode,
                    filter_mode: anaFilterMode,
                    manual_tcp_offset_m: anaOffsetMode === "manual" ? manualOffsetXyz.split(",").map(Number) : null,
                    ...sharedProfiles,
                    active_sides: analysisSides,
                    legacy_calibration_path: legacyCalibrationPath || null,
                  });
                  if (res) setCompareRes(res);
                })
              }
            >
              Mode A〜E &amp; IK 比較評価 (Exp E)
            </Button>
          </div>

          {conversion && <div className="space-y-1 rounded border p-2 text-sm" aria-live="polite">
            <p>{conversion.status} · {conversion.results.length} / {conversion.total}</p>
            {conversion.results.map((row, index) => <div key={index} className="flex items-center gap-2">
              <span>Take {row.attempt ?? "—"}</span>
              {row.result && <Button type="button" size="sm" variant="outline" onClick={() => setConvertRes(row.result)}>結果を開く</Button>}
              {row.error && <span className="text-destructive">{row.error}</span>}
            </div>)}
          </div>}
          {/* Compare mode checkboxes */}
          <div className="grid gap-2 rounded border bg-muted/20 p-2.5 text-xs md:grid-cols-2">
            <div>
              <p className="mb-1 font-medium">比較対象 Tracking Modes:</p>
              <div className="flex flex-wrap gap-2">
                {(state?.tracking_modes ?? []).map(m => (
                  <label key={m.id} className="flex items-center gap-1">
                    <input
                      type="checkbox"
                      checked={cmpTrackModes.includes(m.id)}
                      onChange={e =>
                        setCmpTrackModes(old =>
                          e.target.checked ? [...old, m.id] : old.filter(x => x !== m.id),
                        )
                      }
                    />
                    {m.id}
                  </label>
                ))}
              </div>
            </div>
            <div>
              <p className="mb-1 font-medium">比較対象 IK Modes:</p>
              <div className="flex flex-wrap gap-2">
                {(state?.ik_modes ?? []).map(m => (
                  <label key={m.id} className="flex items-center gap-1">
                    <input
                      type="checkbox"
                      checked={cmpIkModes.includes(m.id)}
                      onChange={e =>
                        setCmpIkModes(old =>
                          e.target.checked ? [...old, m.id] : old.filter(x => x !== m.id),
                        )
                      }
                    />
                    {m.id}
                  </label>
                ))}
              </div>
            </div>
          </div>

          {/* Convert Result + Side-by-Side MP4 Player */}
          {convertRes && (
            <div className="space-y-3 rounded-lg border p-3">
              <div className="flex flex-wrap items-center justify-between gap-2 text-sm">
                <b>
                  変換結果 · {convertRes.tracking_mode} + {convertRes.ik_mode} ({convertRes.tcp_offset_mode})
                </b>
                <div className="flex gap-2 text-xs">
                  <a className="underline" href={baseUrl + convertRes.csv_url} download>CSV ダウンロード</a>
                  <a className="underline" href={baseUrl + convertRes.plan_url} download>Plan JSON ダウンロード</a>
                </div>
              </div>
              <div className="grid gap-2 text-xs sm:grid-cols-2">
                {Object.entries(convertRes.summary.sides).map(([side, s]) => (
                  <div key={side} className="rounded border p-2 tabular-nums">
                    <b>{side.toUpperCase()}</b> · 有効率 {(s.tracking_availability * 100).toFixed(1)}% · 水平XY移動{" "}
                    {s.horizontal_span_xy_mm.toFixed(1)} mm · IK誤差 {s.ik_pos_rmse_mm.toFixed(2)} mm /{" "}
                    {s.ik_ori_rmse_deg.toFixed(2)}° · RMS Jerk {s.rms_joint_jerk_deg_s3.toFixed(0)} °/s³
                  </div>
                ))}
              </div>
              {convertRes.dataset_error && <p role="alert" className="text-xs text-destructive">{convertRes.dataset_error}</p>}
              {convertRes.dataset_manifest && <p className="text-xs">学習用 Dataset を保存しました {String(convertRes.dataset_manifest.repo_id)}</p>}
              {convertRes.review_url ? <TrackingReview key={convertRes.job_id} api={api} reviewUrl={convertRes.review_url}
                sides={Object.keys(convertRes.summary.sides)} videoUrl={convertRes.video_url ? baseUrl + convertRes.video_url : null} />
                : convertRes.video_url && <video controls playsInline className="max-h-[420px] w-full rounded bg-black" src={baseUrl + convertRes.video_url} />}
              {/* Experiment A-D evaluator */}
              <div className="flex flex-wrap items-end gap-2 border-t pt-3">
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>実験種別</span>
                  <select
                    className={inputStyle}
                    value={expKind}
                    onChange={e => setExpKind(e.target.value as "A" | "B" | "C" | "D" | "E")}
                  >
                    <option value="A">Exp A: 水平移動距離誤差 (100/200/300mm)</option>
                    <option value="B">Exp B: 一点固定回転 TCP ブレ</option>
                    <option value="C">Exp C: 静止安定性・ドリフト</option>
                    <option value="D">Exp D: オクルージョン・追跡有効率統計</option>
                    <option value="E">Exp E: mocopi 手首と TCP の相対姿勢</option>
                  </select>
                </label>
                <label className="grid gap-1 text-xs text-muted-foreground">
                  <span>アーム</span>
                  <select
                    className={inputStyle}
                    value={expSide}
                    onChange={e => setExpSide(e.target.value as "left" | "right")}
                  >
                    <option value="left">left</option>
                    <option value="right">right</option>
                  </select>
                </label>
                {expKind === "A" && (
                  <>
                    <label className="grid gap-1 text-xs text-muted-foreground">
                      <span>評価軸</span>
                      <select
                        className={inputStyle}
                        value={expAxis}
                        onChange={e => setExpAxis(e.target.value as "x" | "y" | "xy")}
                      >
                        <option value="x">X</option>
                        <option value="y">Y</option>
                        <option value="xy">XY 平面</option>
                      </select>
                    </label>
                    <label className="grid gap-1 text-xs text-muted-foreground">
                      <span>実測移動距離 (m, 任意)</span>
                      <input
                        className={inputStyle + " w-28"}
                        placeholder="例: 0.20"
                        value={expMeasuredDist}
                        onChange={e => setExpMeasuredDist(e.target.value)}
                      />
                    </label>
                  </>
                )}
                <Button
                  type="button"
                  size="sm"
                  variant="outline"
                  disabled={busy}
                  onClick={() =>
                    void runAction(async () => {
                      const res = await api<{ report_url?: string }>(root + "/evaluate-experiment", {
                        experiment: expKind,
                        plan_path: convertRes.plan_path,
                        side: expSide,
                        axis: expAxis,
                        measured_distance_m: expMeasuredDist.trim() ? Number(expMeasuredDist) : null,
                      });
                      if (res !== undefined) setExpRes(res);
                    })
                  }
                >
                  定量評価 Exp {expKind} を実行
                </Button>
              </div>
              {expRes?.report_url && <a className="underline text-xs" href={baseUrl + expRes.report_url} download>評価 JSON を保存</a>}
              {expRes !== null && (
                <pre className="max-h-52 overflow-auto rounded bg-muted/40 p-2 text-xs">
                  {JSON.stringify(expRes, null, 2)}
                </pre>
              )}
            </div>
          )}

          {/* Experiment E Comparison Table + Plot */}
          {compareRes && (
            <div className="space-y-3 rounded-lg border p-3">
              <div className="flex flex-wrap items-center justify-between gap-2 text-sm">
                <b>Mode A〜E &amp; IK 比較結果 (Experiment E)</b>
                <div className="flex gap-3 text-xs">
                  <a className="underline" href={baseUrl + compareRes.csv_url} download>比較 CSV</a>
                  <a className="underline" href={baseUrl + compareRes.json_url} download>比較 JSON</a>
                </div>
              </div>
              <div className="overflow-x-auto">
                <table className="w-full border-collapse text-left text-xs tabular-nums">
                  <thead>
                    <tr className="border-b">
                      <th className="p-2">Mode + IK</th>
                      <th className="p-2">Side</th>
                      <th className="p-2">有効率 (%)</th>
                      <th className="p-2">水平XY移動 (mm)</th>
                      <th className="p-2">IK Pos RMSE (mm)</th>
                      <th className="p-2">IK Ori RMSE (°)</th>
                      <th className="p-2">Max Vel (°/s)</th>
                      <th className="p-2">RMS Jerk (°/s³)</th>
                      <th className="p-2">Collision (%)</th>
                    </tr>
                  </thead>
                  <tbody>
                    {Object.entries(compareRes.summary.modes).flatMap(([modeName, mData]) =>
                      Object.entries(mData.sides).map(([side, s]) => (
                        <tr key={`${modeName}-${side}`} className="border-b">
                          <td className="whitespace-nowrap p-2 font-medium">{modeName}</td>
                          <td className="p-2">{side}</td>
                          <td className="p-2">{(s.tracking_availability * 100).toFixed(1)}</td>
                          <td className="p-2">{s.horizontal_span_xy_mm.toFixed(1)}</td>
                          <td className="p-2">{(s.ik_tcp_position_error_m.rmse * 1000).toFixed(2)}</td>
                          <td className="p-2">{s.ik_tcp_orientation_error_deg.rmse.toFixed(2)}</td>
                          <td className="p-2">{s.max_joint_velocity_deg_s.toFixed(1)}</td>
                          <td className="p-2">{s.rms_joint_jerk_deg_s3.toFixed(0)}</td>
                          <td className="p-2">{(mData.collision_rate * 100).toFixed(1)}</td>
                        </tr>
                      )),
                    )}
                  </tbody>
                </table>
              </div>
              <img
                src={baseUrl + compareRes.plot_url}
                alt="Mode comparison plots"
                className="max-h-96 rounded border bg-white"
              />
            </div>
          )}
        </div>
      )}
    </section>
  );
}
