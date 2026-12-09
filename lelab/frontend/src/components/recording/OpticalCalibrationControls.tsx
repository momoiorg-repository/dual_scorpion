import { useEffect, useRef, useState } from "react";
import { Button } from "@/components/ui/button";
import { CAD_SIDE_PATHS_MM } from "./humanGripperCadPaths";
import { CadSilhouetteLayer } from "./HumanGripperRulerDiagram";

export type StudioApi = <T,>(path: string, body?: unknown) => Promise<T>;
type Matrix = number[][];
type Pair = [Matrix, Matrix];
type KeyedPose = [Matrix, number[]];
type Side = "left" | "right";
type Marker = {
  marker_id: number;
  family: string;
  size_m: number;
  target: string;
  rigidity: string;
  placement_label: string;
  enabled: boolean;
};
type Board = { family: string; markers: Marker[] };
type HousingView = {
  annotated_url: string;
  detections: { marker_id: number; min_edge_px: number; cam_from_marker?: Matrix; reprojection_rmse_px?: number; ambiguity?: boolean }[];
  housing_markers: Record<Side, number[]>;
  housing_marker_sizes_mm?: Record<Side, Record<string, number>>;
  body_estimates: Record<Side, {
    world_from_body?: Matrix | null;
    world_xyz_m?: number[] | null;
    valid: boolean;
    reprojection_rmse_px: number;
    single_marker_ambiguous: boolean;
  }>;
  camera_monitor?: { camera_moved: boolean; table_markers_visible: number } | null;
};
type Anchor = { id: number; label: string };
type CalibrationCamera = {
  api: StudioApi; baseUrl: string; camera: unknown; boardPath: string; intrinsicsPath: string; extrinsicsPath: string;
};

const input = "min-w-0 rounded border bg-background px-2 py-1 text-sm";
const root = "/mocopi-recording/tracking";
const initialSweeps = { pivotFit: [] as Matrix[],
  pivotCheck: [] as Matrix[], keyedFit: [] as KeyedPose[], keyedCheck: [] as KeyedPose[] };

const CAD_CONTACT_BY_SIDE: Record<Side, string> = {
  left: "0.0331 0.0798 -0.0168",
  right: "-0.0331 0.0798 -0.0168",
};
const CAD_GRASP_BY_SIDE: Record<Side, string> = {
  left: "0.02 0.062 -0.018",
  right: "-0.02 0.062 -0.018",
};
const DEFAULT_FIXTURE_TEXT = "机の辺・平面合わせ（治具なし・CAD固定指基準）";
const TABLE_POSE_PRESETS = [
  { id: "fwd", label: "水平・奥向き (+Y) [推奨]", xyzw: "0 0 0 1", hint: "机に水平・指先をロボット側(+Y)・上面/カメラを上(+Z)" },
  { id: "right", label: "水平・右向き (+X)", xyzw: "0 0 -0.7071 0.7071", hint: "机に水平・指先を右(+X)・上面/カメラを上(+Z)" },
  { id: "left", label: "水平・左向き (-X)", xyzw: "0 0 0.7071 0.7071", hint: "机に水平・指先を左(-X)・上面/カメラを上(+Z)" },
  { id: "back", label: "水平・手前向き (-Y)", xyzw: "0 0 1 0", hint: "机に水平・指先を手前(-Y)・上面/カメラを上(+Z)" },
  { id: "down", label: "垂直・下向き (-Z)", xyzw: "-0.7071 0 0 0.7071", hint: "指先を真下(-Z)に立て・上面/カメラを奥(+Y)" },
] as const;

function rpyDegToXyzw(rollDeg: number, pitchDeg: number, yawDeg: number): string {
  const hr = (rollDeg * Math.PI) / 360;
  const hp = (pitchDeg * Math.PI) / 360;
  const hy = (yawDeg * Math.PI) / 360;
  const cr = Math.cos(hr), sr = Math.sin(hr);
  const cp = Math.cos(hp), sp = Math.sin(hp);
  const cy = Math.cos(hy), sy = Math.sin(hy);
  const qx = sr * cp * cy - cr * sp * sy;
  const qy = cr * sp * cy + sr * cp * sy;
  const qz = cr * cp * sy - sr * sp * cy;
  const qw = cr * cp * cy + sr * sp * sy;
  const fmt = (v: number) => String(Math.abs(v) < 1e-6 ? 0 : Math.round(v * 10000) / 10000);
  return `${fmt(qx)} ${fmt(qy)} ${fmt(qz)} ${fmt(qw)}`;
}

const MEASURED_CAD_PRESETS = {
  left: {
    outer_side: { markerId: 3, sizeMm: 28, xyzMm: [-2.0, 17.9, -54.9] as const, label: "左・外側面 (ID 3) CAD参考値" },
    top_camera: { markerId: 2, sizeMm: 20, xyzMm: [-16.5, 42.6, -67.4] as const, label: "左・カメラ上面 (ID 2) CAD参考値" },
  },
  right: {
    outer_side: { markerId: 7, sizeMm: 28, xyzMm: [2.0, 17.9, -54.9] as const, label: "右・外側面 (ID 7) CAD参考値" },
    top_camera: { markerId: 6, sizeMm: 20, xyzMm: [16.5, 42.6, -67.4] as const, label: "右・カメラ上面 (ID 6) CAD参考値" },
  },
} as const;

type TagFace = "outer_side" | "top_camera" | "inner_side" | "bottom";
type StickerRot = 0 | 90 | 180 | -90;

function describeWorldAxis(vec: number[]): string {
  const names = ["左 (-X)", "右 (+X)", "手前 (-Y)", "奥 (+Y)", "下 (-Z)", "上 (+Z)"];
  const comps = [vec[0], vec[1], vec[2]];
  let best = 0;
  for (let i = 1; i < 3; i++) if (Math.abs(comps[i]) > Math.abs(comps[best])) best = i;
  const idx = best * 2 + (comps[best] >= 0 ? 1 : 0);
  return `${names[idx]} (${Math.round(Math.abs(comps[best]) * 100)}%)`;
}

function MeasurementSchematicSvg({
  markerId,
  side,
  face,
  rotationDeg,
  xyzMm,
  sizeMm,
}: {
  markerId: number;
  side: Side;
  face: TagFace;
  rotationDeg: StickerRot;
  xyzMm: [number, number, number];
  sizeMm: string;
}) {
  return (
    <div className="grid gap-2 rounded border bg-background/70 p-2.5 text-[11px] sm:grid-cols-2">
      <svg viewBox="0 0 260 155" className="h-36 w-full rounded bg-slate-950/60 p-1" role="img"
        aria-label="AprilTag の原点と +X/+Y/+Z 測定軸の図">
        <text x="8" y="14" fill="#e2e8f0" fontSize="10" fontWeight="bold">① 測り始め (0,0,0) = 貼ったタグ中心</text>
        {/* Outer white quiet zone + inner black square */}
        <rect x="65" y="26" width="90" height="90" fill="#f8fafc" rx="2" />
        <rect x="75" y="36" width="70" height="70" fill="#0f172a" />
        {/* Characteristic white cells rotated to show tag TOP (+Y) */}
        <g transform={`translate(110 71) rotate(${rotationDeg})`}>
          <rect x="-25" y="-25" width="50" height="50" fill="none" stroke="#475569" strokeWidth="0.7" />
          {/* Top-right 1-cell white dot marker cues tag orientation */}
          <rect x="13" y="-23" width="9" height="9" fill="#ffffff" />
          <rect x="-12" y="-23" width="8" height="40" fill="#ffffff" />
          <line x1="-18" y1="-29" x2="18" y2="-29" stroke="#22c55e" strokeWidth="1.5" />
          <polygon points="0,-35 -4,-29 4,-29" fill="#22c55e" />
          <text x="-20" y="-36" fill="#4ade80" fontSize="8">タグ上辺</text>
        </g>
        {/* Sticker axes */}
        <circle cx="110" cy="71" r="3.2" fill="#ef4444" />
        <line x1="110" y1="71" x2="152" y2="71" stroke="#f87171" strokeWidth="1.8" />
        <text x="155" y="74" fill="#f87171" fontSize="9">+X 右</text>
        <line x1="110" y1="71" x2="110" y2="28" stroke="#4ade80" strokeWidth="1.8" />
        <text x="113" y="27" fill="#4ade80" fontSize="9">+Y 上</text>
        <circle cx="110" cy="71" r="6.5" fill="none" stroke="#60a5fa" strokeWidth="1.3" />
        <text x="160" y="92" fill="#60a5fa" fontSize="9">⊙ +Z 手前</text>
        <text x="160" y="105" fill="#94a3b8" fontSize="8.5">(本体奥が -Z)</text>
        {/* Black square edge dimension */}
        <line x1="75" y1="126" x2="145" y2="126" stroke="#fbbf24" strokeWidth="1.2" />
        <text x="72" y="140" fill="#fbbf24" fontSize="9">黒枠外寸のみ {sizeMm || "?"} mm (白余白除く)</text>
        <text x="8" y="150" fill="#94a3b8" fontSize="8.5">ID {markerId} ({side === "left" ? "左" : "右"} / {face})</text>
      </svg>

      <svg viewBox="-68 -86 176 146" className="h-36 w-full rounded bg-slate-950/60 p-1" role="img"
        aria-label="HumanGripper の TCP ゴール位置（可動指の回転軸ピン中心）">
        <text x="-64" y="-75" fill="#e2e8f0" fontSize="6.4" fontWeight="bold">② ゴール (TCP) = 可動指の付け根ピン中心 (Joint 8 実機CAD)</text>
        <CadSilhouetteLayer paths={CAD_SIDE_PATHS_MM} />
        <text x="-4" y="-56" fill="#93c5fd" fontSize="5.4">← カメラ上端</text>
        <text x="36" y="34" fill="#94a3b8" fontSize="5.2">指先 TPU (+83mm)</text>
        {/* Tag origin marker placed on the selected face */}
        {(() => {
          const tx = face === "top_camera" ? -31 : -20;
          const ty = face === "top_camera" ? -56 : face === "bottom" ? 36 : 16;
          return (
            <>
              <rect x={tx - 7} y={ty - 7} width="14" height="14" fill="#020617" stroke="#fbbf24" strokeWidth="1.0" />
              <circle cx={tx} cy={ty} r="2.6" fill="#ef4444" />
              <text x={tx - 24} y={ty + 15} fill="#fca5a5" fontSize="5.5">O:タグ中心</text>
              <line x1={tx} y1={ty} x2="0" y2="0" stroke="#34d399" strokeWidth="1.4" strokeDasharray="2.5 2" />
            </>
          );
        })()}
        {/* Target TCP joint pin */}
        <circle cx="0" cy="0" r="4.8" fill="#10b981" stroke="#ecfdf5" strokeWidth="1.2" />
        <text x="8" y="-7" fill="#34d399" fontSize="5.8" fontWeight="bold">P: TCP 回転軸中心</text>
        <text x="-64" y="54" fill="#cbd5e1" fontSize="5.6">
          実測値 XYZ: [{xyzMm[0]}, {xyzMm[1]}, {xyzMm[2]}] mm (奥行-Zは体内部のためマイナス)
        </text>
      </svg>
    </div>
  );
}

function rotAngleDeg(a: Matrix, b: Matrix): number {
  const tr =
    a[0][0] * b[0][0] + a[1][0] * b[1][0] + a[2][0] * b[2][0] +
    a[0][1] * b[0][1] + a[1][1] * b[1][1] + a[2][1] * b[2][1] +
    a[0][2] * b[0][2] + a[1][2] * b[1][2] + a[2][2] * b[2][2];
  const cos = Math.max(-1, Math.min(1, (tr - 1) * 0.5));
  return (Math.acos(cos) * 180) / Math.PI;
}

function playTone(freq: number, durationMs = 90) {
  try {
    const Ctx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!Ctx) return;
    const ctx = new Ctx();
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = "sine";
    osc.frequency.value = freq;
    gain.gain.value = 0.06;
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start();
    osc.stop(ctx.currentTime + durationMs / 1000);
    osc.onended = () => { void ctx.close().catch(() => {}); };
  } catch { /* ignore when audio is unavailable */ }
}

function readHousingFrame({ api, camera, boardPath, intrinsicsPath, extrinsicsPath }: CalibrationCamera,
  side: Side, step: "anchor" | "mount" | "pose", fast = false) {
  return api<HousingView>(root + "/apriltag/detect-frame", { camera, intrinsics_path: intrinsicsPath,
    extrinsics_path: extrinsicsPath || null, board_path: boardPath || null,
    calibration_side: side, calibration_step: step, ...(fast ? { fast: true } : {}) });
}

export function MarkerBoardEditor({ api, boardPath, onSaved }: {
  api: StudioApi; boardPath: string; onSaved: (path: string) => void;
}) {
  const [board, setBoard] = useState<Board | null>(null);
  const [geometry, setGeometry] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  async function load() {
    setBusy(true);
    setError("");
    try {
      setBoard(await api<Board>(root + "/calibration/boards/edit", { path: boardPath || null }));
      setGeometry("");
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  const update = (index: number, change: Partial<Marker>) => setBoard(current => current && ({
    ...current, markers: current.markers.map((marker, i) => i === index ? { ...marker, ...change } : marker),
  }));
  return <details className="space-y-2 rounded border p-3">
    <summary className="cursor-pointer text-sm font-medium">マーカー ID・印刷寸法・配置を編集</summary>
    <Button type="button" size="sm" variant="outline" disabled={busy} onClick={() => void load()}>選択した配置を読み込む</Button>
    {board && <div className="space-y-2 text-xs">
      <p>左右の上面・側面と机のタグを有効にします。指先タグを外した構成では、指先のチェックを外したままにします。</p>
      <p>黒枠外寸を入力します。先端は 8 mm、上面は 20 mm が初期値です。側面と机上の配置は現物を測って設定します。</p>
      <label className="flex items-center gap-2">Family
        <select className={input} value={board.family} onChange={e => {
          const family = e.target.value;
          setBoard({ ...board, family, markers: board.markers.map(marker => ({ ...marker, family })) });
        }}>
          {["tag36h11", "tag25h9", "tag16h5"].map(family => <option key={family}>{family}</option>)}
        </select>
      </label>
      <div className="overflow-auto"><table className="w-full text-left"><thead><tr>
        <th>配置</th><th>ID</th><th>黒枠 mm</th><th>有効</th>
      </tr></thead><tbody>
        {board.markers.map((marker, index) => <tr key={index}>
          <td>{marker.placement_label || `${marker.target} ${marker.rigidity}`}</td>
          <td><input className={input + " w-20"} aria-label={`${marker.placement_label} ID`} type="number" value={marker.marker_id}
            onChange={e => update(index, { marker_id: Number(e.target.value) })} /></td>
          <td><input className={input + " w-24"} aria-label={`${marker.placement_label} 黒枠 mm`} type="number" step="0.1" value={marker.size_m * 1000}
            onChange={e => update(index, { size_m: Number(e.target.value) / 1000 })} /></td>
          <td><input type="checkbox" checked={marker.enabled} aria-label={`${marker.placement_label} 有効`}
            onChange={e => update(index, { enabled: e.target.checked })} /></td>
        </tr>)}
      </tbody></table></div>
      <details><summary className="cursor-pointer">上級設定 Table World 内の配置と各マーカーの剛体変換</summary>
        <Button type="button" variant="outline" size="sm" onClick={() => setGeometry(JSON.stringify(board, null, 2))}>現在の配置を JSON に展開</Button>
        <textarea aria-label="マーカー配置 JSON" className={input + " w-full font-mono"} rows={7} value={geometry} onChange={e => setGeometry(e.target.value)} />
        <Button type="button" size="sm" variant="outline" disabled={!geometry.trim()} onClick={() => {
          try {
            const edited = JSON.parse(geometry) as Board;
            if (typeof edited.family !== "string" || !Array.isArray(edited.markers)) throw new Error("family と markers を含む配置が必要です");
            setBoard(edited); setGeometry(""); setError("");
          } catch (e) { setError((e as Error).message); }
        }}>配置表に反映</Button>
      </details>
      <Button type="button" size="sm" disabled={busy} onClick={() => {
        setBusy(true); setError("");
        void api<{ path: string }>(root + "/calibration/boards/save", board)
          .then(result => onSaved(result.path)).catch(e => setError((e as Error).message)).finally(() => setBusy(false));
      }}>配置プロファイルを保存</Button>
    </div>}
    {error && <p role="alert" className="text-xs text-destructive">{error}</p>}
  </details>;
}

export function MultiMarkerMountCalibration(props: CalibrationCamera & { onSaved: (path: string, side: Side) => void }) {
  const { api, baseUrl, boardPath, intrinsicsPath, onSaved } = props;
  const [side, setSide] = useState<Side>("left");
  const [samples, setSamples] = useState<{
    profile: string; ids: [number, number]; fit: Pair[]; validation: Pair[];
  } | null>(null);
  const [check, setCheck] = useState(false);
  const [preview, setPreview] = useState("");
  const [metrics, setMetrics] = useState<unknown>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const profile = JSON.stringify([boardPath, intrinsicsPath, props.camera]);
  const fitCount = samples?.fit.length ?? 0;
  const checkCount = samples?.validation.length ?? 0;

  async function run(action: () => Promise<void>) {
    setBusy(true); setError("");
    try { await action(); } catch (err) { setError((err as Error).message); }
    finally { setBusy(false); }
  }
  async function capture() {
    if (samples && samples.profile !== profile)
      throw new Error("校正設定が変わりました。サンプルを取り直してください。");
    const view = await readHousingFrame(props, side, "mount");
    setPreview(view.annotated_url);
    const [topId, sideId, extra] = view.housing_markers[side];
    if (topId === undefined || sideId === undefined || extra !== undefined)
      throw new Error("選んだグリッパーに固定筐体タグ2枚を設定してください。");
    if (samples && (samples.ids[0] !== topId || samples.ids[1] !== sideId))
      throw new Error("マーカー配置が変わりました。サンプルを取り直してください。");
    const [top, flank] = [topId, sideId].map(id => view.detections.find(marker => marker.marker_id === id));
    if (!top?.cam_from_marker || !flank?.cam_from_marker || top.ambiguity || flank.ambiguity
        || (top.reprojection_rmse_px ?? Infinity) > 1 || (flank.reprojection_rmse_px ?? Infinity) > 1)
      throw new Error("上面と側面の黒枠が同じ画像にはっきり映る角度で撮影してください。");
    const next = samples ?? { profile, ids: [topId, sideId] as [number, number], fit: [], validation: [] };
    const key = check ? "validation" : "fit";
    setSamples({ ...next, [key]: [...next[key], [top.cam_from_marker, flank.cam_from_marker] as Pair] });
  }
  async function save() {
    if (!samples || samples.profile !== profile) throw new Error("現在の設定でサンプルを取り直してください。");
    const [top_id, side_id] = samples.ids;
    const result = await api<{ path: string; metrics: unknown }>(root + "/calibration/boards/fit", {
      top_id, side_id, board_path: boardPath || null, fit: samples.fit, validation: samples.validation,
    });
    onSaved(result.path, side);
    setSamples(null);
    setCheck(false);
    setMetrics(result.metrics);
  }
  return <details className="space-y-2 rounded border p-3 text-sm">
    <summary className="cursor-pointer font-medium text-amber-400">[開発中 / 実験用] 上級設定 固定筐体タグの相対姿勢を測る</summary>
    <p>上面と側面を同じ画像に映し、距離や角度を変えて推定用に6枚、検証用に3枚を撮影します。</p>
    <div className="flex flex-wrap items-center gap-2">
      <label>対象グリッパー <select className={input} disabled={busy} value={side} onChange={e => {
        setSide(e.target.value as Side); setSamples(null); setCheck(false); setError(""); setMetrics(null);
      }}><option value="left">左</option><option value="right">右</option></select></label>
      <label><input type="checkbox" checked={check} disabled={busy} onChange={e => setCheck(e.target.checked)} /> 検証用に収録</label>
      <Button type="button" size="sm" disabled={busy || !intrinsicsPath} onClick={() => void run(capture)}>サンプルを追加</Button>
      <span>推定 {fitCount} 枚 / 検証 {checkCount} 枚</span>
      <Button type="button" size="sm" disabled={busy || samples?.profile !== profile || fitCount < 6 || checkCount < 3}
        onClick={() => void run(save)}>固定筐体の相対姿勢を検証・保存</Button>
      <Button type="button" size="sm" variant="outline" disabled={busy}
        onClick={() => { setSamples(null); setError(""); setMetrics(null); }}>サンプルを取り直す</Button>
    </div>
    {samples && <p role="status" className="text-emerald-500">選んだグリッパーの上面と側面を確認しました。</p>}
    {preview && <img className="max-h-48 rounded" alt="固定筐体タグの撮影画像" src={baseUrl + preview} />}
    {metrics != null && <pre className="max-h-48 overflow-auto text-xs">{JSON.stringify(metrics, null, 2)}</pre>}
    {error && <p role="alert" className="text-destructive">{error}</p>}
  </details>;
}

export default function OpticalCalibrationControls(props: CalibrationCamera & {
  onBoardSaved: (path: string) => void; onTcpSaved: (side: Side, path: string) => void;
  referenceId: string; onMocopiSaved: (path: string) => void;
  measuredMount?: { path: string; side: Side };
}) {
  const { api, baseUrl, boardPath, intrinsicsPath, extrinsicsPath, onBoardSaved, onTcpSaved, referenceId, onMocopiSaved } = props;
  const measuredMount = props.measuredMount?.path === boardPath && extrinsicsPath ? props.measuredMount : undefined;
  const [side, setSide] = useState<Side>(measuredMount?.side ?? "left");
  const [sweeps, setSweeps] = useState(initialSweeps);
  const [stage, setStage] = useState(measuredMount ? 1 : 0);
  const [check, setCheck] = useState(false);
  const [mount, setMount] = useState<{
    path: string; intrinsics: string; extrinsics: string; anchor?: Anchor;
  } | null>(measuredMount ? { path: boardPath, intrinsics: intrinsicsPath, extrinsics: extrinsicsPath } : null);
  const [contact, setContact] = useState(CAD_CONTACT_BY_SIDE.left);
  const [quaternion, setQuaternion] = useState("0 0 0 1");
  const [fixture, setFixture] = useState(DEFAULT_FIXTURE_TEXT);
  const [rpyText, setRpyText] = useState("0 0 0");
  const [pairs, setPairs] = useState("");
  const [reference, setReference] = useState("");
  const [preview, setPreview] = useState("");
  const [seen, setSeen] = useState<number[]>([]);
  const [measuredMarkerId, setMeasuredMarkerId] = useState<number>(3);
  const [measuredSizeMm, setMeasuredSizeMm] = useState("28");
  const [measuredFace, setMeasuredFace] = useState<TagFace>("outer_side");
  const [measuredRotDeg, setMeasuredRotDeg] = useState<StickerRot>(0);
  const [measuredXmm, setMeasuredXmm] = useState("-2.0");
  const [measuredYmm, setMeasuredYmm] = useState("17.9");
  const [measuredZmm, setMeasuredZmm] = useState("-54.9");
  const [axisSummary, setAxisSummary] = useState("");
  const [anchorSizeMm, setAnchorSizeMm] = useState("");
  const [lastDiag, setLastDiag] = useState<{ rmsePx: number | null; heightCm: number | null } | null>(null);
  const [autoCollecting, setAutoCollecting] = useState(false);
  const [autoHint, setAutoHint] = useState("");
  const autoAbortRef = useRef(false);
  const [quality, setQuality] = useState<unknown>(null);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  useEffect(() => () => { autoAbortRef.current = true; }, []);
  const mountReady = !!extrinsicsPath && mount?.path === boardPath
    && mount.intrinsics === intrinsicsPath && mount.extrinsics === extrinsicsPath;
  const numberList = (value: string, size: number) => {
    const pieces = value.trim().split(/[ ,]+/).filter(Boolean).map(Number);
    if (pieces.length !== size || pieces.some(x => !Number.isFinite(x))) throw new Error(`${size} 個の数値を入力してください`);
    return pieces;
  };
  async function run(operation: () => Promise<void>) {
    setBusy(true); setError("");
    try { await operation(); } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  function updateDiagFromView(view: HousingView) {
    setSeen(view.detections.map(detection => detection.marker_id));
    setPreview(view.annotated_url);
    const est = view.body_estimates?.[side];
    if (est?.world_from_body) {
      const m = est.world_from_body;
      setLastDiag({
        rmsePx: Number.isFinite(est.reprojection_rmse_px) ? est.reprojection_rmse_px : null,
        heightCm: est.world_xyz_m ? est.world_xyz_m[2] * 100 : (m[2]?.[3] ?? 0) * 100,
      });
      const yVec = [m[0][1], m[1][1], m[2][1]];
      const zVec = [m[0][2], m[1][2], m[2][2]];
      const hCm = est.world_xyz_m ? est.world_xyz_m[2] * 100 : (m[2]?.[3] ?? 0) * 100;
      setAxisSummary(`緑+Y(指先): ${describeWorldAxis(yVec)} · 青+Z(カメラ側): ${describeWorldAxis(zVec)} · 机からの高さ ${hCm.toFixed(1)} cm`);
    } else {
      setAxisSummary("");
    }
  }
  function selectGripperSide(arm: Side, faceOverride?: TagFace) {
    const face = faceOverride ?? (measuredFace === "top_camera" ? "top_camera" : "outer_side");
    const preset = face === "top_camera" ? MEASURED_CAD_PRESETS[arm].top_camera : MEASURED_CAD_PRESETS[arm].outer_side;
    setMeasuredMarkerId(preset.markerId);
    setMeasuredSizeMm(String(preset.sizeMm));
    setMeasuredXmm(String(preset.xyzMm[0]));
    setMeasuredYmm(String(preset.xyzMm[1]));
    setMeasuredZmm(String(preset.xyzMm[2]));
  }
  async function saveMeasuredTcp() {
    const size = Number(measuredSizeMm);
    const vals = [Number(measuredXmm), Number(measuredYmm), Number(measuredZmm)];
    if (!Number.isFinite(size) || size <= 2 || size > 300) {
      throw new Error("黒枠実寸 (mm) は 2〜300 の数値で入力してください");
    }
    if (vals.some(v => !Number.isFinite(v))) {
      throw new Error("タグ中心から TCP までの X, Y, Z (mm) を数値で入力してください");
    }
    const res = await api<{ path: string; board_path: string; metrics: unknown }>(root + "/calibration/tcp/measured", {
      side,
      marker_id: measuredMarkerId,
      size_mm: size,
      face: measuredFace,
      sticker_rotation_deg: measuredRotDeg,
      tcp_in_marker_mm: vals,
      board_path: boardPath || null,
      intrinsics_path: intrinsicsPath || null,
      extrinsics_path: extrinsicsPath || null,
    });
    if (res.board_path) onBoardSaved(res.board_path);
    onTcpSaved(side, res.path);
    setQuality(res.metrics);
    setAutoHint(`保存しました！下の「カメラで座標軸を確認」で指先+Y・上面+Z の向きをチェックできます。`);
  }
  async function readFrame(step: "anchor" | "pose", fast = false) {
    const view = await readHousingFrame(props, side, step, fast);
    updateDiagFromView(view);
    return view;
  }
  function evaluatePoseSample(view: HousingView):
    | { ok: true; transform: Matrix }
    | { ok: false; reason: string } {
    if (view.camera_monitor?.camera_moved) {
      return { ok: false, reason: "Head カメラと机タグの位置関係が変わりました。机の校正をやり直してください。" };
    }
    if (!view.camera_monitor?.table_markers_visible) {
      return { ok: false, reason: "グリッパーと一緒に、机タグ(100..103)を1枚以上映してください。" };
    }
    const anchor = mount?.anchor;
    if (anchor && !view.detections.some(item => item.marker_id === anchor.id)) {
      return { ok: false, reason: `${anchor.label}が隠れています。そのタグの黒枠全体（周りの白余白含む）を Head カメラに向けてください。` };
    }
    const observation = view.body_estimates[side];
    if (!observation?.world_from_body || !observation.valid) {
      return { ok: false, reason: "タグの姿勢を取得できませんでした。少し傾けてタグ全体をはっきり映してください。" };
    }
    if (observation.single_marker_ambiguous) {
      return {
        ok: false,
        reason: `カメラに正対しすぎて表裏が曖昧です (RMSE ${observation.reprojection_rmse_px.toFixed(2)} px)。タグが見える範囲で 15° ほど傾けてください。`,
      };
    }
    if (observation.reprojection_rmse_px > 2.5) {
      return {
        ok: false,
        reason: `再投影誤差が大きすぎます (RMSE ${observation.reprojection_rmse_px.toFixed(2)} px > 2.5 px)。タグが平らか、下の「黒枠実寸 mm」が実物と合っているか確認してください。`,
      };
    }
    return { ok: true, transform: observation.world_from_body };
  }
  function requireTable(view: HousingView) {
    if (view.camera_monitor?.camera_moved)
      throw new Error("Head カメラと机タグの位置関係が変わりました。机の校正をやり直してください。");
    if (!view.camera_monitor?.table_markers_visible)
      throw new Error("グリッパーと一緒に、机タグを1枚以上映してください。");
  }
  async function selectVisibleAnchor() {
    const view = await readFrame("anchor");
    requireTable(view);
    const ids = view.housing_markers[side];
    const [marker] = view.detections.filter(item => ids.includes(item.marker_id))
      .sort((a, b) => b.min_edge_px - a.min_edge_px);
    if (!marker)
      throw new Error("選んだグリッパーの固定タグを読み取れませんでした。黒枠全体と白い余白が欠けずにカメラに映る角度に調整してください。");
    const { marker_id } = marker;
    const result = await api<{ path: string; size_mm?: number }>(root + "/calibration/boards/use-anchor", {
      board_path: boardPath || null, side, marker_id,
    });
    const label = ids.length === 2 ? (marker_id === ids[0] ? "上面タグ" : "側面タグ") : "固定筐体タグ";
    const sizeMm = result.size_mm ?? view.housing_marker_sizes_mm?.[side]?.[String(marker_id)];
    if (sizeMm != null) setAnchorSizeMm(String(sizeMm));
    setMount({ path: result.path, intrinsics: intrinsicsPath, extrinsics: extrinsicsPath, anchor: { id: marker_id, label } });
    setSweeps(initialSweeps);
    setCheck(false);
    setAutoHint("");
    setStage(1);
    onBoardSaved(result.path);
    setQuality(null);
  }
  async function applyAnchorSizeMm() {
    if (!mount?.anchor) return;
    const sizeVal = Number(anchorSizeMm);
    if (!Number.isFinite(sizeVal) || sizeVal <= 2 || sizeVal > 300) {
      throw new Error("黒枠実寸 (mm) は 2〜300 の数値で入力してください");
    }
    const result = await api<{ path: string; size_mm?: number }>(root + "/calibration/boards/use-anchor", {
      board_path: boardPath || null, side, marker_id: mount.anchor.id, size_mm: sizeVal,
    });
    setMount({ path: result.path, intrinsics: intrinsicsPath, extrinsics: extrinsicsPath, anchor: mount.anchor });
    setSweeps(initialSweeps);
    setCheck(false);
    setQuality(null);
    onBoardSaved(result.path);
    setAutoHint(`ID ${mount.anchor.id} の黒枠実寸を ${sizeVal} mm に更新しました。`);
  }
  async function sample() {
    if (!mountReady || !mount) throw new Error("校正の設定が変わりました。使うタグを選び直してください。");
    const view = await readFrame("pose");
    const evaluated = evaluatePoseSample(view);
    if (!evaluated.ok) throw new Error(evaluated.reason);
    const { transform } = evaluated;
    if (stage === 1) {
      const key = check ? "pivotCheck" : "pivotFit";
      setSweeps(current => ({ ...current, [key]: [...current[key], transform] }));
    } else {
      const keys = numberList(quaternion, 4);
      const key = check ? "keyedCheck" : "keyedFit";
      setSweeps(current => ({ ...current, [key]: [...current[key], [transform, keys] as KeyedPose] }));
    }
  }
  async function startAutoCollect() {
    if (!mountReady || !mount) {
      setError("校正の設定が変わりました。使うタグを選び直してください。");
      return;
    }
    autoAbortRef.current = false;
    setAutoCollecting(true);
    setError("");
    let fitList = [...sweeps.pivotFit];
    let checkList = [...sweeps.pivotCheck];
    let switchedToVal = fitList.length >= 12;
    if (switchedToVal) setCheck(true);
    setAutoHint(switchedToVal
      ? `検証用 (${checkList.length}/8) を収集中… 先端を同じ点に当てたままゆっくり傾けてください`
      : `推定用 (${fitList.length}/12) を収集中… 先端を固定して左右・前後にゆっくり傾けてください`);
    try {
      while (!autoAbortRef.current && (fitList.length < 12 || checkList.length < 8)) {
        const view = await readFrame("pose", true);
        if (autoAbortRef.current) break;
        const evaluated = evaluatePoseSample(view);
        if (!evaluated.ok) {
          setAutoHint(`待機中: ${evaluated.reason}`);
          continue;
        }
        const tf = evaluated.transform;
        if (fitList.length < 12) {
          const minAng = fitList.length === 0 ? 999 : Math.min(...fitList.map(prev => rotAngleDeg(prev, tf)));
          if (minAng < 2.5) {
            setAutoHint(`推定用 (${fitList.length}/12): 前回の角度に近いです (${minAng.toFixed(1)}°)。もう少し傾きを変えてください`);
            continue;
          }
          fitList = [...fitList, tf];
          setSweeps(curr => ({ ...curr, pivotFit: fitList }));
          playTone(720, 70);
          if (fitList.length >= 12) {
            switchedToVal = true;
            setCheck(true);
            playTone(960, 140);
            setAutoHint("推定 12 枚完了！そのまま（または別の持ち方で同じ点に当てて）検証用 8 枚を傾け続けてください…");
          } else {
            setAutoHint(`推定用 ${fitList.length}/12 枚取得！(傾き差 ${minAng.toFixed(1)}°) ゆっくり傾け続けてください`);
          }
        } else if (checkList.length < 8) {
          const minAng = checkList.length === 0 ? 999 : Math.min(...checkList.map(prev => rotAngleDeg(prev, tf)));
          if (minAng < 2.5) {
            setAutoHint(`検証用 (${checkList.length}/8): もう少し傾きを変えてください (${minAng.toFixed(1)}°)`);
            continue;
          }
          checkList = [...checkList, tf];
          setSweeps(curr => ({ ...curr, pivotCheck: checkList }));
          playTone(840, 70);
          if (checkList.length >= 8) {
            playTone(1040, 180);
            setAutoHint("12 + 8 枚の自動収集が完了しました！下の「TCP 姿勢へ進む」または「Pivot 位置のみ反映 + CAD 軸で保存」を押してください。");
          } else {
            setAutoHint(`検証用 ${checkList.length}/8 枚取得！(傾き差 ${minAng.toFixed(1)}°)`);
          }
        }
      }
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setAutoCollecting(false);
    }
  }
  async function saveCad(usePivot: boolean) {
    if (usePivot && !mountReady) throw new Error("校正の設定が変わりました。使うタグを選び直してください。");
    const contactText = contact.trim() || CAD_CONTACT_BY_SIDE[side];
    const result = await api<{ path: string; mode: string; metrics: unknown }>(root + "/calibration/tcp/cad", {
      board_path: boardPath || null,
      intrinsics_path: intrinsicsPath || null,
      extrinsics_path: extrinsicsPath || null,
      side,
      fit: usePivot ? sweeps.pivotFit : null,
      validation: usePivot ? sweeps.pivotCheck : null,
      tcp_to_contact_m: numberList(contactText, 3),
      fixture_description: usePivot ? "Pivot位置計測 + CAD 既定軸（XYZW 手入力なし）" : "CAD 既定座標（治具・XYZW 手入力なし）",
    });
    onTcpSaved(side, result.path);
    setQuality(result.metrics ?? { mode: result.mode, status: "saved_cad_tcp", note: "Tab 4/5 の TCP Offset Mode を CAD Default (cad) にしてそのまま収録・変換できます" });
  }
  async function save() {
    if (!mountReady) throw new Error("校正の設定が変わりました。使うタグを選び直してください。");
    const result = await api<{ path: string; metrics: unknown }>(root + "/calibration/tcp/optical", {
      board_path: boardPath, intrinsics_path: intrinsicsPath, extrinsics_path: extrinsicsPath,
      side, fit: sweeps.pivotFit, validation: sweeps.pivotCheck, orientation_fit: sweeps.keyedFit,
      orientation_validation: sweeps.keyedCheck, tcp_to_contact_m: numberList(contact, 3), fixture_description: fixture,
    });
    onTcpSaved(side, result.path); setQuality(result.metrics);
  }
  const count = stage === 1
    ? [sweeps.pivotFit.length, sweeps.pivotCheck.length] : [sweeps.keyedFit.length, sweeps.keyedCheck.length];
  const sampleControls = <div className="space-y-2">
    <div className="flex flex-wrap items-center gap-2">
      <label><input type="checkbox" checked={check} disabled={busy || autoCollecting} onChange={e => setCheck(e.target.checked)} /> 検証用に収録</label>
      <Button type="button" size="sm" disabled={busy || autoCollecting || !mountReady} onClick={() => void run(sample)}>プレビューしてサンプルを追加</Button>
      {stage === 1 && !autoCollecting && (
        <Button type="button" size="sm" variant="secondary" disabled={busy || !mountReady || (count[0] >= 12 && count[1] >= 8)}
          onClick={() => void startAutoCollect()}>
          自動連続収集を開始 (手を傾けるだけ)
        </Button>
      )}
      {stage === 1 && autoCollecting && (
        <Button type="button" size="sm" variant="destructive"
          onClick={() => { autoAbortRef.current = true; }}>
          自動収集を停止
        </Button>
      )}
      <span>推定 {count[0]} 枚 / 検証 {count[1]} 枚</span>
      <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting}
        onClick={() => { setStage(stage - 1); setCheck(false); setAutoHint(""); setError(""); }}>
        {stage === 1 ? "使うタグを選び直す" : "Pivot に戻る"}
      </Button>
      {stage === 1 && <>
        <Button type="button" size="sm" disabled={busy || autoCollecting || !mountReady || count[0] < 12 || count[1] < 8}
          onClick={() => {
            if (!contact.trim() || contact === CAD_CONTACT_BY_SIDE.left || contact === CAD_CONTACT_BY_SIDE.right) {
              setContact(CAD_CONTACT_BY_SIDE[side]);
            }
            if (!quaternion.trim()) setQuaternion("0 0 0 1");
            if (!fixture.trim()) setFixture(DEFAULT_FIXTURE_TEXT);
            setStage(2);
            setCheck(false);
          }}>TCP 姿勢へ進む</Button>
        <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting || !mountReady || count[0] < 12 || count[1] < 8}
          onClick={() => void run(() => saveCad(true))}>Pivot 位置のみ反映 + CAD 軸で保存 (XYZW 不要)</Button>
      </>}
      {stage === 2 && <Button type="button" size="sm"
        disabled={busy || !mountReady || count[0] < 3 || count[1] < 2 || !contact || !fixture}
        onClick={() => void run(save)}>光学 TCP を検証・保存</Button>}
      <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting} onClick={() => {
        setSweeps(current => stage === 1 ? { ...current, pivotFit: [], pivotCheck: [] } :
          { ...current, keyedFit: [], keyedCheck: [] });
        setError(""); setAutoHint(""); setQuality(null);
      }}>サンプルを取り直す</Button>
    </div>
    {autoHint && <p role="status" className="rounded border bg-muted/30 px-2.5 py-1.5 text-xs">{autoHint}</p>}
  </div>;
  const parsedMeasuredXyz: [number, number, number] = [
    Number.isFinite(Number(measuredXmm)) ? Number(measuredXmm) : 0,
    Number.isFinite(Number(measuredYmm)) ? Number(measuredYmm) : 0,
    Number.isFinite(Number(measuredZmm)) ? Number(measuredZmm) : 0,
  ];
  const sideTagOptions = side === "left"
    ? [{ id: 3, label: "ID 3 (左・外側面)" }, { id: 2, label: "ID 2 (左・カメラ上面)" }]
    : [{ id: 7, label: "ID 7 (右・外側面)" }, { id: 6, label: "ID 6 (右・カメラ上面)" }];
  return <section id="tracking-gripper-calibration" className="scroll-mt-6 space-y-3 rounded-lg border p-3 text-sm">
    <div className="flex flex-wrap items-center justify-between gap-2">
      <h3 className="font-semibold">固定筐体タグ ↔ TCP 手測定（定規・ノギスで毎回実測）</h3>
      <label className="flex items-center gap-2 text-xs">対象グリッパー
        <select className={input} value={side} disabled={busy || autoCollecting} onChange={e => {
          const arm = e.target.value as Side;
          autoAbortRef.current = true;
          setSide(arm); selectGripperSide(arm); setMount(null); setContact(CAD_CONTACT_BY_SIDE[arm]);
          setAnchorSizeMm(""); setLastDiag(null); setAxisSummary(""); setAutoHint("");
          setSweeps(initialSweeps); setStage(0); setCheck(false); setQuality(null); setError("");
        }}><option value="left">左</option><option value="right">右</option></select>
      </label>
    </div>

    <div className="space-y-2.5 rounded border bg-muted/20 p-3 text-xs">
      <MeasurementSchematicSvg
        markerId={measuredMarkerId}
        side={side}
        face={measuredFace}
        rotationDeg={measuredRotDeg}
        xyzMm={parsedMeasuredXyz}
        sizeMm={measuredSizeMm}
      />

      <div className="grid gap-2 sm:grid-cols-3">
        <label className="grid gap-1">使用する貼付タグ ({side === "left" ? "左" : "右"})
          <select className={input} value={measuredMarkerId} onChange={e => {
            const id = Number(e.target.value);
            setMeasuredMarkerId(id);
            const face: TagFace = (id === 2 || id === 6) ? "top_camera" : "outer_side";
            setMeasuredFace(face);
            selectGripperSide(side, face);
          }}>
            {sideTagOptions.map(opt => <option key={opt.id} value={opt.id}>{opt.label}</option>)}
          </select>
        </label>
        <label className="grid gap-1">黒枠の一辺の実寸 (mm ※白余白除く)
          <input className={input} type="number" step="0.5" value={measuredSizeMm} onChange={e => setMeasuredSizeMm(e.target.value)} />
        </label>
        <label className="grid gap-1">タグを貼った面
          <select className={input} value={measuredFace} onChange={e => setMeasuredFace(e.target.value as TagFace)}>
            <option value="outer_side">外側面 (L/R 表示がある面)</option>
            <option value="top_camera">上面 (カメラ基板の上)</option>
            <option value="inner_side">内側面</option>
            <option value="bottom">底面</option>
          </select>
        </label>
      </div>

      <div className="space-y-1">
        <span className="font-medium text-muted-foreground">シールの貼り付け向き（貼ったシールを正面から見て、CAD基準の上向きからどれくらい回っていますか？）:</span>
        <div className="flex flex-wrap gap-1.5">
          {([
            [0, "0° (上辺が標準通り)"],
            [90, "90° 時計回り"],
            [180, "180° (上下逆)"],
            [-90, "90° 反時計回り"],
          ] as const).map(([deg, label]) => (
            <Button key={deg} type="button" size="sm" variant={measuredRotDeg === deg ? "default" : "outline"}
              onClick={() => setMeasuredRotDeg(deg)}>{label}</Button>
          ))}
        </div>
      </div>

      <div className="space-y-1.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <span className="font-medium text-muted-foreground">貼ったタグ中心 (0,0,0) → TCP (可動指回転軸ピン中心) までの実測距離 (mm):</span>
          <div className="flex flex-wrap gap-1.5">
            <Button type="button" size="sm" variant="outline" onClick={() => selectGripperSide(side, "outer_side")}>
              {MEASURED_CAD_PRESETS[side].outer_side.label}
            </Button>
            <Button type="button" size="sm" variant="outline" onClick={() => selectGripperSide(side, "top_camera")}>
              {MEASURED_CAD_PRESETS[side].top_camera.label}
            </Button>
          </div>
        </div>
        <div className="grid gap-2 sm:grid-cols-3">
          <label className="grid gap-1">タグ右 +X / 左 - へ (mm)
            <input className={input} type="number" step="0.5" value={measuredXmm} onChange={e => setMeasuredXmm(e.target.value)} />
          </label>
          <label className="grid gap-1">タグ上 +Y / 下 - へ (mm)
            <input className={input} type="number" step="0.5" value={measuredYmm} onChange={e => setMeasuredYmm(e.target.value)} />
          </label>
          <label className="grid gap-1">タグ面から手前 +Z / 本体奥 - へ (mm)
            <input className={input} type="number" step="0.5" value={measuredZmm} onChange={e => setMeasuredZmm(e.target.value)} />
          </label>
        </div>
      </div>

      <div className="flex flex-wrap gap-2 pt-1">
        <Button type="button" size="sm" disabled={busy || autoCollecting} onClick={() => void run(saveMeasuredTcp)}>
          定規実測値で TCP を保存
        </Button>
        <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting || !intrinsicsPath || !extrinsicsPath}
          onClick={() => void run(async () => { await readFrame("pose", true); })}>
          カメラで座標軸を確認
        </Button>
        <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting}
          onClick={() => void run(() => saveCad(false))}>CAD 既定値で保存 (手測定・治具不要)</Button>
      </div>
      <p className="text-[11px] text-muted-foreground">
        保存後にグリッパーを指先を奥 (+Y)・カメラ側を上 (+Z) に持って「カメラで座標軸を確認」を押すと、下のプレビュー画像で緑軸=+Y・青軸=+Z・机からの高さ(cm)を確認できます。
      </p>
    </div>

    {preview && <div className="space-y-1">
      <img className="max-h-56 rounded border" alt="光学校正プレビュー" src={baseUrl + preview} />
      <p className="text-xs text-muted-foreground">
        検出 ID: {seen.join(", ") || "なし"}
        {lastDiag?.rmsePx != null && ` · RMSE ${lastDiag.rmsePx.toFixed(2)} px`}
        {lastDiag?.heightCm != null && ` · 推定高さ Z ${lastDiag.heightCm.toFixed(1)} cm`}
      </p>
      {axisSummary && <p role="status" className="text-xs text-emerald-400">{axisSummary}</p>}
    </div>}

    <details className="rounded border border-dashed p-2 text-xs">
      <summary className="cursor-pointer font-medium text-amber-400">
        [開発中 / 実験用] 光学 Pivot・自動スイープによる TCP 校正（通常はオフ・上の定規実測を使用してください）
      </summary>
      <div className="mt-2 space-y-2 text-sm">
    {stage === 0 ? <>
      <p>立てた姿勢で側面のタグが見えるなら、その姿勢で始めてください。上面がよく見える場合は上面の1枚でも進めます。机タグも1枚以上映るようにしてください。</p>
      <div className="flex flex-wrap gap-2">
        <Button type="button" size="sm" disabled={busy || !intrinsicsPath || !extrinsicsPath}
          onClick={() => void run(selectVisibleAnchor)}>{busy ? "タグを確認中…" : "見えているタグ1枚で始める"}</Button>
      </div>
      {!extrinsicsPath && <p className="text-muted-foreground">先に机タグを校正するか、上の「定規実測値で TCP を保存」／「CAD 既定値で保存」から進められます。</p>}
    </> : <>
      {mountReady && mount ? <div className="space-y-1.5">
        <p role="status" className="text-emerald-500">
          {mount.anchor ? `${mount.anchor.label}で校正中です（ID ${mount.anchor.id}）。同じタグを映して続けます。` :
            "相対姿勢を保存したタグのうち、見えている方で校正を続けます。"}
        </p>
        {mount.anchor && anchorSizeMm && (
          <div className="flex flex-wrap items-center gap-2 text-xs text-muted-foreground">
            <span>貼った黒枠一辺の実寸 (mm):</span>
            <input className={input + " w-20"} type="number" step="0.5" aria-label="タグ黒枠実寸 mm"
              value={anchorSizeMm} disabled={busy || autoCollecting} onChange={e => setAnchorSizeMm(e.target.value)} />
            <Button type="button" size="sm" variant="outline" disabled={busy || autoCollecting}
              onClick={() => void run(applyAnchorSizeMm)}>実寸を反映</Button>
            <span>（高さ Z が実物と大幅にズレる場合は定規で黒枠を測って変更してください）</span>
          </div>
        )}
      </div> : <p role="status">校正の設定が変わりました。使うタグを選び直してください。</p>}
      <p>{stage === 1
        ? "固定指の先端を机の印（1点）に当て、「自動連続収集を開始」を押してから、先端が滑らないように左右・前後へゆっくり傾けてください（推定12枚＋検証8枚を自動取得します）。"
        : "同じタグを映しながら、グリッパーを机の基準向き（下のプリセットボタンで選択可）に置いて撮影します。正対しすぎて曖昧エラーが出る場合は 15° ほどカメラ側へ傾けて、異なる2方向以上で推定3枚以上・検証2枚以上を撮影してください。"}
      </p>
    </>}
    {stage === 2 && <div className="space-y-3 rounded border bg-muted/20 p-2.5 text-xs">
      <div className="space-y-1">
        <p className="font-semibold">治具なし・手入力不要の手順（机の向きプリセットを使う）</p>
        <p className="text-muted-foreground">
          下のプリセットボタンを押すだけで「既知 TCP 姿勢 XYZW」「固定接触点 XYZ」「方法名」が自動入力されます。
          グリッパーを閉じて机に置き、<b>向きを2パターン以上</b>（例:「水平・奥向き」で推定2枚 → 「水平・右向き」または「水平・左向き」に変えて推定1〜2枚）計3枚以上撮影し、次に「検証用に収録」へ切り替えて2枚以上撮影してください。
        </p>
      </div>
      <div className="space-y-1">
        <span className="font-medium text-muted-foreground">1. 机に置いた向きを選択 (XYZW を自動入力):</span>
        <div className="flex flex-wrap gap-1.5">
          {TABLE_POSE_PRESETS.map(p => (
            <Button key={p.id} type="button" size="sm" variant={quaternion === p.xyzw ? "default" : "outline"}
              title={p.hint} onClick={() => setQuaternion(p.xyzw)}>
              {p.label}
            </Button>
          ))}
        </div>
        <div className="flex flex-wrap items-center gap-2 pt-1">
          <span className="text-muted-foreground">任意角度 (Roll Pitch Yaw 度 → XYZW):</span>
          <input className={input + " w-28"} aria-label="Roll Pitch Yaw 度" value={rpyText} onChange={e => setRpyText(e.target.value)} />
          <Button type="button" size="sm" variant="outline" onClick={() => {
            const vals = rpyText.trim().split(/[\s,]+/).map(Number);
            if (vals.length === 3 && vals.every(Number.isFinite)) setQuaternion(rpyDegToXyzw(vals[0], vals[1], vals[2]));
          }}>角度を XYZW に反映</Button>
        </div>
      </div>
      <div className="space-y-1">
        <span className="font-medium text-muted-foreground">2. 机の印に当てた場所 ({side === "left" ? "左手" : "右手"} CAD 実寸を自動選択):</span>
        <div className="flex flex-wrap gap-1.5">
          <Button type="button" size="sm" variant={contact === CAD_CONTACT_BY_SIDE[side] ? "default" : "outline"}
            onClick={() => setContact(CAD_CONTACT_BY_SIDE[side])}>固定指の先端 (CAD実寸) [推奨]</Button>
          <Button type="button" size="sm" variant={contact === CAD_GRASP_BY_SIDE[side] ? "default" : "outline"}
            onClick={() => setContact(CAD_GRASP_BY_SIDE[side])}>把持中心 (CAD)</Button>
          <Button type="button" size="sm" variant={contact === "0 0 0" ? "default" : "outline"}
            onClick={() => setContact("0 0 0")}>TCP 原点 (0 0 0)</Button>
        </div>
      </div>
      <div className="grid gap-2 sm:grid-cols-3">
        <label>既知 TCP 姿勢 XYZW <input className={input + " w-full"} value={quaternion} onChange={e => setQuaternion(e.target.value)} /></label>
        <label>TCP 座標系での固定接触点 XYZ m <input className={input + " w-full"} value={contact} onChange={e => setContact(e.target.value)} /></label>
        <label>接触点と軸を規定する治具 <input className={input + " w-full"} value={fixture} onChange={e => setFixture(e.target.value)} /></label>
      </div>
    </div>}
    {stage > 0 && sampleControls}
      </div>
    </details>
    {quality != null && <details><summary>検証結果</summary><pre className="max-h-48 overflow-auto text-xs">{JSON.stringify(quality, null, 2)}</pre></details>}
    <details className="rounded border p-2"><summary className="cursor-pointer">mocopi World を Table World に登録する</summary>
      <p>同じ物理参照点を両方の座標系で測ります。推定に3点以上、独立した検証に2点以上を使います。手首とグリッパー先端は別の対応点として扱います。</p>
      <label>治具と対応点の説明 <input className={input} value={reference} onChange={e => setReference(e.target.value)} /></label>
      <textarea className={input + " w-full font-mono"} aria-label="mocopi 対応点 JSON" rows={4} value={pairs} onChange={e => setPairs(e.target.value)}
        placeholder='{"fit_source_m":[],"fit_target_m":[],"validation_source_m":[],"validation_target_m":[]}' />
      <Button type="button" size="sm" disabled={busy || !referenceId || !pairs || !reference} onClick={() => void run(async () => {
        const result = await api<{ path: string; metrics: unknown }>(root + "/calibration/mocopi/register", { ...JSON.parse(pairs),
          board_path: boardPath || null, reference_id: referenceId, reference_description: reference });
        onMocopiSaved(result.path); setQuality(result.metrics);
      })}>対応点を検証して保存</Button>
    </details>
    {error && <p role="alert" className="text-destructive">{error}</p>}
  </section>;
}
