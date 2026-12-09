import { useCallback, useEffect, useState } from "react";
import { Button } from "@/components/ui/button";
import type { ManagedCamera, ManagedCameraRole } from "@/lib/cameraConfig";
import CameraCaptureFields, { type CameraMode } from "./CameraCaptureFields";

type Api = <T,>(path: string, body?: unknown) => Promise<T>;
type Device = {
  device: string; node: string; aliases: string[]; index: number;
  name: string; physical_id: string; hardware_id: string; capture: boolean; modes?: CameraMode[];
};
type Configurations = Record<ManagedCameraRole, ManagedCamera>;
type Catalog = {
  devices: Device[];
  defaults: Partial<Record<ManagedCameraRole, Partial<ManagedCamera> & { preferred_device_name?: string }>>;
};
type Identification = Record<string, { image?: string; error?: string }>;

type ErrorStats = { p95?: number; max?: number };
export type CameraMetrics = {
  requested_fps?: number; actual_fps?: number | null; max_interval_s?: number;
  width?: number; height?: number; actual_native_width?: number; actual_native_height?: number;
  fourcc?: string; actual_fourcc?: string | null; status?: string; passes?: boolean; error?: string;
  producer_skipped_frames?: number; estimated_gap_frames?: number; sampled_content_repeats?: number;
  read_latency_s?: ErrorStats; encoding_latency_s?: ErrorStats;
  absolute_offset_s?: ErrorStats; duplicate_rate?: number; check_bandwidth?: boolean;
  writer?: { queue_size: number; queue_capacity: number; max_queue_size: number; max_queue_bytes: number } | null;
};
type Probe = { cameras: Partial<Record<ManagedCameraRole, CameraMetrics>>; images: Record<string, string>; fake?: boolean };
type Job = { status: string; preview?: Probe; result?: Probe; error?: string };
const roles: ManagedCameraRole[] = ["head", "wrist_left", "wrist_right"];
const labels = {
  head: "Head camera（俯瞰カメラ）",
  wrist_left: "Left wrist camera（左グリッパーカメラ）",
  wrist_right: "Right wrist camera（右グリッパーカメラ）",
};
const assignmentLabels = { head: "Head", wrist_left: "Left Wrist", wrist_right: "Right Wrist" };

const input = "min-w-0 rounded-md border border-border bg-background px-2.5 py-1.5 text-sm";
const ms = (n?: number) => n == null ? "—" : (n * 1000).toFixed(1) + " ms";
export function CameraQuality({ role, quality }: { role: string; quality: CameraMetrics }) {
  return <div className="space-y-1 rounded border p-2 text-xs">
    <p className="font-medium">{labels[role as ManagedCameraRole] ?? role} · {quality.status ?? (quality.passes ? "passed" : "check")}</p>
    {quality.error ? <p role="alert" className="text-red-500">{quality.error}</p> : <>
      <p>{quality.actual_fps?.toFixed(2) ?? "—"} / {quality.requested_fps ?? "—"} FPS · 最大間隔 gap {ms(quality.max_interval_s)}</p>
      {quality.actual_native_width && <p>Native（取得解像度） {quality.actual_native_width}×{quality.actual_native_height}</p>}
      {quality.width && <p>Saved（保存解像度） {quality.width}×{quality.height} · {quality.actual_fourcc ?? quality.fourcc ?? "—"}</p>}
      <p>Producer skips（ドロップ） {quality.producer_skipped_frames ?? "—"} · gap frames（欠落推定） {quality.estimated_gap_frames ?? "—"} · repeats（重複フレーム） {quality.sampled_content_repeats ?? "—"}</p>
      <p>Read P95（読込遅延） {ms(quality.read_latency_s?.p95)} · JPEG P95（圧縮遅延） {ms(quality.encoding_latency_s?.p95)}</p>
      {quality.absolute_offset_s && <p>Sync P95（同期ズレ） {ms(quality.absolute_offset_s.p95)} · max {ms(quality.absolute_offset_s.max)} · reuse（流用率） {((quality.duplicate_rate ?? 0) * 100).toFixed(1)}%</p>}
      {quality.writer && <p>Queue（書込待機） {quality.writer.queue_size}/{quality.writer.queue_capacity} · peak {quality.writer.max_queue_size} ({(quality.writer.max_queue_bytes / 1048576).toFixed(1)} MiB)</p>}
      {quality.check_bandwidth && <p className="text-amber-600">Low FPS with concurrent capture（同時撮影で FPS が低下しています。USB 帯域を確認し、単独テストと比較してください。）</p>}
      {quality.passes === false && <p className="text-red-500">Camera quality check failed（カメラ品質チェック不合格）</p>}
    </>}
  </div>;
}

function matchDevice(device: string | number, catalog: Device[]) {
  const path = String(device).trim();
  return catalog.find(item => path === String(item.index) || path === item.node || path === item.device || item.aliases.includes(path));
}

function cameraBinding(camera?: Device) {
  return {
    physical_id: camera?.physical_id,
    hardware_id: camera?.hardware_id,
  };
}

function savedDevice(camera: ManagedCamera, catalog: Device[]) {
  const matches = (device: Device) => device.capture &&
    (!camera.physical_id || camera.physical_id === device.physical_id) &&
    (!camera.hardware_id || camera.hardware_id === device.hardware_id);
  const matchingPath = matchDevice(camera.device, catalog);
  if (matchingPath && matches(matchingPath)) return matchingPath;
  if (camera.physical_id) {
    const candidates = catalog.filter(matches);
    if (candidates.length === 1) return candidates[0];
  }
}

export default function MocopiCameraSettings({ api, cameras, change, seed, fake, fps, onBusy }: {
  api: Api; cameras: Configurations; change: (role: ManagedCameraRole, camera: ManagedCamera) => void;
  seed: (defaults: Partial<Configurations>, overwrite: boolean) => void;
  fake: boolean; fps: number; onBusy: (active: boolean) => void;
}) {
  const [catalog, setCatalog] = useState<Catalog>({ devices: [], defaults: {} });
  const [seconds, setSeconds] = useState(8);
  const [id, setId] = useState("");
  const [testedConfig, setTestedConfig] = useState("");
  const [job, setJob] = useState<Job | null>(null);
  const [error, setError] = useState("");
  const [identifying, setIdentifying] = useState(false);
  const [identification, setIdentification] = useState<Identification | null>(null);
  const testing = job?.status === "running";
  const busy = testing || identifying;
  const settingsKey = JSON.stringify({ cameras, fps, fake });
  const matchesSettings = testedConfig === settingsKey;
  const discover = useCallback(async (overwrite = false) => {
    try {
      const result = await api<Catalog>("/mocopi-recording/cameras/devices");
      setCatalog(result);
      setIdentification(null);
      const resolved = Object.fromEntries(roles.flatMap(role => {
        const spec = result.defaults[role];
        if (!spec) return [];
        const matching = spec.preferred_device_name
          ? result.devices.filter(device => device.capture && device.name.toLowerCase().includes(spec.preferred_device_name!.toLowerCase()))
          : [];
        const identity = matching.length === 1 ? matching[0] : matchDevice(spec.device ?? "", result.devices);
        const { preferred_device_name, ...defaults } = spec;
        return [[role, { ...defaults, device: identity?.capture ? identity.device : spec.device ?? "", ...cameraBinding(identity) }]];
      }));
      seed(resolved, overwrite);
    } catch (e) { setError((e as Error).message); }
  }, [api, seed]);
  useEffect(() => { void discover(); }, [discover]);
  useEffect(() => { onBusy(busy); return () => onBusy(false); }, [busy, onBusy]);
  useEffect(() => {
    if (busy || fake) return;
    const restored: Partial<Configurations> = {};
    for (const role of roles) {
      const camera = cameras[role];
      const device = camera.physical_id && savedDevice(camera, catalog.devices);
      if (device && device.device !== camera.device) restored[role] = { ...camera, device: device.device, ...cameraBinding(device) };
    }
    if (Object.keys(restored).length) seed(restored, true);
  }, [busy, cameras, catalog, fake, seed]);
  useEffect(() => {
    if (!id) return;
    let cancelled = false;
    let timer: number;
    const poll = async () => {
      try {
        const next = await api<Job>("/mocopi-recording/jobs/" + id);
        if (cancelled) return;
        setJob(next);
        setError("");
        if (next.status !== "running") return;
      } catch (e) {
        if (!cancelled) setError((e as Error).message);
      }
      if (!cancelled) timer = window.setTimeout(poll, 400);
    };
    void poll();
    return () => { cancelled = true; window.clearTimeout(timer); };
  }, [api, id]);

  async function identify() {
    setError("");
    setIdentifying(true);
    setIdentification(null);
    try {
      const result = await api<{ devices: Device[]; previews: Identification }>("/mocopi-recording/cameras/previews", {});
      setCatalog(old => ({ ...old, devices: result.devices }));
      setIdentification(result.previews);
    } catch (e) { setError((e as Error).message); }
    finally { setIdentifying(false); }
  }

  async function test(role?: ManagedCameraRole) {
    setError(""); setId(""); setJob({ status: "running" }); setTestedConfig(settingsKey);
    try {
      const result = await api<{ id: string }>("/mocopi-recording/cameras/test", {
        cameras: role ? { [role]: cameras[role] } : cameras,
        seconds, dataset_fps: fps, fake,
      });
      setId(result.id);
    } catch (e) { setError((e as Error).message); setJob(null); }
  }

  const devices = catalog.devices.filter(device => device.capture).sort((a, b) => a.index - b.index);
  const assigned: Partial<Record<ManagedCameraRole, Device>> = Object.fromEntries(
    roles.map(role => [role, cameras[role].enabled ? savedDevice(cameras[role], devices) : undefined]),
  );
  function assign(role: ManagedCameraRole, device: Device) {
    const updates: Partial<Configurations> = { [role]: { ...cameras[role], enabled: true, device: device.device, ...cameraBinding(device) } };
    for (const other of roles) {
      if (other !== role && assigned[other]?.physical_id === device.physical_id) updates[other] = { ...cameras[other], enabled: false };
    }
    seed(updates, true);
    setError("");
  }

  const preview = matchesSettings ? job?.result ?? job?.preview : undefined;
  return <section className="space-y-4">
    <div className="flex flex-wrap items-center gap-2">
      {!fake && <Button size="sm" type="button" disabled={busy} onClick={() => void identify()}>
        {identification ? "プレビューを更新" : "映像でカメラを選ぶ"}
      </Button>}
      <Button size="sm" type="button" variant="outline" onClick={() => void test()} disabled={busy}>Test enabled cameras together</Button>
      <span className="text-xs text-muted-foreground">（有効なカメラを同時テスト）</span>
    </div>
    {testedConfig && !matchesSettings && <p className="text-xs text-muted-foreground">Camera settings changed（カメラ設定を変更しました。現在の設定でもう一度テストしてください。）</p>}
    {identifying && <p role="status" className="text-sm">接続中のカメラのプレビューを取得中…</p>}
    {testing && <p role="status" className="text-sm">Testing {fake ? "fake" : "physical"} cameras（{fake ? "ダミー" : "物理"}カメラをテスト中…）</p>}
    {(error || (matchesSettings && job?.error)) && <p role="alert" className="text-sm text-red-500">{error || job?.error}</p>}
    {!fake && identification && (
      devices.length ? <div className="grid gap-3 sm:grid-cols-2">
        {devices.map(device => {
          const result = identification[device.device];
          const attached = roles.find(role => assigned[role]?.device === device.device);
          const title = `${device.name} · video${device.index}`;
          return <div key={device.device} className="min-w-0 space-y-2 rounded-md border p-2.5">
            <p className="break-words text-sm font-medium">{title}</p>
            {result?.image && <img className="aspect-[4/3] w-full rounded bg-muted object-contain" alt={`${title} のプレビュー`}
              src={"data:image/jpeg;base64," + result.image} />}
            {result?.error && <p role="alert" className="break-words text-xs text-red-500">{result.error}</p>}
            <div className="flex flex-wrap gap-1">
              {roles.map(role => <Button key={role} size="sm" type="button" variant={attached === role ? "default" : "outline"}
                aria-label={`${title} を ${assignmentLabels[role]} に設定`} aria-pressed={attached === role}
                disabled={busy} onClick={() => assign(role, device)}>{assignmentLabels[role]}</Button>)}
            </div>
          </div>;
        })}
      </div> : <p role="status" className="text-sm">接続中のカメラが見つかりません。</p>
    )}
    {roles.map(role => {
      const camera = cameras[role];
      const device = assigned[role];
      return <div key={role} className="space-y-2 rounded-md border p-3">
        {fake ? <label className="flex gap-2 text-sm font-medium">
          <input type="checkbox" checked={camera.enabled} disabled={busy} onChange={e => change(role, { ...camera, enabled: e.target.checked })} />
          {labels[role]}
        </label> : <label className="grid gap-1 text-sm font-medium">{labels[role]}
          <select className={input} disabled={busy} value={camera.enabled ? device?.device ?? "" : "off"} onChange={e => {
            if (e.target.value === "off") change(role, { ...camera, enabled: false });
            else {
              const chosen = devices.find(item => item.device === e.target.value);
              if (chosen) assign(role, chosen);
            }
          }}>
            <option value="" disabled>{camera.device ? "前回のカメラが見つかりません" : "カメラを選ぶ"}</option>
            <option value="off">使用しない</option>
            {devices.map(item => <option key={item.device} value={item.device}>{item.name} · video{item.index}</option>)}
          </select>
        </label>}
        {camera.enabled && <details className="space-y-2">
          <summary className="cursor-pointer text-xs text-muted-foreground">撮影設定（解像度・FPS・回転）</summary>
          <label className="grid gap-1 text-xs">Camera name（カメラ識別名）
            <input className={input} disabled={busy} value={camera.name} onChange={e => change(role, { ...camera, name: e.target.value })} />
          </label>
          <fieldset disabled={busy}>
            <CameraCaptureFields camera={camera} modes={device?.modes} onChange={next => change(role, { ...camera, ...next, fps: next.fps ?? camera.fps, fourcc: next.fourcc ?? camera.fourcc })} />
          </fieldset>
          <Button type="button" size="sm" variant="outline" disabled={busy || (!fake && !device)} onClick={() => void test(role)}>Test {labels[role].toLowerCase()}（単独テスト）</Button>
        </details>}
        {preview?.images[role] && <img className="max-h-52 rounded object-contain" alt={labels[role] + " test preview"} src={"data:image/jpeg;base64," + preview.images[role]} />}
        {preview?.cameras[role] && <CameraQuality role={role} quality={preview.cameras[role]!} />}
      </div>;
    })}
    <details className="space-y-2">
      <summary className="cursor-pointer text-xs text-muted-foreground">カメラの詳細設定（再検出・テスト時間）</summary>
      <div className="flex flex-wrap gap-2">
        <Button size="sm" type="button" variant="outline" disabled={busy} onClick={() => void discover()}>Refresh camera devices（カメラ再検出）</Button>
        <Button size="sm" type="button" variant="outline" disabled={busy} onClick={() => void discover(true)}>Use tracking defaults（既定カメラ設定に戻す）</Button>
        <label className="text-sm">Test seconds（テスト秒数） <input className={input + " w-20"} type="number" min={5} max={30}
          value={seconds} disabled={busy} onChange={e => setSeconds(Number(e.target.value))} /></label>
      </div>
      <p className="text-xs text-muted-foreground">Timing uses host acquisition timestamps（時刻基準: PC 受信時刻。露光・USB 転送遅延は未補正）</p>
    </details>
  </section>;
}
