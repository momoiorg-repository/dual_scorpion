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
const labels = { head: "Head camera", wrist_left: "Left wrist camera", wrist_right: "Right wrist camera" };

const input = "min-w-0 rounded-md border border-border bg-background px-2.5 py-1.5 text-sm";
const ms = (n?: number) => n == null ? "—" : (n * 1000).toFixed(1) + " ms";
export function CameraQuality({ role, quality }: { role: string; quality: CameraMetrics }) {
  return <div className="space-y-1 rounded border p-2 text-xs">
    <p className="font-medium">{labels[role as ManagedCameraRole] ?? role} · {quality.status ?? (quality.passes ? "passed" : "check")}</p>
    {quality.error ? <p role="alert" className="text-red-500">{quality.error}</p> : <>
      <p>{quality.actual_fps?.toFixed(2) ?? "—"} / {quality.requested_fps ?? "—"} FPS · gap {ms(quality.max_interval_s)}</p>
      {quality.actual_native_width && <p>Native {quality.actual_native_width}×{quality.actual_native_height}</p>}
      {quality.width && <p>Saved {quality.width}×{quality.height} · {quality.actual_fourcc ?? quality.fourcc ?? "—"}</p>}
      <p>Producer skips {quality.producer_skipped_frames ?? "—"} · estimated gap frames {quality.estimated_gap_frames ?? "—"} · repeated content samples {quality.sampled_content_repeats ?? "—"}</p>
      <p>Read P95 {ms(quality.read_latency_s?.p95)} · JPEG P95 {ms(quality.encoding_latency_s?.p95)}</p>
      {quality.absolute_offset_s && <p>Sync P95 {ms(quality.absolute_offset_s.p95)} · max {ms(quality.absolute_offset_s.max)} · reuse {((quality.duplicate_rate ?? 0) * 100).toFixed(1)}%</p>}
      {quality.writer && <p>Queue {quality.writer.queue_size}/{quality.writer.queue_capacity} · peak {quality.writer.max_queue_size} ({(quality.writer.max_queue_bytes / 1048576).toFixed(1)} MiB)</p>}
      {quality.check_bandwidth && <p className="text-amber-600">Low FPS with concurrent capture. Check USB bandwidth and compare with the individual test.</p>}
      {quality.passes === false && <p className="text-red-500">Camera quality check failed</p>}
    </>}
  </div>;
}

function matchDevice(device: string | number, catalog: Device[]) {
  return catalog.find(item => String(device) === String(item.index) || device === item.node || item.aliases.includes(String(device)));
}

function cameraBinding(camera?: Device) {
  return {
    physical_id: camera?.physical_id,
    hardware_id: camera?.hardware_id,
  };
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
  const busy = job?.status === "running";
  const settingsKey = JSON.stringify({ cameras, fps, fake });
  const matchesSettings = testedConfig === settingsKey;
  const discover = useCallback(async (overwrite = false) => {
    try {
      const result = await api<Catalog>("/mocopi-recording/cameras/devices");
      setCatalog(result);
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

  const preview = matchesSettings ? job?.result ?? job?.preview : undefined;
  return <section className="space-y-4">
    <div className="flex flex-wrap gap-2">
      <Button size="sm" type="button" variant="outline" disabled={busy} onClick={() => void discover()}>Refresh camera devices</Button>
      <Button size="sm" type="button" variant="outline" disabled={busy} onClick={() => void discover(true)}>Use tracking defaults</Button>
      <label className="text-sm">Test seconds <input className={input + " w-20"} type="number" min={5} max={30}
        value={seconds} disabled={busy} onChange={e => setSeconds(Number(e.target.value))} /></label>
      <Button size="sm" type="button" onClick={() => void test()} disabled={busy}>Test enabled cameras together</Button>
    </div>
    {testedConfig && !matchesSettings && <p className="text-xs text-muted-foreground">Camera settings changed. Run the test again for the current configuration.</p>}
    {busy && <p role="status" className="text-sm">Testing {fake ? "fake" : "physical"} cameras…</p>}
    {(error || job?.error) && <p role="alert" className="text-sm text-red-500">{error || job?.error}</p>}
    {roles.map(role => {
      const camera = cameras[role];
      const device = matchDevice(camera.device, catalog.devices);
      const changedDevice = !fake && device && (
        (camera.physical_id && camera.physical_id !== device.physical_id) ||
        (camera.hardware_id && camera.hardware_id !== device.hardware_id)
      );
      const pathList = "physical-cameras-" + role;
      return <div key={role} className="space-y-2 rounded-md border p-3">
        <label className="flex gap-2 text-sm font-medium">
          <input type="checkbox" checked={camera.enabled} disabled={busy} onChange={e => change(role, { ...camera, enabled: e.target.checked })} />
          {labels[role]}
        </label>
        {camera.enabled && <>
          <label className="grid gap-1 text-xs">Device path
            <input className={input} list={pathList} disabled={busy} value={camera.device}
              onChange={e => {
                const path = e.target.value;
                const selected = matchDevice(path, catalog.devices);
                change(role, { ...camera, device: path, ...cameraBinding(selected) });
              }} />
          </label>
          <datalist id={pathList}>{catalog.devices.filter(item => item.capture).flatMap(item =>
            [...new Set([item.device, ...item.aliases, item.node])].map(path => <option key={path} value={path}>{item.name}</option>)
          )}</datalist>
          {device && <p className={device.capture ? "text-xs text-muted-foreground" : "text-xs text-red-500"}>
            {device.name} · {device.node}{!device.capture && " · metadata endpoint"}
          </p>}
          {changedDevice && <p role="alert" className="text-xs text-red-500">The saved path now points to a different camera. Select it again after checking the device.</p>}
          <label className="grid gap-1 text-xs">Camera name
            <input className={input} disabled={busy} value={camera.name} onChange={e => change(role, { ...camera, name: e.target.value })} />
          </label>
          <fieldset disabled={busy}>
            <CameraCaptureFields camera={camera} modes={device?.modes} onChange={next => change(role, { ...camera, ...next, fps: next.fps ?? camera.fps, fourcc: next.fourcc ?? camera.fourcc })} />
          </fieldset>
          <Button type="button" size="sm" variant="outline" disabled={busy} onClick={() => void test(role)}>Test {labels[role].toLowerCase()}</Button>
        </>}
        {preview?.images[role] && <img className="max-h-52 rounded object-contain" alt={labels[role] + " test preview"} src={"data:image/jpeg;base64," + preview.images[role]} />}
        {preview?.cameras[role] && <CameraQuality role={role} quality={preview.cameras[role]!} />}
      </div>;
    })}
    <p className="text-xs text-muted-foreground">Timing uses host acquisition timestamps. Exposure and transport delay are unmeasured.</p>
  </section>;
}
