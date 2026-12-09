import { useEffect, useState } from "react";
import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import { Button } from "@/components/ui/button";
import type { ManagedCamera as Camera } from "@/lib/cameraConfig";

export type ImuStreamPoint = {
  t: number;
  ax: number | null;
  ay: number | null;
  az: number | null;
  gx: number | null;
  gy: number | null;
  gz: number | null;
  roll: number | null;
  pitch: number | null;
  yaw: number | null;
};

export type ImuStreamTelemetry = {
  samples: number;
  hz: number;
  jitter_ms: number | null;
  latest: ImuStreamPoint | null;
  series: ImuStreamPoint[];
};

export type EncoderTelemetry = {
  connected: boolean;
  timestamp_s?: number;
  count: number;
  physical_deg: number | null;
  robot_joint_deg: number | null;
};

export type WristCameraTelemetry = {
  connected: boolean;
  frames?: number;
  timestamp_s?: number;
};

export type MocopiTelemetry = {
  connected: boolean;
  frames?: number;
  stream_epoch?: number | null;
  last_timestamp_s?: number;
  bone_count?: number;
};

export type LiveMonitorStatus = {
  monitor_id: string;
  active: boolean;
  elapsed_s: number;
  error: string | null;
  head: {
    connected: boolean;
    frames: number;
    timestamp_s?: number;
    camera_moved?: boolean;
    detected_tags?: number[];
    sides?: Record<
      string,
      {
        valid: boolean;
        status: string;
        confidence: number;
        reprojection_rmse_px: number | null;
        visible_marker_ids?: number[];
        world_xyz_m: number[] | null;
      }
    >;
  };
  wrist_cameras: Record<string, WristCameraTelemetry>;
  encoders: Record<string, EncoderTelemetry>;
  imu_devices: Record<string, unknown>;
  imu_streams: Record<string, ImuStreamTelemetry>;
  mocopi: MocopiTelemetry;
  sensors: Record<string, { connected?: boolean; frames?: number; error?: string | null }>;
};

const ROOT = "/mocopi-recording/tracking";

export function MultiSensorTelemetryView({
  baseUrl,
  frameTick,
  headImgUrl,
  wristUrlForSide,
  wristCameras,
  encoders,
  imuStreams,
  imuDevices,
  mocopi,
  sensors,
  showHead = true,
}: {
  baseUrl: string;
  frameTick: number;
  headImgUrl?: string | null;
  wristUrlForSide: (side: "left" | "right") => string | null;
  wristCameras?: Record<string, WristCameraTelemetry>;
  encoders?: Record<string, EncoderTelemetry>;
  imuStreams?: Record<string, ImuStreamTelemetry>;
  imuDevices?: Record<string, unknown>;
  mocopi?: MocopiTelemetry;
  sensors?: Record<string, { connected?: boolean; frames?: number; error?: string | null }>;
  showHead?: boolean;
}) {
  const [imuChartMode, setImuChartMode] = useState<"gyro" | "accel" | "euler">("gyro");
  const sides: ("left" | "right")[] = ["left", "right"];

  const channels =
    imuChartMode === "gyro"
      ? [
          { key: "gx", name: "Gx (°/s)", color: "#38bdf8" },
          { key: "gy", name: "Gy (°/s)", color: "#34d399" },
          { key: "gz", name: "Gz (°/s)", color: "#f59e0b" },
        ]
      : imuChartMode === "accel"
        ? [
            { key: "ax", name: "Ax (m/s²)", color: "#f472b6" },
            { key: "ay", name: "Ay (m/s²)", color: "#60a5fa" },
            { key: "az", name: "Az (m/s²)", color: "#a78bfa" },
          ]
        : [
            { key: "roll", name: "Roll (°)", color: "#fb7185" },
            { key: "pitch", name: "Pitch (°)", color: "#4ade80" },
            { key: "yaw", name: "Yaw (°)", color: "#facc15" },
          ];

  return (
    <div className="space-y-3">
      {/* Cameras grid */}
      <div className={`grid gap-3 ${showHead ? "lg:grid-cols-3" : "sm:grid-cols-2"}`}>
        {showHead && (
          <div className="space-y-1 rounded border bg-background/60 p-2 text-xs">
            <div className="flex items-center justify-between font-medium">
              <span>Head Camera (AprilTag 検出重畳)</span>
              <span className="text-muted-foreground">
                {sensors?.head?.connected ? `${sensors.head.frames ?? 0} frames` : sensors?.head?.error ?? "待機中"}
              </span>
            </div>
            {headImgUrl ? (
              <img
                src={`${baseUrl}${headImgUrl}?t=${frameTick}`}
                alt="Live Head Camera AprilTag overlay"
                className="aspect-video w-full rounded border bg-black object-contain"
              />
            ) : (
              <div className="flex aspect-video items-center justify-center rounded border bg-black/50 text-muted-foreground">
                Head カメラ未受信
              </div>
            )}
          </div>
        )}
        {sides.map(side => {
          const url = wristUrlForSide(side);
          const info = wristCameras?.[side];
          const sensorErr = sensors?.[`wrist_${side}`]?.error;
          return (
            <div key={side} className="space-y-1 rounded border bg-background/60 p-2 text-xs">
              <div className="flex items-center justify-between font-medium">
                <span>{side === "left" ? "左 Wrist Camera" : "右 Wrist Camera"}</span>
                <span className="text-muted-foreground">
                  {info?.connected ? `${info.frames ?? 0} frames` : sensorErr ?? "未接続/未設定"}
                </span>
              </div>
              {url && info?.connected ? (
                <img
                  src={`${baseUrl}${url}?t=${frameTick}`}
                  alt={`${side} wrist live preview`}
                  className="aspect-video w-full rounded border bg-black object-contain"
                />
              ) : (
                <div className="flex aspect-video items-center justify-center rounded border bg-black/40 text-muted-foreground">
                  {sensorErr ?? "Wrist カメラ待機中 / 未割当"}
                </div>
              )}
            </div>
          );
        })}
      </div>

      {/* Encoders + Mocopi strip */}
      <div className="grid gap-3 sm:grid-cols-3">
        {sides.map(side => {
          const enc = encoders?.[side];
          const err = sensors?.[`gripper_${side}`]?.error;
          const deg = enc?.physical_deg ?? enc?.robot_joint_deg ?? null;
          const pct = deg != null ? Math.max(0, Math.min(100, (Math.abs(deg) / 60) * 100)) : 0;
          return (
            <div key={side} className="space-y-1.5 rounded border bg-background/60 p-2.5 text-xs">
              <div className="flex items-center justify-between font-medium">
                <span>{side === "left" ? "左 HumanGripper エンコーダ" : "右 HumanGripper エンコーダ"}</span>
                <span className={enc?.connected ? "text-emerald-400" : "text-muted-foreground"}>
                  {enc?.connected ? "受信中" : err ? "エラー" : "未接続"}
                </span>
              </div>
              {enc ? (
                <>
                  <div className="flex flex-wrap gap-3 tabular-nums">
                    <span>Count: <b>{enc.count}</b></span>
                    <span>開閉角: <b>{enc.physical_deg != null ? `${enc.physical_deg.toFixed(1)}°` : "未校正"}</b></span>
                    <span>Robot Jaw: <b>{enc.robot_joint_deg != null ? `${enc.robot_joint_deg.toFixed(1)}°` : "—"}</b></span>
                  </div>
                  <div className="h-2 w-full overflow-hidden rounded bg-muted">
                    <div className="h-full bg-sky-400 transition-all" style={{ width: `${pct}%` }} />
                  </div>
                </>
              ) : (
                <p className="text-muted-foreground">{err ?? "未設定 / サンプル待機中"}</p>
              )}
            </div>
          );
        })}
        <div className="space-y-1.5 rounded border bg-background/60 p-2.5 text-xs">
          <div className="flex items-center justify-between font-medium">
            <span>mocopi UDP</span>
            <span className={mocopi?.frames ? "text-emerald-400" : "text-muted-foreground"}>
              {mocopi?.frames ? "受信中" : mocopi?.connected ? "待機中" : "無効"}
            </span>
          </div>
          {mocopi?.connected ? (
            <div className="space-y-0.5 tabular-nums">
              <p>Frames: <b>{mocopi.frames ?? 0}</b> · Bones: <b>{mocopi.bone_count ?? "—"}</b></p>
              <p className="text-muted-foreground">Epoch: {mocopi.stream_epoch ?? "—"} · Last: {mocopi.last_timestamp_s ?? "—"} s</p>
            </div>
          ) : (
            <p className="text-muted-foreground">{sensors?.mocopi?.error ?? "mocopi UDP は選択されていません"}</p>
          )}
        </div>
      </div>

      {/* Live IMU Waveforms */}
      <div className="space-y-2 rounded border bg-background/60 p-2.5 text-xs">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <span className="font-medium">左右 WT901BLECL / 6軸 IMU ライブ波形・レート</span>
          <div className="flex gap-1">
            {(
              [
                ["gyro", "Gyro (°/s)"],
                ["accel", "Accel (m/s²)"],
                ["euler", "Euler (°)"],
              ] as const
            ).map(([mode, label]) => (
              <Button
                key={mode}
                type="button"
                size="sm"
                variant={imuChartMode === mode ? "default" : "outline"}
                onClick={() => setImuChartMode(mode)}
              >
                {label}
              </Button>
            ))}
          </div>
        </div>
        <div className="grid gap-3 md:grid-cols-2">
          {sides.map(side => {
            const stream = imuStreams?.[side];
            const devInfo = imuDevices?.[side] as { connected?: boolean; received?: number } | undefined;
            const series = stream?.series ?? [];
            return (
              <div key={side} className="space-y-1 rounded border p-2">
                <div className="flex flex-wrap items-center justify-between gap-1">
                  <b>{side === "left" ? "左 IMU" : "右 IMU"}</b>
                  <span className="tabular-nums text-muted-foreground">
                    {stream?.samples ?? 0} samples · {stream?.hz ?? 0} Hz
                    {stream?.jitter_ms != null ? ` · jitter ${stream.jitter_ms.toFixed(1)} ms` : ""}
                    {devInfo?.connected != null ? ` · BLE ${devInfo.connected ? "OK" : "OFF"}` : ""}
                  </span>
                </div>
                {series.length > 1 ? (
                  <div className="h-36 w-full">
                    <ResponsiveContainer width="100%" height="100%">
                      <LineChart data={series} margin={{ top: 4, right: 8, bottom: 2, left: -12 }}>
                        <CartesianGrid strokeDasharray="3 3" opacity={0.25} />
                        <XAxis dataKey="t" tick={{ fontSize: 10 }} />
                        <YAxis tick={{ fontSize: 10 }} />
                        <Tooltip />
                        <Legend wrapperStyle={{ fontSize: 10 }} />
                        {channels.map(ch => (
                          <Line
                            key={ch.key}
                            type="monotone"
                            dataKey={ch.key}
                            name={ch.name}
                            stroke={ch.color}
                            dot={false}
                            isAnimationActive={false}
                            strokeWidth={1.5}
                          />
                        ))}
                      </LineChart>
                    </ResponsiveContainer>
                  </div>
                ) : (
                  <div className="flex h-24 items-center justify-center text-muted-foreground">
                    {sensors?.imu?.error ?? "IMU 波形待機中 (未選択または未接続)"}
                  </div>
                )}
              </div>
            );
          })}
        </div>
      </div>
    </div>
  );
}

export default function LiveSensorMonitor({
  api,
  baseUrl,
  activeSides,
  cameraPayload,
  wristCameras,
  grippers,
  encoderCalibrationPath,
  intrinsicsPath,
  extrinsicsPath,
  boardPath,
  imuSourceType,
  imuHost,
  imuPort,
  imuSerialPort,
  mocopi,
  initialMonitorId,
  captureActive,
  onMonitorStateChange,
}: {
  api: <T,>(path: string, body?: unknown) => Promise<T>;
  baseUrl: string;
  activeSides: ("left" | "right")[];
  cameraPayload: Record<string, unknown>;
  wristCameras: Record<string, Camera>;
  grippers: Record<string, unknown>;
  encoderCalibrationPath: string | null;
  intrinsicsPath: string | null;
  extrinsicsPath: string | null;
  boardPath: string | null;
  imuSourceType: "none" | "udp" | "serial" | "wt901blecl";
  imuHost: string;
  imuPort: number;
  imuSerialPort: string;
  mocopi: { host: string; port: number; source_ip: string | null; reference_id: string } | null;
  initialMonitorId?: string | null;
  captureActive?: boolean;
  onMonitorStateChange?: (active: boolean) => void;
}) {
  const [monitor, setMonitor] = useState<LiveMonitorStatus | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const [includeHead, setIncludeHead] = useState(true);
  const [includeWrist, setIncludeWrist] = useState(true);
  const [includeEncoders, setIncludeEncoders] = useState(true);
  const [includeImu, setIncludeImu] = useState(imuSourceType !== "none");
  const [includeMocopi, setIncludeMocopi] = useState(false);
  const [frameTick, setFrameTick] = useState(0);

  useEffect(() => {
    setIncludeImu(imuSourceType !== "none");
  }, [imuSourceType]);

  useEffect(() => {
    if (!initialMonitorId || monitor?.monitor_id === initialMonitorId) return;
    void api<LiveMonitorStatus>(`${ROOT}/live-monitor/${initialMonitorId}`)
      .then(res => {
        setMonitor(res);
        onMonitorStateChange?.(res.active);
      })
      .catch(() => undefined);
  }, [api, initialMonitorId, monitor?.monitor_id, onMonitorStateChange]);

  useEffect(() => {
    if (!monitor?.active) return;
    const mid = monitor.monitor_id;
    const timer = window.setInterval(() => {
      void api<LiveMonitorStatus>(`${ROOT}/live-monitor/${mid}`)
        .then(next => {
          setMonitor(next);
          setFrameTick(t => t + 1);
          onMonitorStateChange?.(next.active);
        })
        .catch(e => setError((e as Error).message));
    }, 400);
    return () => window.clearInterval(timer);
  }, [api, monitor?.active, monitor?.monitor_id, onMonitorStateChange]);

  const startMonitor = async () => {
    setBusy(true);
    setError("");
    try {
      const selectedGrippers = includeEncoders
        ? Object.fromEntries(Object.entries(grippers).filter(([side]) => activeSides.includes(side as "left" | "right")))
        : {};
      const res = await api<LiveMonitorStatus>(`${ROOT}/live-monitor/start`, {
        active_sides: activeSides,
        camera: includeHead && String(cameraPayload.device ?? "").trim() ? cameraPayload : null,
        wrist_cameras: includeWrist ? wristCameras : {},
        grippers: selectedGrippers,
        encoder_calibration_path: encoderCalibrationPath,
        intrinsics_path: intrinsicsPath,
        extrinsics_path: extrinsicsPath,
        board_path: boardPath,
        imu_source_type: includeImu && imuSourceType !== "none" ? imuSourceType : "none",
        imu_host: imuHost,
        imu_port: imuPort,
        imu_serial_port: imuSerialPort || null,
        mocopi: includeMocopi && mocopi?.reference_id ? mocopi : null,
      });
      setMonitor(res);
      onMonitorStateChange?.(res.active);
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusy(false);
    }
  };

  const stopMonitor = async () => {
    if (!monitor?.monitor_id) return;
    setBusy(true);
    setError("");
    try {
      const res = await api<LiveMonitorStatus>(`${ROOT}/live-monitor/${monitor.monitor_id}/stop`, {});
      setMonitor(res);
      onMonitorStateChange?.(res.active);
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <section className="space-y-3 rounded-lg border bg-muted/20 p-3 text-sm" id="live-sensor-monitor">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h3 className="font-semibold">全センサー ライブモニター</h3>
          <p className="text-xs text-muted-foreground">
            収録前でも Head AprilTag・左右 Wrist カメラ・左右グリッパーエンコーダ・左右 WT901BLECL IMU 波形・mocopi を同時確認できます（収録開始前に停止してください）。
          </p>
        </div>
        <div className="flex flex-wrap items-center gap-2">
          {!monitor?.active ? (
            <Button
              type="button"
              size="sm"
              variant="outline"
              disabled={busy || Boolean(captureActive)}
              onClick={() => void startMonitor()}
            >
              全センサー ライブ表示を開始
            </Button>
          ) : (
            <Button type="button" size="sm" variant="destructive" disabled={busy} onClick={() => void stopMonitor()}>
              ライブ表示を停止
            </Button>
          )}
        </div>
      </div>

      <div className="flex flex-wrap gap-3 text-xs">
        <label className="flex items-center gap-1">
          <input type="checkbox" checked={includeHead} onChange={e => setIncludeHead(e.target.checked)} disabled={monitor?.active} />
          Head カメラ
        </label>
        <label className="flex items-center gap-1">
          <input type="checkbox" checked={includeWrist} onChange={e => setIncludeWrist(e.target.checked)} disabled={monitor?.active} />
          左右 Wrist カメラ
        </label>
        <label className="flex items-center gap-1">
          <input type="checkbox" checked={includeEncoders} onChange={e => setIncludeEncoders(e.target.checked)} disabled={monitor?.active} />
          左右エンコーダ
        </label>
        <label className="flex items-center gap-1">
          <input
            type="checkbox"
            checked={includeImu}
            onChange={e => setIncludeImu(e.target.checked)}
            disabled={monitor?.active || imuSourceType === "none"}
          />
          IMU ({imuSourceType})
        </label>
        <label className="flex items-center gap-1">
          <input
            type="checkbox"
            checked={includeMocopi}
            onChange={e => setIncludeMocopi(e.target.checked)}
            disabled={monitor?.active || !mocopi?.reference_id}
          />
          mocopi UDP
        </label>
      </div>

      {error && <p role="alert" className="text-xs text-destructive">{error}</p>}

      {monitor && (
        <div className="space-y-2">
          <div className="flex flex-wrap gap-3 text-xs text-muted-foreground">
            <span>状態: <b>{monitor.active ? "ライブ配信中" : "停止済み"}</b></span>
            <span>経過: {monitor.elapsed_s} s</span>
            <span>Head タグ: {(monitor.head.detected_tags ?? []).join(", ") || "なし"}</span>
            {monitor.head.camera_moved && <span className="text-destructive font-semibold">Head カメラ位置ズレ検知</span>}
          </div>
          {monitor.error && <p role="alert" className="text-xs text-destructive">{monitor.error}</p>}
          <MultiSensorTelemetryView
            baseUrl={baseUrl}
            frameTick={frameTick}
            headImgUrl={monitor.head.connected ? `${ROOT}/live-monitor/${monitor.monitor_id}/frame/head.jpg` : null}
            wristUrlForSide={side =>
              monitor.wrist_cameras[side]?.connected
                ? `${ROOT}/live-monitor/${monitor.monitor_id}/frame/wrist_${side}.jpg`
                : null
            }
            wristCameras={monitor.wrist_cameras}
            encoders={monitor.encoders}
            imuStreams={monitor.imu_streams}
            imuDevices={monitor.imu_devices}
            mocopi={monitor.mocopi}
            sensors={monitor.sensors}
            showHead={true}
          />
        </div>
      )}
    </section>
  );
}
