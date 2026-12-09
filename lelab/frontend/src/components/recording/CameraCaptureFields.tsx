import CameraRotationSelect from "@/components/control/CameraRotationSelect";
import { type CameraRequest, cameraRotation, cameraRotationError, rotatedDimensions } from "@/lib/cameraConfig";
import { NumberInput } from "@/components/ui/number-input";

export type CameraMode = { width: number; height: number; fourcc: string; fps: number[] };
type CaptureFields = Pick<CameraRequest, "width" | "height" | "fps" | "fourcc" | "rotation">;

export default function CameraCaptureFields({ camera, onChange, modes = [], allowAuto = false, showRotation = true }: {
  camera: CaptureFields;
  onChange: (value: Partial<CaptureFields>) => void;
  modes?: CameraMode[];
  allowAuto?: boolean;
  showRotation?: boolean;
}) {
  const rotationError = cameraRotationError(camera);
  const rotation = rotationError ? null : cameraRotation(camera.rotation);
  const output = rotation === null ? null : rotatedDimensions(camera.width, camera.height, rotation);
  const codes = [...new Set([
    ...(modes.length ? modes.map(mode => mode.fourcc) : ["MJPG", "YUYV", "I420", "NV12", "H264", "MP4V"]),
    ...(camera.fourcc ? [camera.fourcc] : []),
  ])];
  const input = "w-full rounded border border-border bg-background px-2 py-1 text-sm text-foreground";
  return <div className="space-y-2">
    {modes.length > 0 && <label className="grid gap-1 text-xs">Supported capture modes（対応解像度・FPS一覧）
      <select className={input} value="" onChange={event => {
        const [index, fps] = event.target.value.split(":").map(Number);
        if (!event.target.value || !modes[index]) return;
        const mode = modes[index];
        onChange({ width: mode.width, height: mode.height, fourcc: mode.fourcc, fps });
      }}>
        <option value="">Choose a mode（プリセットを選択）</option>
        {modes.flatMap((mode, index) => mode.fps.map(fps =>
          <option key={index + ":" + fps} value={index + ":" + fps} disabled={!Number.isInteger(fps)}>
            {mode.width}×{mode.height} · {fps} FPS · {mode.fourcc}
          </option>
        ))}
      </select>
    </label>}
    <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
      {(["width", "height", "fps"] as const).map(key => <label key={key} className="grid gap-1 text-xs">
        {key === "fps" ? "FPS（フレームレート）" : key === "width" ? "Width（横幅 px）" : "Height（高さ px）"}
        <NumberInput className={input} value={camera[key] ?? 30} min={key === "fps" ? "1" : "16"}
          max={key === "fps" ? "60" : key === "width" ? "4096" : "2160"}
          onChange={value => { if (value !== undefined) onChange({ [key]: value }); }} />
      </label>)}
      <label className="grid gap-1 text-xs">FOURCC（映像圧縮形式）
        <select className={input} value={camera.fourcc ?? ""} onChange={e => onChange({ fourcc: e.target.value || undefined })}>
          {allowAuto && <option value="">Auto（自動）</option>}
          {codes.map(code => <option key={code} value={code}>{code}</option>)}
        </select>
      </label>
    </div>
    {showRotation && <CameraRotationSelect rotation={rotation} onChange={value => onChange({ rotation: value })} />}
    {rotationError && <p role="alert" className="text-xs text-red-400">{rotationError}</p>}
    {output && <p className="text-xs text-muted-foreground">Saved image（保存解像度） {output.width}×{output.height}</p>}
  </div>;
}
