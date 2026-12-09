import { useState } from "react";
import { Button } from "@/components/ui/button";
import type { StudioApi } from "./OpticalCalibrationControls";

type Capture = {
  accepted: boolean;
  captured: number;
  preview_url: string;
  reason: "board_not_found" | "too_few_corners" | "similar_view" | null;
  ready_to_finish: boolean;
};

type Intrinsics = { path: string; reprojection_error_px: number; image_size_wh: number[] };

const endpoint = "/mocopi-recording/tracking/calibration/intrinsics";
const views = [
  { title: "中央", hint: "用紙の模様をカメラに向け、画面の中央にかざします。", x: 50, y: 50, angle: 0 },
  { title: "左", hint: "用紙全体が映る範囲で左端にずらし、右の辺を 20° ほど奥へ大きく傾けます。", x: 24, y: 50, angle: -18 },
  { title: "右", hint: "右端にずらし、左の辺を 20° ほど奥へ大きく傾けます。", x: 76, y: 50, angle: 18 },
  { title: "上", hint: "上端にずらし、用紙の上の辺を 20° ほど奥へ大きく傾けます。", x: 50, y: 26, angle: -20 },
  { title: "下", hint: "下端にずらし、用紙の下の辺を 20° ほど奥へ大きく傾けます。", x: 50, y: 74, angle: 20 },
  { title: "別の距離と角度", hint: "カメラに近づけ（または遠ざけ）、25° 以上斜めに大きく傾けて見せます。", x: 54, y: 47, angle: -26 },
];

const retryMessages = {
  board_not_found: "用紙が見つかりませんでした。模様の面をカメラに向け、用紙全体を映してください。",
  too_few_corners: "読み取れた部分が小さすぎます。用紙全体を映したまま、少し近づけてください。",
  similar_view: "前の写真と位置や角度が近すぎます。図を目安に用紙を移動し、少し傾けてください。",
};

export default function CharucoCalibrationGuide({ api, baseUrl, camera, onSaved, disabled = false }: {
  api: StudioApi;
  baseUrl: string;
  camera: { device: string | number; name: string; width: number; height: number; fps: number };
  onSaved: (result: Intrinsics) => void;
  disabled?: boolean;
}) {
  const [session, setSession] = useState("");
  const [capture, setCapture] = useState<Capture | null>(null);
  const [result, setResult] = useState<Intrinsics | null>(null);
  const [pending, setPending] = useState<"opening" | "capturing" | "saving" | "retaking" | null>(null);
  const [error, setError] = useState("");
  const captured = capture?.captured ?? 0;
  const view = views[Math.min(captured, views.length - 1)];
  const missingCamera = String(camera.device ?? "").trim() === "";

  async function start() {
    setPending("opening");
    setError("");
    setCapture(null);
    setResult(null);
    setSession("");
    try {
      const started = await api<{ session_id: string }>(endpoint + "/start", { camera, guided: true });
      setSession(started.session_id);
      setCapture(await api<Capture>(endpoint + "/" + started.session_id + "/capture", { camera, preview_only: true }));
    } catch (err) {
      setError((err as Error).message);
    } finally {
      setPending(null);
    }
  }

  async function takePhoto() {
    setPending("capturing");
    setError("");
    let saving = false;
    try {
      const url = endpoint + "/" + session;
      const photo = await api<Capture>(url + "/capture", { camera });
      setCapture(photo);
      if (photo.accepted && photo.ready_to_finish) {
        saving = true;
        setPending("saving");
        const saved = await api<Intrinsics>(url + "/finish", { max_reprojection_error_px: 1 });
        setResult(saved);
        onSaved(saved);
      }
    } catch (err) {
      const message = (err as Error).message;
      setError(saving ? "用紙を平らにし、角度と距離を変えてもう1枚撮ってください。 " + message : message);
    } finally {
      setPending(null);
    }
  }

  async function retakeLast() {
    setPending("retaking");
    setError("");
    try {
      const remaining = await api<{ captured: number }>(endpoint + "/" + session + "/retake-last", {});
      setCapture({ captured: remaining.captured, accepted: false, reason: null, ready_to_finish: false, preview_url: "" });
      setResult(null);
    } catch (err) {
      setError((err as Error).message);
    } finally {
      setPending(null);
    }
  }

  const retakeButton = <Button type="button" variant="outline" disabled={disabled || pending !== null || captured === 0}
    onClick={() => void retakeLast()}>{pending === "retaking" ? "写真を戻しています…" : "直前の1枚を撮り直す"}</Button>;
  const restartButton = <Button type="button" variant="outline" disabled={disabled || missingCamera || pending !== null}
    onClick={() => void start()}>はじめから撮り直す</Button>;

  return <section id="charuco-calibration" aria-labelledby="charuco-title"
    className="scroll-mt-6 space-y-4 rounded-xl border border-primary/40 bg-card p-4 sm:p-5">
    <div className="space-y-1">
      <h3 id="charuco-title" className="text-lg font-semibold">印刷した ChArUco 用紙で Head カメラを校正</h3>
      <p className="text-sm text-muted-foreground">7×5 の印刷用紙を平らな台紙に載せて手で持ちます。机とグリッパーに貼ったタグはそのままにします。</p>
      {!session && <p className="text-sm text-muted-foreground">図に合わせて撮影し、使える写真が6枚以上そろうと校正を自動で保存します。</p>}
      {!missingCamera && <p className="text-xs text-muted-foreground">{camera.name} · {camera.width}×{camera.height} · {camera.fps} FPS</p>}
    </div>

    {missingCamera && <p className="text-sm" role="status">先に「Physical cameras」で固定カメラを Head に割り当ててください。</p>}
    {error && <p className="rounded-md border border-destructive/50 p-3 text-sm text-destructive" role="alert">{error}</p>}

    {!session && <Button type="button" disabled={missingCamera || disabled || pending !== null} onClick={() => void start()}>
      {pending === "opening" ? "カメラを確認中…" : "撮影ガイドを始める"}
    </Button>}

    {session && !result && <>
      <div className="space-y-2" aria-live="polite">
        <div className="flex flex-wrap items-center justify-between gap-2 text-sm">
          <strong>{captured < views.length ? "次に写す位置 " + view.title : "追加撮影"}</strong>
          <span>{captured} / {views.length} 枚採用</span>
        </div>
        <progress aria-label="採用した写真の枚数" value={Math.min(captured, views.length)} max={views.length}
          className="h-2 w-full accent-primary" />
        <p className="text-sm">{captured < views.length ? view.hint :
          "まだ撮っていない端に移し、向きや距離を変えてもう1枚撮ってください。"}</p>
        {capture?.reason && <p role="status" className="text-sm text-amber-500">{retryMessages[capture.reason]}</p>}
      </div>

      <div className="grid gap-3 sm:grid-cols-2">
        <figure className="min-w-0 space-y-1">
          <div aria-hidden="true" className="relative aspect-video overflow-hidden rounded-md border bg-muted/40">
            <div className="absolute inset-x-[10%] top-1/2 border-t border-dashed border-muted-foreground/40" />
            <div className="absolute inset-y-[10%] left-1/2 border-l border-dashed border-muted-foreground/40" />
            <div className="absolute aspect-[7/5] w-[28%] rounded-sm border-2 border-primary bg-white shadow-sm"
              style={{
                left: view.x + "%", top: view.y + "%",
                transform: "translate(-50%, -50%) rotate(" + view.angle + "deg)",
                backgroundImage: "conic-gradient(#334155 25%, white 0 50%, #334155 0 75%, white 0)",
                backgroundSize: "28.57% 40%",
              }} />
          </div>
          <figcaption className="text-xs text-muted-foreground">カメラ映像の中の用紙の位置（目安）</figcaption>
        </figure>
        {capture?.preview_url && <figure className="min-w-0 space-y-1">
          <img src={baseUrl + capture.preview_url} alt="Head カメラで最後に撮影した画像"
            className="aspect-video w-full rounded-md border bg-black object-contain" />
          <figcaption className="text-xs text-muted-foreground">最後に撮影した画像</figcaption>
        </figure>}
      </div>

      <div className="flex flex-wrap items-center gap-2">
        <Button type="button" disabled={disabled || missingCamera || pending !== null} onClick={() => void takePhoto()}>
          {pending === "saving" ? "校正を計算・保存中…" : pending === "capturing" ? "撮影中…" : "この位置で撮影"}
        </Button>
        {retakeButton}
        {restartButton}
      </div>
    </>}

    {result && <div className="space-y-2 rounded-lg border border-emerald-600/40 bg-emerald-500/10 p-3 text-sm" role="status">
      <p className="font-semibold">Head カメラの内部校正を保存しました</p>
      <p>{result.image_size_wh.join("×")} · 再投影誤差 {result.reprojection_error_px.toFixed(2)} px</p>
      <p>用紙をカメラの視野から外し、貼ってある机タグを映します。</p>
      <div className="flex flex-wrap gap-2">
        <Button asChild variant="outline"><a href="#tracking-table-extrinsics">次は机タグを校正</a></Button>
        {retakeButton}
        {restartButton}
      </div>
    </div>}
  </section>;
}
