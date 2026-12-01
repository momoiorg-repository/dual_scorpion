import { useEffect, useState } from "react";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent, DialogDescription, DialogHeader, DialogTitle } from "@/components/ui/dialog";

type Side = "left" | "right";
type Take = "fit" | "validation";
type Api = <T,>(path: string, body?: unknown) => Promise<T>;
type RawStatus = {
  id: string;
  recording_active: boolean;
  current_phase: string;
  remaining_s: number | null;
  error: string | null;
  episodes: { raw: string; status: string; reason?: string }[];
};
type PivotReport = {
  offset_mm: number[];
  validation: { pivot: { fixed_point_error_m: { p95: number; max: number } } };
};
type Job = { status: string; result?: unknown; error?: string };

const root = "/mocopi-recording";
const takeSeconds = 25;
const steps = ["支点を確認", "推定用を撮る", "検証用を撮る", "結果を確認"];
const motions = [
  { title: "赤い角を印に合わせる", detail: "グリッパーを閉じ、角が机の縁から滑らない位置を探します。" },
  { title: "持ち手を左右に傾ける", detail: "机の縁に沿う方向に、中央から左・右へゆっくり往復します。" },
  { title: "持ち手を前後に傾ける", detail: "机に近づける方向と離す方向へ、ゆっくり往復します。" },
  { title: "持ち手を斜めに傾ける", detail: "左右と前後を組み合わせます。赤い角を同じ印に保ちます。" },
];

function PivotSketch({ cue }: { cue: number }) {
  return (
    <div role="img" aria-label="机を横から見た模式図。赤い角が机の上面の縁にあり、持ち手は机の外の空間にあります。"
      className="relative mx-auto h-44 max-w-lg overflow-hidden rounded-xl border border-border bg-muted/40">
      <span className="absolute bottom-3 left-3 text-xs text-muted-foreground">机の外側 · 横から見た模式図</span>
      <div className="absolute bottom-0 left-[56%] right-0 top-[68%] border-l-2 border-t-2 border-slate-400 bg-slate-500/25">
        <span className="absolute inset-x-1 top-2 text-center text-xs text-foreground">机</span>
      </div>
      <div className="absolute left-[56%] top-[68%] h-4 w-[31%] origin-left rounded-full bg-emerald-600 motion-safe:transition-transform"
        style={{ transform: `translateY(-50%) rotate(${[-126, -126, -140, -133][cue]}deg)` }} />
      <span className="absolute left-[19%] top-[23%] text-xs text-foreground">持ち手</span>
      {cue > 0 && <span aria-hidden="true" className="absolute left-[12%] top-[37%] text-lg text-emerald-500">{["", "↔", "↕", "↖↘"][cue]}</span>}
      <span className="absolute left-[56%] top-[68%] size-4 -translate-x-1/2 -translate-y-1/2 rounded-full border-2 border-white bg-red-600" />
      <span className="absolute left-[59%] top-[48%] text-xs font-medium text-red-500">テープ印に固定</span>
    </div>
  );
}

export default function TablePivotWizard({
  open, setOpen, initialSide, initialReference, api, baseUrl, status, blocked, captureError, capture,
  stop, continueCalibration,
}: {
  open: boolean; setOpen: (open: boolean) => void; initialSide: Side; initialReference: string; api: Api;
  baseUrl: string; status: RawStatus | null; blocked: boolean; captureError: string;
  capture: (options: { task: string; referenceId: string; seconds: number }) => Promise<RawStatus | undefined>;
  stop: () => void;
  continueCalibration: (side: Side, reference: string, fit: string, validation: string) => void;
}) {
  const [step, setStep] = useState(0);
  const [side, setSide] = useState<Side | null>(null);
  const arm = side ?? initialSide;
  const [reference, setReference] = useState<string | null>(null);
  const [suggestedReference] = useState(() => "hg-table-" + Date.now().toString(36));
  const referenceId = reference ?? (initialReference || suggestedReference);
  const [guideId, setGuideId] = useState("");
  const [matched, setMatched] = useState(false);
  const [raw, setRaw] = useState<Partial<Record<Take, string>>>({});
  const [recording, setRecording] = useState<{ id: string; take: Take } | null>(null);
  const [job, setJob] = useState<{ id: string; kind: "cad" | "pivot" } | null>(null);
  const [result, setResult] = useState<{ id: string; report: PivotReport } | null>(null);
  const [pending, setPending] = useState(false);
  const [error, setError] = useState("");
  const [demo, setDemo] = useState(0);
  const active = Boolean(pending || recording || job);
  const locked = active || blocked;
  const currentRecording = recording && status?.id === recording.id ? status : null;
  const elapsed = takeSeconds - (currentRecording?.remaining_s ?? takeSeconds);
  const cue = currentRecording?.current_phase === "recording"
    ? elapsed < 3 ? 0 : elapsed < 11 ? 1 : elapsed < 19 ? 2 : 3
    : demo;

  useEffect(() => {
    if (!recording || !currentRecording || currentRecording.recording_active) return;
    const accepted = currentRecording.episodes.find(take => take.status === "accepted");
    if (accepted) {
      setRaw(old => ({ ...old, [recording.take]: accepted.raw }));
      setStep(recording.take === "fit" && !raw.validation ? 2 : 3);
    } else {
      setError(currentRecording.error || currentRecording.episodes.at(-1)?.reason || "収録を保存できませんでした。");
    }
    setRecording(null);
  }, [currentRecording, raw.validation, recording]);

  useEffect(() => {
    if (!job) return;
    const { id, kind } = job;
    let disposed = false;
    let timeout: number;
    async function poll() {
      try {
        const value = await api<Job>(root + "/jobs/" + id);
        if (disposed) return;
        if (value.status === "running") {
          timeout = window.setTimeout(poll, 500);
          return;
        }
        if (value.status === "completed") {
          if (kind === "cad") {
            setGuideId(id);
          } else {
            setResult({ id, report: value.result as PivotReport });
          }
        } else {
          setError(value.error || "校正処理が失敗しました。");
        }
      } catch (err) {
        if (disposed) return;
        setError((err as Error).message);
      }
      setJob(null);
    }
    void poll();
    return () => { disposed = true; window.clearTimeout(timeout); };
  }, [api, job]);

  async function run(kind: "cad" | "pivot") {
    setPending(true);
    setError("");
    try {
      const response = await api<{ id: string }>(root + "/calibration-jobs", {
        command: kind, side: arm, ...(kind === "pivot" ? { fit: raw.fit, validation: raw.validation } : {}),
      });
      setJob({ id: response.id, kind });
    } catch (err) { setError((err as Error).message); }
    finally { setPending(false); }
  }

  async function record(take: Take) {
    setPending(true);
    setError("");
    setResult(null);
    try {
      const value = await capture({
        referenceId: referenceId.trim(), seconds: takeSeconds,
        task: `Table pivot ${arm} ${take}`,
      });
      if (value) setRecording({ id: value.id, take });
    } catch (err) { setError((err as Error).message); }
    finally { setPending(false); }
  }

  function retry(take: Take) {
    setRaw(old => ({ ...old, [take]: undefined }));
    setResult(null);
    setError("");
    setStep(take === "fit" ? 1 : 2);
  }

  const guideImage = baseUrl + root + "/jobs/" + guideId + "/files/cad/" + arm + "-contact.png";
  return (
    <Dialog open={open} onOpenChange={setOpen}>
      <DialogContent className="max-h-[92vh] max-w-[min(96vw,62rem)] gap-4 overflow-y-auto">
        <DialogHeader className="pr-6">
          <DialogTitle>HumanGripper 机上校正ガイド</DialogTitle>
          <DialogDescription>机に触れる角を確認し、25秒のテイクを2本撮ります。</DialogDescription>
        </DialogHeader>
        <ol className="grid grid-cols-2 gap-2 sm:grid-cols-4" aria-label="校正の進み具合">
          {steps.map((label, index) => (
            <li key={label} aria-current={index === step ? "step" : undefined}
              className={`rounded-md border px-2 py-2 text-xs ${index === step ? "border-primary bg-primary/10 font-medium" : "text-muted-foreground"}`}>
              {index + 1}. {label}
            </li>
          ))}
        </ol>
        {(error || captureError) && <p role="alert" className="rounded-md border border-red-500/50 p-2 text-sm text-red-500">{error || captureError}</p>}

        {step === 0 && <div className="space-y-3">
          <div className="flex flex-wrap items-end gap-3">
            <label className="grid gap-1 text-sm">校正する手
              <select className="rounded border border-border bg-background px-2 py-1.5" value={arm} disabled={locked}
                onChange={event => { setSide(event.target.value as Side); setMatched(false); setGuideId(""); setError(""); }}>
                <option value="right">右</option><option value="left">左</option>
              </select>
            </label>
            <label className="grid min-w-0 flex-1 gap-1 text-sm">今回の校正名（自動入力）
              <input className="rounded border border-border bg-background px-2 py-1.5" value={referenceId}
                disabled={locked} onChange={event => setReference(event.target.value)} />
            </label>
            <Button variant="outline" disabled={locked} onClick={() => void run("cad")}>CADの赤い角を表示</Button>
          </div>
          <PivotSketch cue={0} />
          <p className="text-sm">赤い角を、机の上面が終わるところのテープ印に当てます。持ち手を机の外へ出すと、傾けても本体が机に当たりにくくなります。</p>
          <p className="text-sm text-muted-foreground">同じ角が触れ続けるなら、垂直に近い姿勢から始められます。CAD図は傾けた姿勢の例です。</p>
          {guideId && <figure className="space-y-1">
            <a href={guideImage} target="_blank" rel="noreferrer"><img className="w-full rounded border bg-white" src={guideImage}
              alt="With Cameraモデルの固定指の赤い角と、机の縁での傾け方" /></a>
            <figcaption className="text-xs text-muted-foreground">画像をクリックすると拡大できます。</figcaption>
          </figure>}
          <label className="flex items-center gap-2 text-sm"><input type="checkbox" checked={matched} disabled={!guideId || locked}
            onChange={event => setMatched(event.target.checked)} />現物の固定指で赤い角に当たる場所を確認した</label>
          {job?.kind === "cad" && <p role="status" className="text-sm">CAD図を生成中…</p>}
          <Button disabled={locked || !matched || !referenceId.trim()} onClick={() => { setReference(referenceId.trim()); setSide(arm); setStep(1); }}>収録へ進む</Button>
        </div>}

        {(step === 1 || step === 2) && <div className="space-y-3">
          <h3 className="font-medium">{step === 1 ? "1本目 · 推定用" : "2本目 · 独立検証用"}</h3>
          <p className="text-sm">固定指の角をテープ印に置き、持ち手だけを小さく往復させます。機器の装着と握り方を保ち、MocopiアプリのSENDを確認してください。</p>
          {step === 2 && <p className="text-sm text-muted-foreground">1本目と同じ印に角を置き直して撮ります。テイクの間もMocopiをリセットせず、握り方を保ってください。</p>}
          <PivotSketch cue={cue} />
          <div className="flex flex-wrap gap-2">{motions.map((motion, index) => (
            <Button key={motion.title} type="button" size="sm" variant={cue === index ? "secondary" : "outline"}
              disabled={Boolean(recording)} onClick={() => setDemo(index)}>{["固定", "左右", "前後", "斜め"][index]}</Button>
          ))}</div>
          <div aria-live="polite" className="rounded-md border border-primary/40 bg-primary/5 p-3 text-sm">
            <strong>{motions[cue].title}</strong><p>{motions[cue].detail}</p>
          </div>
          {currentRecording && <p role="status" className="text-sm">
            {currentRecording.current_phase === "preparing" ? "Mocopiと有効なカメラの受信待ち…" :
              currentRecording.current_phase === "countdown" ? `まもなく開始 · ${Math.ceil(currentRecording.remaining_s ?? 0)} 秒` :
              currentRecording.current_phase === "recording" ? `収録中 · 残り ${Math.ceil(currentRecording.remaining_s ?? 0)} 秒` : "保存中…"}
          </p>}
          <div className="flex flex-wrap gap-2">
            <Button disabled={locked} onClick={() => void record(step === 1 ? "fit" : "validation")}>{step === 1 ? "1本目" : "2本目"}を25秒収録</Button>
            {recording && <Button variant="outline" onClick={stop}>収録を止める</Button>}
            {guideId && <a className="self-center px-2 text-sm underline" href={guideImage} target="_blank" rel="noreferrer">CAD図を開く</a>}
          </div>
        </div>}

        {step === 3 && <div className="space-y-3">
          <p className="text-sm">推定と独立検証のテイクを取り込みました。手首から赤い角までの距離が、2本で同じように求まるか確認します。</p>
          {result && raw.fit && raw.validation ? <>
            <div role="status" className="space-y-1 rounded-md border border-emerald-600/50 p-3 text-sm">
              <p className="font-medium">接触点 Pivot 合格</p>
              <p>検証 P95 {(result.report.validation.pivot.fixed_point_error_m.p95 * 1000).toFixed(1)} mm · 最大 {(result.report.validation.pivot.fixed_point_error_m.max * 1000).toFixed(1)} mm</p>
              <p>手首から赤い角までの補正 XYZ ({result.report.offset_mm.map(value => value.toFixed(1)).join(", ")}) mm</p>
            </div>
            <a className="text-sm underline" target="_blank" rel="noreferrer"
              href={baseUrl + root + "/jobs/" + result.id + "/files/pivot/pivot.png"}>検証グラフを開く</a>
            <p className="text-sm text-muted-foreground">次は机の基準点とグリッパーの向きを測り、収録用の校正を作ります。</p>
            <div><Button disabled={locked} onClick={() => {
              if (!raw.fit || !raw.validation) return;
              continueCalibration(arm, referenceId, raw.fit, raw.validation);
              setOpen(false);
            }}>次へ · 机の位置と向きを合わせる</Button></div>
          </> : <Button disabled={locked || !raw.fit || !raw.validation} onClick={() => void run("pivot")}>
            {job?.kind === "pivot" ? "接触点を検証中…" : "2本を比較して判定"}
          </Button>}
          {error && <p className="text-sm">赤い角がずれていたら撮り直します。回転軸が不足したときは、前後・斜めにも傾けてください。</p>}
          <div className="flex flex-wrap gap-2">
            <Button variant="outline" size="sm" disabled={locked} onClick={() => retry("fit")}>1本目を撮り直す</Button>
            <Button variant="outline" size="sm" disabled={locked} onClick={() => retry("validation")}>2本目を撮り直す</Button>
            <Button variant="ghost" size="sm" disabled={locked} onClick={() => {
              setStep(0); setRaw({}); setMatched(false); setResult(null); setError(""); setReference(null);
            }}>最初から</Button>
          </div>
        </div>}
      </DialogContent>
    </Dialog>
  );
}
