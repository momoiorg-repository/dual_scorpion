import { useEffect, useState } from "react";
import { Button } from "@/components/ui/button";
import PivotLiveChart, { type PivotProgress } from "./PivotLiveChart";
import StationaryCalibrationPanel, {
  type AppliedStationaryCalibration,
  type DeskCalibrationMode,
  type PivotPairInfo,
  type StationaryTrackingDefaults,
} from "./StationaryCalibrationPanel";
import { Dialog, DialogContent, DialogDescription, DialogHeader, DialogTitle } from "@/components/ui/dialog";

type Side = "left" | "right";
type Take = "fit" | "validation";
type PivotProfile = "strict" | "mocopi";
type Api = <T,>(path: string, body?: unknown) => Promise<T>;
type RawStatus = {
  id: string;
  recording_active: boolean;
  current_phase: string;
  remaining_s: number | null;
  error: string | null;
  preview?: { pivot?: PivotProgress };
  episodes: { raw: string; status: string; reason?: string }[];
};
type PivotReport = {
  offset_mm: number[];
  pivot_mode?: PivotProfile;
  repeatability_m?: number;
  validation: {
    pivot: {
      dispersion_m?: { p95: number; max: number };
      fixed_point_error_m: { p95: number; max: number };
    };
  };
};
type Job = { status: string; result?: unknown; error?: string };

const root = "/mocopi-recording";
const takeSeconds = 25;
const steps = ["支点を確認", "推定用を撮る", "検証用を撮る", "結果を確認"];
const motions = [
  { title: "固定指の先端を同じ印に当てる", detail: "グリッパーを閉じ、固定指（動かない側の指）の先端を机の目印に当てて静止します。" },
  { title: "持ち手を左右に傾ける", detail: "中央 → 左 → 中央 → 右 → 中央。先端を同じ印に保ったまま、片側10〜12°を目安にゆっくり傾けます。" },
  { title: "持ち手を前後に傾ける", detail: "中央 → 奥 → 中央 → 手前 → 中央。先端が滑らないように同じ印に保ちます。" },
  { title: "持ち手を斜めに傾ける", detail: "左斜めと右斜めへ順に傾け、そのつど中央に戻します。頭と胴体はなるべく動かさないようにします。" },
];

function PivotSketch({ cue, vertical = false }: { cue: number; vertical?: boolean }) {
  if (vertical) {
    return (
      <div role="img" aria-label="机を横から見た模式図。赤い先端が机の上の目印にあり、グリッパーは机の上に垂直に立っています。"
        className="relative mx-auto h-48 w-full max-w-lg overflow-hidden rounded-xl border border-border bg-muted/40">
        <span className="absolute left-3 right-3 top-2 text-xs text-muted-foreground">机の上で垂直に立てて実施 · 横から見た模式図</span>
        <div className="absolute inset-x-0 bottom-0 top-[78%] flex items-center justify-center border-t-2 border-slate-400 bg-slate-500/25 px-2">
          <span className="text-xs text-foreground">平らな机の上</span>
        </div>
        <div className="absolute bottom-[22%] left-1/2 h-[44%] w-4 origin-bottom rounded-full bg-emerald-600 motion-safe:transition-transform"
          style={{ transform: `translateX(-50%) rotate(${[0, -14, 14, -10][cue]}deg)` }} />
        <span className="absolute left-[60%] right-3 top-[28%] text-xs text-foreground">持ち手（垂直）</span>
        {cue > 0 && <span aria-hidden="true" className="absolute right-[60%] top-[34%] text-lg text-emerald-500">{["", "↔", "↕", "↖↘"][cue]}</span>}
        <span className="absolute left-1/2 top-[78%] size-4 -translate-x-1/2 -translate-y-1/2 rounded-full border-2 border-white bg-red-600" />
        <span className="absolute left-[58%] right-3 top-[55%] text-xs font-medium leading-tight text-red-500">固定指の先端を同じ印に固定</span>
      </div>
    );
  }
  return (
    <div role="img" aria-label="机を横から見た模式図。赤い角が机の上面の縁にあり、持ち手は机の外の空間にあります。"
      className="relative mx-auto h-48 w-full max-w-lg overflow-hidden rounded-xl border border-border bg-muted/40">
      <span className="absolute left-3 right-3 top-2 text-xs text-muted-foreground">机の外側 · 横から見た模式図</span>
      <div className="absolute bottom-0 left-[56%] right-0 top-[70%] flex items-center justify-center border-l-2 border-t-2 border-slate-400 bg-slate-500/25 px-2">
        <span className="text-xs text-foreground">机</span>
      </div>
      <div className="absolute left-[56%] top-[70%] h-4 w-[31%] origin-left rounded-full bg-emerald-600 motion-safe:transition-transform"
        style={{ transform: `translateY(-50%) rotate(${[-126, -126, -140, -133][cue]}deg)` }} />
      <span className="absolute left-[14%] top-[28%] text-xs text-foreground">持ち手</span>
      {cue > 0 && <span aria-hidden="true" className="absolute left-[10%] top-[44%] text-lg text-emerald-500">{["", "↔", "↕", "↖↘"][cue]}</span>}
      <span className="absolute left-[56%] top-[70%] size-4 -translate-x-1/2 -translate-y-1/2 rounded-full border-2 border-white bg-red-600" />
      <span className="absolute left-[60%] right-3 top-[50%] text-xs font-medium leading-tight text-red-500">同じ印に固定</span>
    </div>
  );
}

export default function TablePivotWizard({
  open, setOpen, initialSide, initialReference, api, baseUrl, status, blocked, captureError, capture,
  stop, continueCalibration, initialMode = "pivot", defaultPivotProfile = "strict", defaultDeskMode = "desk_5pt", defaultOffsetMode, tracking, applyCalibration,
}: {
  open: boolean; setOpen: (open: boolean) => void; initialSide: Side; initialReference: string; api: Api;
  baseUrl: string; status: RawStatus | null; blocked: boolean; captureError: string;
  capture: (options: { task: string; referenceId: string; seconds: number; side: Side; pivotMode?: PivotProfile }) => Promise<RawStatus | undefined>;
  stop: () => void;
  continueCalibration: (side: Side, reference: string, fit: string, validation: string, pivotProfile?: PivotProfile) => void;
  initialMode?: "stationary" | "pivot";
  defaultPivotProfile?: PivotProfile;
  defaultDeskMode?: DeskCalibrationMode;
  defaultOffsetMode?: "pivot" | "manual";
  tracking?: StationaryTrackingDefaults;
  applyCalibration?: (applied: AppliedStationaryCalibration) => void;
}) {
  const [mode, setMode] = useState<"stationary" | "pivot">(initialMode);
  const [pivotProfile, setPivotProfile] = useState<PivotProfile>(defaultPivotProfile);
  const [poseGuide, setPoseGuide] = useState<"vertical" | "edge">(defaultPivotProfile === "mocopi" ? "vertical" : "edge");
  const [completedPivots, setCompletedPivots] = useState<Partial<Record<Side, PivotPairInfo>>>({});
  const [stationaryActive, setStationaryActive] = useState(false);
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
  const [lastProgress, setLastProgress] = useState<{ take: Take; progress: PivotProgress } | null>(null);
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
      if (currentRecording.preview?.pivot) {
        setLastProgress({ take: recording.take, progress: currentRecording.preview.pivot });
      }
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
            const report = value.result as PivotReport;
            setResult({ id, report });
            if (raw.fit && raw.validation) {
              setCompletedPivots(old => ({
                ...old,
                [arm]: {
                  side: arm,
                  reference_id: referenceId.trim(),
                  fit: raw.fit!,
                  validation: raw.validation!,
                  pivot_mode: pivotProfile,
                },
              }));
            }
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
        command: kind, side: arm,
        ...(kind === "cad" && poseGuide === "vertical" ? { support: "vertical" as const } : {}),
        ...(kind === "pivot" ? {
          fit: raw.fit, validation: raw.validation,
          ...(pivotProfile === "mocopi" ? { pivot_mode: "mocopi" as const } : {}),
        } : {}),
      });
      setJob({ id: response.id, kind });
    } catch (err) { setError((err as Error).message); }
    finally { setPending(false); }
  }

  async function record(take: Take) {
    setPending(true);
    setError("");
    setResult(null);
    setLastProgress(null);
    try {
      const value = await capture({
        referenceId: referenceId.trim(), seconds: takeSeconds, side: arm,
        task: `Table pivot ${arm} ${take}`,
        ...(pivotProfile === "mocopi" ? { pivotMode: "mocopi" as const } : {}),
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
      <DialogContent className="max-h-[92vh] max-w-[min(96vw,74rem)] gap-4 overflow-y-auto overflow-x-hidden">
        <DialogHeader className="min-w-0 pr-8">
          <DialogTitle>HumanGripper 机上校正ガイド（TCP 実測・姿勢合わせ）</DialogTitle>
          <DialogDescription>
            {mode === "stationary"
              ? "手首〜TCP までの長さを定規で測って入力し、基準姿勢で構えてボタンを押すだけで収録用 Calibration JSON を作成します。"
              : "[開発中 / 旧方式] 固定指の先端を固定して 25秒の Pivot スイープを 2 本収録します。通常は「シンプル校正（定規手測定）」をご利用ください。"}
          </DialogDescription>
        </DialogHeader>
        <div className="flex flex-wrap gap-2" role="tablist" aria-label="校正方式">
          <Button type="button" size="sm" role="tab" aria-selected={mode === "stationary"}
            variant={mode === "stationary" ? "default" : "outline"}
            disabled={active || stationaryActive}
            onClick={() => { setMode("stationary"); setError(""); }}>
            シンプル校正（定規実測＋姿勢合わせ · 推奨）
          </Button>
          <Button type="button" size="sm" role="tab" aria-selected={mode === "pivot"}
            variant={mode === "pivot" ? "default" : "outline"}
            disabled={active || stationaryActive}
            onClick={() => { setMode("pivot"); setError(""); }}>
            [開発中 / 旧方式] 支点 Pivot 校正（25秒スイープ）
          </Button>
        </div>

        {mode === "stationary" ? (
          <StationaryCalibrationPanel
            open={open}
            arm={arm}
            setArm={setSide}
            referenceId={referenceId}
            setReferenceId={setReference}
            api={api}
            baseUrl={baseUrl}
            locked={locked}
            tracking={tracking}
            initialPivotPairs={completedPivots}
            defaultDeskMode={defaultDeskMode}
            defaultOffsetMode={defaultOffsetMode}
            onActiveChange={setStationaryActive}
            onApplied={applied => {
              applyCalibration?.(applied);
              setOpen(false);
            }}
          />
        ) : <>
        <ol className="grid grid-cols-2 gap-2 sm:grid-cols-4" aria-label="校正の進み具合">
          {steps.map((label, index) => (
            <li key={label} aria-current={index === step ? "step" : undefined}
              className={`rounded-md border px-2 py-2 text-xs ${index === step ? "border-primary bg-primary/10 font-medium" : "text-muted-foreground"}`}>
              {index + 1}. {label}
            </li>
          ))}
        </ol>
        {(error || captureError) && <p role="alert" className="rounded-md border border-red-500/50 p-2 text-sm text-red-500">{error || captureError}</p>}

        {step === 0 && <div className="min-w-0 space-y-3">
          <div className="grid gap-3 sm:grid-cols-2 lg:grid-cols-12 lg:items-end">
            <label className="grid min-w-0 gap-1 text-sm lg:col-span-2">校正する手
              <select className="w-full min-w-0 rounded border border-border bg-background px-2 py-1.5" value={arm} disabled={locked}
                onChange={event => { setSide(event.target.value as Side); setMatched(false); setGuideId(""); setError(""); }}>
                <option value="right">右</option><option value="left">左</option>
              </select>
            </label>
            <label className="grid min-w-0 gap-1 text-sm lg:col-span-4">今回の校正名（自動入力）
              <input className="w-full min-w-0 rounded border border-border bg-background px-2 py-1.5" value={referenceId}
                disabled={locked} onChange={event => setReference(event.target.value)} />
            </label>
            <label className="grid min-w-0 gap-1 text-sm sm:col-span-2 lg:col-span-6">判定プロファイル
              <select className="w-full min-w-0 rounded border border-border bg-background px-2 py-1.5" value={pivotProfile} disabled={locked}
                onChange={event => { setPivotProfile(event.target.value as PivotProfile); setResult(null); setError(""); }}>
                <option value="mocopi">Mocopi 補正（背骨補正・正則化・50 mm）</option>
                <option value="strict">高精度厳密（5 mm）</option>
              </select>
            </label>
            <label className="grid min-w-0 gap-1 text-sm sm:col-span-1 lg:col-span-8">姿勢の案内
              <select className="w-full min-w-0 rounded border border-border bg-background px-2 py-1.5" value={poseGuide} disabled={locked}
                onChange={event => { setPoseGuide(event.target.value as "vertical" | "edge"); setGuideId(""); setMatched(false); setError(""); }}>
                <option value="vertical">机の上で垂直（わかりやすい・推奨）</option>
                <option value="edge">机の縁で横向き（厳密CAD）</option>
              </select>
            </label>
            <div className="flex items-end sm:col-span-1 lg:col-span-4">
              <Button className="w-full" variant="outline" disabled={locked} onClick={() => void run("cad")}>CADの赤い角を表示</Button>
            </div>
          </div>
          <PivotSketch cue={0} vertical={poseGuide === "vertical"} />
          {poseGuide === "vertical" ? <>
            <p className="text-sm"><strong>固定指（開いても動かない側の指）の一番先端の角</strong>を、平らな机の上の目印（テープやマジックテープの点）に<strong>垂直に立てて</strong>当てます。</p>
            <p className="text-sm text-muted-foreground">机の縁から出す必要はありません。垂直に立てた状態から、先端がずれないように持ち手を左右・前後・斜めへ傾けます。</p>
          </> : <>
            <p className="text-sm">図の赤い角を、机の上面が終わるところの目印に当てます。持ち手を机の外へ出すと、傾けても本体が机に当たりにくくなります。</p>
            <p className="text-sm text-muted-foreground">同じ角が触れ続けるなら、垂直に近い姿勢から始められます。CAD図は傾けた姿勢の例です。</p>
          </>}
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
          {!recording && <>
            <p className="text-sm">固定指の角を目印に置き、同じ握り方で持ち手を傾けます。角が滑らない範囲で、最初の姿勢から片側10〜12°が目安です。頭と胴体の位置を保ち、MocopiアプリのSENDを確認してください。</p>
            {step === 2 && <p className="text-sm text-muted-foreground">1本目と同じ印に角を置き直して撮ります。テイクの間もMocopiをリセットせず、握り方を保ってください。</p>}
            <PivotSketch cue={cue} vertical={poseGuide === "vertical"} />
            <div className="flex flex-wrap gap-2">{motions.map((motion, index) => (
              <Button key={motion.title} type="button" size="sm" variant={cue === index ? "secondary" : "outline"}
                onClick={() => setDemo(index)}>{["固定", "左右", "前後", "斜め"][index]}</Button>
            ))}</div>
          </>}
          <div aria-live="polite" className="rounded-md border border-primary/40 bg-primary/5 p-3 text-sm">
            <strong>{motions[cue].title}</strong><p>{motions[cue].detail}</p>
          </div>
          {currentRecording && <p role="status" className="text-sm">
            {currentRecording.current_phase === "preparing" ? "Mocopiと有効なカメラの受信待ち…" :
              currentRecording.current_phase === "countdown" ? `まもなく開始 · ${Math.ceil(currentRecording.remaining_s ?? 0)} 秒` :
              currentRecording.current_phase === "recording" ? `収録中 · 残り ${Math.ceil(currentRecording.remaining_s ?? 0)} 秒` : "保存中…"}
          </p>}
          <div className="flex flex-wrap gap-2">
            {recording ? <Button variant="outline" onClick={stop}>収録を止める</Button>
              : <Button disabled={locked} onClick={() => void record(step === 1 ? "fit" : "validation")}>{step === 1 ? "1本目" : "2本目"}を25秒収録</Button>}
            {guideId && <a className="self-center px-2 text-sm underline" href={guideImage} target="_blank" rel="noreferrer">CAD図を開く</a>}
          </div>
          {currentRecording?.preview?.pivot && <PivotLiveChart progress={currentRecording.preview.pivot} duration={takeSeconds} />}
        </div>}

        {step === 3 && <div className="space-y-3">
          <p className="text-sm">推定と独立検証のテイクを取り込みました。手首から赤い角までの距離が、2本で同じように求まるか確認します。</p>
          {result && raw.fit && raw.validation ? (() => {
            const isMocopi = result.report.pivot_mode === "mocopi";
            const validationErr = isMocopi && result.report.validation.pivot.dispersion_m
              ? result.report.validation.pivot.dispersion_m
              : result.report.validation.pivot.fixed_point_error_m;
            return <>
            <div role="status" className="space-y-1 rounded-md border border-emerald-600/50 p-3 text-sm">
              <p className="font-medium">接触点 Pivot 合格{isMocopi ? "（Mocopi 補正）" : ""}</p>
              <p>
                検証 P95 {(validationErr.p95 * 1000).toFixed(1)} mm · 最大 {(validationErr.max * 1000).toFixed(1)} mm
                {result.report.repeatability_m != null && ` · 再現性 ${(result.report.repeatability_m * 1000).toFixed(1)} mm`}
              </p>
              <p>手首から赤い角までの補正 XYZ ({result.report.offset_mm.map(value => value.toFixed(1)).join(", ")}) mm</p>
            </div>
            <a className="text-sm underline" target="_blank" rel="noreferrer"
              href={baseUrl + root + "/jobs/" + result.id + "/files/pivot/pivot.png"}>検証グラフを開く</a>
            <p className="text-sm text-muted-foreground">次は机の基準点とグリッパーの向きを測り、収録用の校正を作ります。</p>
            <div><Button disabled={locked} onClick={() => {
              if (!raw.fit || !raw.validation) return;
              if (pivotProfile === "mocopi" && applyCalibration) {
                setCompletedPivots(old => ({
                  ...old,
                  [arm]: {
                    side: arm,
                    reference_id: referenceId.trim(),
                    fit: raw.fit!,
                    validation: raw.validation!,
                    pivot_mode: pivotProfile,
                  },
                }));
                setMode("stationary");
                setError("");
                return;
              }
              if (pivotProfile === "mocopi") {
                continueCalibration(arm, referenceId, raw.fit, raw.validation, "mocopi");
              } else {
                continueCalibration(arm, referenceId, raw.fit, raw.validation);
              }
              setOpen(false);
            }}>次へ · 机の位置と向きを合わせる</Button></div>
          </>; })() : <Button disabled={locked || !raw.fit || !raw.validation} onClick={() => void run("pivot")}>
            {job?.kind === "pivot" ? "接触点を検証中…" : "2本を比較して判定"}
          </Button>}
          {error && <p className="text-sm">同じ印に固定指の角を当て、持ち手を左・右と前・後に順番に傾けてください。方向を変えるたびに中央へ戻すと、角が動いたか確かめられます。</p>}
          {lastProgress && <PivotLiveChart progress={lastProgress.progress} duration={takeSeconds} completed
            title={`${lastProgress.take === "fit" ? "1本目" : "2本目"}の収録中の目安`} />}
          <div className="flex flex-wrap gap-2">
            <Button variant="outline" size="sm" disabled={locked} onClick={() => retry("fit")}>1本目を撮り直す</Button>
            <Button variant="outline" size="sm" disabled={locked} onClick={() => retry("validation")}>2本目を撮り直す</Button>
            <Button variant="ghost" size="sm" disabled={locked} onClick={() => {
              setStep(0); setRaw({}); setMatched(false); setResult(null); setLastProgress(null); setError(""); setReference(null);
            }}>最初から</Button>
          </div>
        </div>}
        </>}
      </DialogContent>
    </Dialog>
  );
}
