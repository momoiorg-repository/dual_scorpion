import { useEffect, useState } from "react";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent, DialogDescription, DialogHeader, DialogTitle } from "@/components/ui/dialog";

type ReplayJob = {
  status: string; error?: string;
  result?: { replay_status: string; reason?: string; issues?: unknown[]; commands_sent?: number; files?: string[] };
};
type Api = <T,>(path: string, body?: unknown) => Promise<T>;

export default function HardwareReplayDialog({ api, baseUrl, session, attempt, close }: {
  api: Api; baseUrl: string; session: string; attempt: number | null; close: () => void;
}) {
  const [inputs, setInputs] = useState({
    robot_id: "", mapping: "", limits: "", calibration_dir: "", rigidity_report: "", cube_report: "",
    speed_deg_s: "", gripper_speed_percent_s: "", speed_factor: "0.3",
  });
  const [ports, setPorts] = useState<string[]>([]);
  const [left, setLeft] = useState("");
  const [right, setRight] = useState("");
  const [rate, setRate] = useState("30");
  const [typed, setTyped] = useState("");
  const [ready, setReady] = useState(false);
  const [preflight, setPreflight] = useState("");
  const [replay, setReplay] = useState(() => sessionStorage.getItem("lelab.hardwareReplay." + session) || "");
  const [job, setJob] = useState<ReplayJob | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const jobId = replay || preflight;
  const approved = !replay && job?.result?.replay_status === "offline_checks_passed";
  const moving = Boolean(replay) && (!job || job.status === "running");
  const route = "/mocopi-recording";
  const hardware = route + "/sessions/" + session + "/hardware";

  useEffect(() => {
    if (attempt === null && !replay) return;
    void api<{ ports: string[] }>(route + "/serial-ports").then(r => setPorts(r.ports)).catch(e => setError(e.message));
  }, [api, attempt, replay]);

  useEffect(() => {
    if (!jobId) return;
    let cancelled = false;
    const poll = () => {
      void api<ReplayJob>(route + "/jobs/" + jobId).then(result => {
        if (!cancelled) {
          setJob(result);
          if (result.status !== "running") window.clearInterval(timer);
        }
      }).catch(e => {
        if (cancelled) return;
        setError(e.message);
        if (replay) {
          void api<{ replay_active: boolean }>("/replay-status").then(status => {
            if (!cancelled && !status.replay_active) {
              setJob({ status: "failed", error: "再生状態を復元できませんでした。現場で停止状態を確認してください。" });
              window.clearInterval(timer);
            }
          }).catch(() => {});
        }
      });
    };
    const timer = window.setInterval(poll, 400);
    poll();
    return () => { cancelled = true; window.clearInterval(timer); };
  }, [api, jobId, replay]);

  function dismiss() {
    if (moving || busy) return;
    sessionStorage.removeItem("lelab.hardwareReplay." + session);
    setReplay(""); setPreflight(""); setJob(null); setTyped(""); setReady(false); setError("");
    close();
  }

  async function run(phase: "preflight" | "start") {
    setBusy(true); setError("");
    try {
      const result = await api<{ id: string }>(hardware + "/" + phase, phase === "preflight" ? {
        ...inputs, attempt,
        calibration_dir: inputs.calibration_dir || null,
        rigidity_report: inputs.rigidity_report || null,
        cube_report: inputs.cube_report || null,
        speed_deg_s: Number(inputs.speed_deg_s),
        gripper_speed_percent_s: Number(inputs.gripper_speed_percent_s),
        speed_factor: Number(inputs.speed_factor),
      } : {
        preflight_id: preflight, confirm_robot: typed, confirm_ready: ready,
        left_port: left, right_port: right, control_hz: Number(rate),
      });
      setJob({ status: "running" });
      if (phase === "preflight") setPreflight(result.id);
      else {
        setReplay(result.id);
        sessionStorage.setItem("lelab.hardwareReplay." + session, result.id);
      }
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }

  async function stop() {
    try {
      const result = await api<{ success: boolean; message: string }>(route + "/jobs/" + replay + "/stop-replay", {});
      if (!result.success) setError(result.message);
    } catch (e) { setError((e as Error).message); }
  }

  const fields: [keyof typeof inputs, string][] = [
    ["robot_id", "Robot ID（実機ロボット識別子）"], ["mapping", "Verified arm mapping YAML（実機マッピングYAML）"],
    ["limits", "Measured gripper limits YAML（実測グリッパー可動域YAML）"], ["calibration_dir", "Follower calibration folder (optional)（校正ディレクトリ · 任意）"],
    ["rigidity_report", "Independent rigidity report JSON（剛性検査レポート · 任意）"], ["cube_report", "Passing Cube report JSON（Cube検証レポート · 片腕時）"],
    ["speed_deg_s", "Maximum arm speed (deg/s)（腕最大速度 °/s）"], ["gripper_speed_percent_s", "Maximum gripper speed (%/s)（手先最大速度 %/s）"],
    ["speed_factor", "Playback speed factor (0.1–1)（再生速度倍率）"],
  ];
  const input = "min-w-0 rounded border bg-background px-2 py-1.5 text-sm";
  return <Dialog open={attempt !== null || Boolean(replay)} onOpenChange={open => { if (!open) dismiss(); }}>
    <DialogContent hideClose={moving || busy} className="max-h-[90vh] max-w-2xl overflow-auto">
      <DialogHeader>
        <DialogTitle>Dual Scorpion 実機再生</DialogTitle>
        <DialogDescription>{attempt !== null ? `テイク ${attempt + 1} · ` : ""}実機が動きます。事前検証後、ロボットのそばで再生を開始してください。</DialogDescription>
      </DialogHeader>
      {!replay && <fieldset disabled={busy || job?.status === "running" || approved} className="grid grid-cols-2 gap-3">
        {fields.map(([key, label]) => <label key={key} className="grid gap-1 text-sm">{label}
          <input className={input} value={inputs[key]} onChange={e => setInputs({ ...inputs, [key]: e.target.value })} />
        </label>)}
      </fieldset>}
      {!replay && !approved && <Button onClick={() => void run("preflight")} disabled={busy || job?.status === "running"}>
        オフライン事前検証
      </Button>}
      {approved && <>
        <div className="grid grid-cols-2 gap-3">
          <label className="grid gap-1 text-sm">左 Follower ポート<input className={input} list="reviewed-replay-ports" value={left} onChange={e => setLeft(e.target.value)} /></label>
          <label className="grid gap-1 text-sm">右 Follower ポート<input className={input} list="reviewed-replay-ports" value={right} onChange={e => setRight(e.target.value)} /></label>
          <datalist id="reviewed-replay-ports">{ports.map(port => <option key={port} value={port} />)}</datalist>
          <label className="grid gap-1 text-sm">Control Hz<input className={input} type="number" min={10} max={60} value={rate} onChange={e => setRate(e.target.value)} /></label>
          <label className="grid gap-1 text-sm">確認用 Robot ID<input className={input} value={typed} onChange={e => setTyped(e.target.value)} /></label>
        </div>
        <label className="flex items-start gap-2 text-sm">
          <input type="checkbox" className="mt-1" checked={ready} onChange={e => setReady(e.target.checked)} />
          周囲の安全、非常停止、作業台、開始姿勢と駐機腕を現場で確認しました。
        </label>
        <div className="flex flex-wrap gap-2">
          <Button variant="destructive" disabled={busy || !ready || typed !== inputs.robot_id || !left || !right || left === right}
            onClick={() => void run("start")}>実機再生を開始</Button>
          <Button variant="outline" disabled={busy} onClick={() => { setPreflight(""); setJob(null); setReady(false); }}>設定変更</Button>
        </div>
      </>}
      {moving && <Button variant="destructive" onClick={() => void stop()}>実機再生を停止</Button>}
      {job?.status === "running" && <p role="status">{moving ? "実機再生処理中" : "事前検証中"}</p>}
      {job?.result && <div className="space-y-1 text-sm">
        <p>{job.result.replay_status}{job.result.commands_sent !== undefined && ` · ${job.result.commands_sent} commands`}</p>
        {job.result.reason && <p role="alert">{job.result.reason}</p>}
        {Boolean(job.result.issues?.length) && <pre className="max-h-32 overflow-auto">{JSON.stringify(job.result.issues, null, 2)}</pre>}
        {job.result.files?.map(name => <a key={name} className="underline" href={baseUrl + route + "/jobs/" + jobId + "/files/" + name}>{name}</a>)}
      </div>}
      {(error || job?.error) && <p role="alert" className="text-sm text-red-500">{error || job?.error}</p>}
      {!moving && <Button variant="outline" onClick={dismiss}>閉じる</Button>}
    </DialogContent>
  </Dialog>;
}
