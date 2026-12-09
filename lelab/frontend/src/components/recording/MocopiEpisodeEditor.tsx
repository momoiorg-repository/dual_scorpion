import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { Button } from "@/components/ui/button";
import UrdfViewer from "@/components/UrdfViewer";
import {
  applyInPoint,
  applyOutPoint,
  createInitialSegments,
  formatTimecode,
  keptSummary,
  markRangesDeleted,
  splitSegmentsAt,
  toggleSegmentKeep,
  type EditorSegment,
  type IssueRange,
} from "./episodeEditorTimeline";

type Api = <T,>(path: string, body?: unknown) => Promise<T>;

const RIGHT = ["joint0_R", "joint1_R", "joint2_R", "joint3_R", "joint4_R", "joint5_R", "joint6_R", "joint7_R"];
const LEFT = ["joint0_L", "joint1_L", "joint2_L", "joint3_L", "joint4_L", "joint5_L", "joint6_L", "joint7_L"];
const JOINTS = [...RIGHT, ...LEFT];
const degToRad = (degrees: number[]) =>
  Object.fromEntries(degrees.map((angle, i) => [JOINTS[i], (angle * Math.PI) / 180]));

export type EditorState = {
  attempt: number;
  status: string;
  reason?: string | null;
  task: string;
  fps: number;
  duration_s: number;
  frame_count: number;
  has_original_backup: boolean;
  edit_history?: { edited_at_utc: string; keep_segments_s: [number, number][]; new_duration_s: number }[];
  issue_ranges: IssueRange[];
  ik_mode?: string;
  playback: {
    video_id: string;
    fps: number;
    frames: number;
    motion: { mode: string; blocking_frames: number[]; joints_deg: number[][] } | null;
  } | null;
};

const COMPARE_EDITOR_IK_MODES = [
  "trajectory-opt",
  "temporal-7dof",
  "hand-6dof-upper-arm",
  "collision-aware",
  "hand-6dof",
  "position-only",
];

export default function MocopiEpisodeEditor({
  api,
  baseUrl,
  sessionId,
  attempt,
  ikMode,
  episodeLabel,
  canCheckIk,
  onSaved,
  onClose,
}: {
  api: Api;
  baseUrl: string;
  sessionId: string;
  attempt: number;
  ikMode: string;
  episodeLabel?: string;
  canCheckIk: boolean;
  onSaved: (sessionStatus?: unknown) => void;
  onClose: () => void;
}) {
  const [editor, setEditor] = useState<EditorState | null>(null);
  const [segments, setSegments] = useState<EditorSegment[]>([]);
  const [currentTime, setCurrentTime] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [editorIkMode, setEditorIkMode] = useState(ikMode);
  const [recheckIk, setRecheckIk] = useState(canCheckIk);
  const [loading, setLoading] = useState(true);
  const [saving, setSaving] = useState(false);
  const [checkingIk, setCheckingIk] = useState(false);
  const [error, setError] = useState("");
  const [notice, setNotice] = useState<{ kind: "ok" | "warn"; text: string } | null>(null);

  const videoRef = useRef<HTMLVideoElement | null>(null);
  const timelineRef = useRef<HTMLDivElement | null>(null);

  const editorPath = `/mocopi-recording/sessions/${sessionId}/attempt/${attempt}/editor`;

  const applyLoadedEditor = useCallback((state: EditorState) => {
    setEditor(state);
    setSegments(createInitialSegments(state.duration_s));
    setCurrentTime(0);
    setPlaying(false);
    if (videoRef.current) {
      videoRef.current.pause();
      videoRef.current.currentTime = 0;
    }
  }, []);

  useEffect(() => {
    setEditorIkMode(ikMode);
  }, [ikMode]);

  useEffect(() => {
    let cancelled = false;
    setLoading(true);
    setError("");
    setNotice(null);
    void api<EditorState>(editorPath)
      .then(data => {
        if (!cancelled) applyLoadedEditor(data);
      })
      .catch(err => {
        if (!cancelled) setError(err instanceof Error ? err.message : String(err));
      })
      .finally(() => {
        if (!cancelled) setLoading(false);
      });
    return () => {
      cancelled = true;
    };
  }, [api, editorPath, applyLoadedEditor]);

  const durationS = editor?.duration_s ?? 0;
  const fps = editor?.playback?.fps ?? editor?.fps ?? 30;
  const frameIndex = editor?.playback?.motion
    ? Math.max(0, Math.min(editor.playback.motion.joints_deg.length - 1, Math.round(currentTime * fps)))
    : 0;
  const frameAngles = editor?.playback?.motion?.joints_deg[frameIndex];
  const recordedFrame = useMemo(
    () => (frameAngles ? { joints: degToRad(frameAngles), motor_positions: {} } : undefined),
    [frameAngles],
  );
  const summary = useMemo(() => keptSummary(segments), [segments]);
  const activeSegment = useMemo(
    () => segments.find(seg => currentTime >= seg.start - 1e-4 && currentTime <= seg.end + 1e-4) ?? segments[0] ?? null,
    [segments, currentTime],
  );

  useEffect(() => {
    if (!playing) return;
    let raf = 0;
    const step = () => {
      const video = videoRef.current;
      if (video) {
        setCurrentTime(video.currentTime);
        if (video.paused || video.ended) {
          setPlaying(false);
          return;
        }
      }
      raf = window.requestAnimationFrame(step);
    };
    raf = window.requestAnimationFrame(step);
    return () => window.cancelAnimationFrame(raf);
  }, [playing]);

  const seekTo = useCallback(
    (nextTime: number) => {
      const clamped = Math.max(0, Math.min(durationS, nextTime));
      setCurrentTime(clamped);
      if (videoRef.current) {
        videoRef.current.currentTime = clamped;
      }
    },
    [durationS],
  );

  function togglePlay() {
    const video = videoRef.current;
    if (!video) return;
    if (video.paused || video.ended) {
      void video.play().then(() => setPlaying(true)).catch(() => {});
    } else {
      video.pause();
      setPlaying(false);
    }
  }

  async function runCheckIk() {
    if (!editor) return;
    setCheckingIk(true);
    setError("");
    setNotice(null);
    try {
      const res = await api<{
        ik_passed: boolean;
        blocking_frames: number;
        mode: string;
        issue_ranges: IssueRange[];
      }>(`${editorPath}/check-ik`, { ik_mode: editorIkMode });
      setEditor(old => (old ? { ...old, issue_ranges: res.issue_ranges, ik_mode: res.mode } : old));
      setNotice(
        res.ik_passed
          ? { kind: "ok", text: `IK チェック合格（${res.mode} / 全フレーム可動域内）` }
          : {
              kind: "warn",
              text: `${res.blocking_frames} フレームが IK 可動域外・エラーです。「IKエラー区間を自動で削除」を押してから保存できます。`,
            },
      );
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setCheckingIk(false);
    }
  }

  async function handleSave() {
    if (!editor || summary.keepRanges.length === 0) return;
    setSaving(true);
    setError("");
    setNotice(null);
    try {
      const res = await api<{
        status: string;
        ik_passed: boolean | null;
        ik_error: string | null;
        editor: EditorState;
        session: unknown;
      }>(`${editorPath}/save`, {
        keep_segments: summary.keepRanges,
        recheck_ik: canCheckIk && recheckIk,
        ik_mode: editorIkMode,
      });
      applyLoadedEditor(res.editor);
      onSaved(res.session);
      if (res.ik_passed === true) {
        setNotice({ kind: "ok", text: "編集を保存し、IK 全フレーム合格しました。そのままデータセットへ変換・再構築できます。" });
      } else if (res.ik_passed === false) {
        setNotice({
          kind: "warn",
          text: `編集を保存しました（未解決の IK エラーが残っています: ${res.ik_error ?? "可動域外"}）。赤い削除区間を広げて再保存できます。`,
        });
      } else {
        setNotice({ kind: "ok", text: "カット編集を保存しました。センサー・映像の同期を維持しています。" });
      }
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setSaving(false);
    }
  }

  async function handleReset() {
    if (!editor) return;
    setSaving(true);
    setError("");
    setNotice(null);
    try {
      const res = await api<{ editor: EditorState; session: unknown }>(`${editorPath}/reset`, {});
      applyLoadedEditor(res.editor);
      onSaved(res.session);
      setNotice({ kind: "ok", text: "元の未編集テイクへ復元しました。" });
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setSaving(false);
    }
  }

  function handleTimelineClick(event: React.MouseEvent<HTMLDivElement>) {
    if (!timelineRef.current || durationS <= 0) return;
    const rect = timelineRef.current.getBoundingClientRect();
    const ratio = Math.max(0, Math.min(1, (event.clientX - rect.left) / Math.max(rect.width, 1)));
    seekTo(ratio * durationS);
  }

  if (loading) {
    return (
      <div className="rounded-lg border border-border bg-card p-4 text-sm text-muted-foreground">
        テイク {attempt + 1} の編集データを読み込み中…
      </div>
    );
  }

  return (
    <section
      aria-label={`テイク ${attempt + 1} エピソード編集`}
      className="space-y-4 rounded-xl border border-sky-500/40 bg-card/95 p-4"
    >
      <div className="flex flex-wrap items-center justify-between gap-2 border-b pb-3">
        <div>
          <h3 className="text-base font-semibold">
            エピソード編集（動画カット・保存区間エディタ） · {episodeLabel ?? `Take ${attempt + 1}`}
          </h3>
          <p className="text-xs text-muted-foreground">
            緑＝保存（採用） / 赤＝削除（カット） · キーボード操作等で可動域外に出た前後や不要な中間区間を削除して再保存できます
          </p>
        </div>
        <div className="flex flex-wrap items-center gap-2">
          {editor?.has_original_backup && (
            <Button type="button" size="sm" variant="outline" disabled={saving || checkingIk} onClick={() => void handleReset()}>
              元の未編集に戻す
            </Button>
          )}
          <Button type="button" size="sm" variant="outline" onClick={onClose}>
            エディタを閉じる
          </Button>
        </div>
      </div>

      {error && <p role="alert" className="rounded border border-red-500/40 bg-red-500/10 p-2.5 text-sm text-red-300">{error}</p>}
      {notice && (
        <p
          role="status"
          className={`rounded border p-2.5 text-sm ${
            notice.kind === "ok"
              ? "border-emerald-500/40 bg-emerald-500/10 text-emerald-200"
              : "border-amber-500/40 bg-amber-500/10 text-amber-200"
          }`}
        >
          {notice.text}
        </p>
      )}

      {editor && (
        <>
          <div className="grid gap-3 lg:grid-cols-2">
            {editor.playback ? (
              <video
                key={editor.playback.video_id}
                ref={videoRef}
                controls
                className="w-full rounded-lg border bg-black"
                src={`${baseUrl}/mocopi-recording/sessions/${sessionId}/attempt/${attempt}/playback/${editor.playback.video_id}.mp4`}
                onTimeUpdate={e => setCurrentTime(e.currentTarget.currentTime)}
                onSeeked={e => setCurrentTime(e.currentTarget.currentTime)}
                onPlay={() => setPlaying(true)}
                onPause={() => setPlaying(false)}
                onEnded={() => setPlaying(false)}
              />
            ) : (
              <div className="flex h-64 items-center justify-center rounded-lg border bg-muted/30 p-4 text-xs text-muted-foreground">
                映像プレビューなし（タイムライン時刻のみで編集可能 · 長さ {durationS.toFixed(2)}s）
              </div>
            )}
            <div className="space-y-1">
              <div className="flex items-center justify-between text-xs text-muted-foreground">
                <span>
                  3D 追従状態 · {editor.playback?.motion ? `Solver: ${editor.playback.motion.mode}` : "生データ表示"}
                </span>
                <span>現在位置 {formatTimecode(currentTime)} / {formatTimecode(durationS)}</span>
              </div>
              <div className="h-[260px] overflow-hidden rounded-lg border bg-muted/40">
                <UrdfViewer pinBundledModel robotModel="dual_scorpion" recordedFrame={recordedFrame} />
              </div>
            </div>
          </div>

          {/* Transport + Scrubber */}
          <div className="space-y-2 rounded-lg border bg-muted/20 p-3">
            <div className="flex flex-wrap items-center gap-2">
              {editor.playback && (
                <Button type="button" size="sm" onClick={togglePlay}>
                  {playing ? "一時停止" : "再生"}
                </Button>
              )}
              <Button type="button" size="sm" variant="outline" onClick={() => seekTo(currentTime - 1 / fps)}>
                -1 フレーム
              </Button>
              <Button type="button" size="sm" variant="outline" onClick={() => seekTo(currentTime + 1 / fps)}>
                +1 フレーム
              </Button>
              <input
                aria-label="タイムライン再生位置"
                type="range"
                min={0}
                max={Math.max(durationS, 0.01)}
                step={0.01}
                value={currentTime}
                onChange={e => seekTo(Number(e.target.value))}
                className="min-w-[160px] flex-1 accent-sky-500"
              />
              <span className="font-mono text-xs tabular-nums">
                {formatTimecode(currentTime)} / {formatTimecode(durationS)}
              </span>
            </div>

            {/* Visual Multi-Segment Video-Editor Timeline Bar */}
            <div className="space-y-1">
              <div className="flex flex-wrap items-center justify-between text-xs text-muted-foreground">
                <span>タイムライン（クリックで移動・下のリストまたはクリックで保存／削除を切り替え）</span>
                <span>
                  保存: <b className="text-emerald-400">{summary.keptSeconds.toFixed(2)}s</b> · 削除:{" "}
                  <b className="text-rose-400">{summary.deletedSeconds.toFixed(2)}s</b>
                </span>
              </div>
              <div
                ref={timelineRef}
                role="presentation"
                onClick={handleTimelineClick}
                className="relative h-12 w-full cursor-pointer overflow-hidden rounded-md border border-border bg-muted/40 select-none"
              >
                {durationS > 0 &&
                  segments.map(seg => {
                    const leftPct = (seg.start / durationS) * 100;
                    const widthPct = ((seg.end - seg.start) / durationS) * 100;
                    return (
                      <div
                        key={seg.id}
                        style={{ left: `${leftPct}%`, width: `${widthPct}%` }}
                        title={`${seg.keep ? "保存" : "削除"} (${seg.start.toFixed(2)}s - ${seg.end.toFixed(2)}s)`}
                        className={`absolute inset-y-0 border-r border-black/30 transition-colors ${
                          seg.keep
                            ? "bg-emerald-500/45 hover:bg-emerald-500/60"
                            : "bg-rose-500/50 hover:bg-rose-500/65"
                        }`}
                      >
                        {widthPct > 8 && (
                          <span className="block truncate px-1.5 pt-1 text-[10px] font-semibold text-white drop-shadow">
                            {seg.keep ? "保存" : "削除"}
                          </span>
                        )}
                      </div>
                    );
                  })}

                {/* IK issue overlay strip along bottom edge */}
                {durationS > 0 &&
                  editor.issue_ranges.map((issue, idx) => {
                    const leftPct = (issue.start_s / durationS) * 100;
                    const widthPct = Math.max(0.8, ((issue.end_s - issue.start_s) / durationS) * 100);
                    return (
                      <div
                        key={`issue-${idx}`}
                        style={{ left: `${leftPct}%`, width: `${widthPct}%` }}
                        title={`IK 可動域外/エラー: ${issue.start_s.toFixed(2)}s - ${issue.end_s.toFixed(2)}s (${issue.reason ?? ""})`}
                        className="absolute bottom-0 h-2.5 bg-amber-400/90"
                      />
                    );
                  })}

                {/* Playhead line */}
                {durationS > 0 && (
                  <div
                    style={{ left: `${Math.max(0, Math.min(100, (currentTime / durationS) * 100))}%` }}
                    className="pointer-events-none absolute inset-y-0 w-0.5 bg-white shadow-[0_0_6px_rgba(255,255,255,0.9)]"
                  />
                )}
              </div>
              {editor.issue_ranges.length > 0 && (
                <p className="text-xs text-amber-300">
                  黄色バー ＝ IK 可動域外・エラー区間:{" "}
                  {editor.issue_ranges
                    .map(r => `${r.start_s.toFixed(2)}s–${r.end_s.toFixed(2)}s (${r.frame_count ?? "?"}F)`)
                    .join("、")}
                </p>
              )}
            </div>

            {/* Video-Editor Controls */}
            <div className="flex flex-wrap gap-2 pt-1">
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={durationS <= 0}
                onClick={() => setSegments(old => applyInPoint(old, currentTime, durationS))}
              >
                現在位置を開始(In)にする
              </Button>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={durationS <= 0}
                onClick={() => setSegments(old => applyOutPoint(old, currentTime, durationS))}
              >
                現在位置を終了(Out)にする
              </Button>
              <Button
                type="button"
                size="sm"
                variant="outline"
                disabled={durationS <= 0}
                onClick={() => setSegments(old => splitSegmentsAt(old, currentTime, durationS))}
              >
                現在位置で分割 (Split)
              </Button>
              {activeSegment && (
                <Button
                  type="button"
                  size="sm"
                  variant="outline"
                  onClick={() => setSegments(old => toggleSegmentKeep(old, activeSegment.id, durationS))}
                >
                  現在区間を「{activeSegment.keep ? "削除" : "保存"}」に切替
                </Button>
              )}
              {canCheckIk && (
                <>
                  <select
                    aria-label="エディタのIK判定ソルバ"
                    className="rounded border bg-background px-2 py-1 text-xs"
                    value={editorIkMode}
                    disabled={checkingIk || saving}
                    onChange={e => setEditorIkMode(e.target.value)}
                  >
                    {COMPARE_EDITOR_IK_MODES.map(mode => (
                      <option key={mode} value={mode}>{mode}</option>
                    ))}
                  </select>
                  <Button type="button" size="sm" variant="outline" disabled={checkingIk || saving} onClick={() => void runCheckIk()}>
                    {checkingIk ? "IK 確認中…" : "IK 可動域エラー区間を検出"}
                  </Button>
                </>
              )}
              {editor.issue_ranges.length > 0 && (
                <Button
                  type="button"
                  size="sm"
                  variant="secondary"
                  onClick={() => setSegments(old => markRangesDeleted(old, editor.issue_ranges, durationS))}
                >
                  IKエラー区間を自動で削除に設定
                </Button>
              )}
              <Button
                type="button"
                size="sm"
                variant="ghost"
                onClick={() => setSegments(createInitialSegments(durationS))}
              >
                カット指定をリセット
              </Button>
            </div>
          </div>

          {/* Segment List */}
          <div className="space-y-1.5">
            <p className="text-xs font-medium text-muted-foreground">区間リスト（クリックして 保存 ⇄ 削除 を切替）</p>
            <div className="flex flex-wrap gap-2">
              {segments.map((seg, i) => (
                <div
                  key={seg.id}
                  className={`flex items-center gap-2 rounded-md border px-2.5 py-1.5 text-xs ${
                    seg.keep
                      ? "border-emerald-500/50 bg-emerald-500/10 text-emerald-200"
                      : "border-rose-500/50 bg-rose-500/10 text-rose-200"
                  }`}
                >
                  <button type="button" className="underline-offset-2 hover:underline" onClick={() => seekTo(seg.start)}>
                    #{i + 1} {seg.start.toFixed(2)}s–{seg.end.toFixed(2)}s ({(seg.end - seg.start).toFixed(2)}s)
                  </button>
                  <Button
                    type="button"
                    size="sm"
                    variant="outline"
                    className="h-6 px-2 text-[11px]"
                    onClick={() => setSegments(old => toggleSegmentKeep(old, seg.id, durationS))}
                  >
                    {seg.keep ? "保存 → 削除にする" : "削除 → 保存に戻す"}
                  </Button>
                </div>
              ))}
            </div>
          </div>

          {/* Save bar */}
          <div className="flex flex-wrap items-center justify-between gap-3 border-t pt-3">
            {canCheckIk ? (
              <label className="flex items-center gap-2 text-xs text-muted-foreground">
                <input type="checkbox" checked={recheckIk} onChange={e => setRecheckIk(e.target.checked)} />
                保存後にすぐ IK 再計算（{editorIkMode}）を実行して合格判定する
              </label>
            ) : (
              <span className="text-xs text-muted-foreground">センサーと映像の時刻同期を維持したままカット保存します</span>
            )}
            <Button
              type="button"
              disabled={saving || checkingIk || summary.keepRanges.length === 0}
              onClick={() => void handleSave()}
            >
              {saving ? "編集を保存中…" : `編集を保存（保持 ${summary.keptSeconds.toFixed(2)}s）`}
            </Button>
          </div>
        </>
      )}
    </section>
  );
}
