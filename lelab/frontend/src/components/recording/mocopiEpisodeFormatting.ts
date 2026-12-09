export type TakeRowLike = {
  attempt: number;
  status: string;
  reason?: string;
  dataset_episode_index?: number;
  can_retry_ik?: boolean;
};

export type SessionSummaryLike = {
  id: string;
  phase: string;
  saved_episodes: number;
  editable_episodes?: number;
  attempted_episodes?: number;
  converted_episodes?: number;
  rejected_episodes?: number;
  updated_at?: number;
  dataset?: { repo_id: string; episodes: number; path: string } | null;
  settings: {
    repo_id: string;
    task: string;
    raw_only?: boolean;
  };
};

export type TaggedTake<T extends TakeRowLike> = {
  row: T;
  label: string;
  episodeNumber?: number;
};

const PHASE_LABELS: Record<string, string> = {
  completed: "完了",
  stopped: "停止",
  failed: "エラー",
  recording: "録画中",
  preparing: "準備中",
  countdown: "開始待ち",
  resetting: "環境リセット",
  validating: "検証中",
  saving: "保存中",
  converting: "変換中",
  paused: "一時停止",
};

/** Format a Unix timestamp in seconds as short local MM/DD HH:MM text. */
export function formatSessionTime(unixSec?: number): string {
  if (!unixSec || !Number.isFinite(unixSec)) return "";
  const dt = new Date(unixSec * 1000);
  const mm = String(dt.getMonth() + 1).padStart(2, "0");
  const dd = String(dt.getDate()).padStart(2, "0");
  const hh = String(dt.getHours()).padStart(2, "0");
  const min = String(dt.getMinutes()).padStart(2, "0");
  return `${mm}/${dd} ${hh}:${min}`;
}

/** Return a Japanese status word for a recording session phase. */
export function formatPhaseLabel(phase?: string | null): string {
  if (!phase) return "待機中";
  return PHASE_LABELS[phase] ?? phase;
}

/** Build a clear option label distinguishing datasets, editable takes, and time. */
export function formatSessionOptionLabel(session: SessionSummaryLike): string {
  const usable = session.editable_episodes ?? session.saved_episodes;
  const converted = session.converted_episodes ?? 0;
  const attempted = session.attempted_episodes ?? 0;
  const needsEdit = Math.max(0, usable - session.saved_episodes);
  let countSummary = `${session.saved_episodes}件`;
  if (session.settings.raw_only) {
    countSummary = `校正データ (${usable || attempted}件)`;
  } else if (session.dataset?.repo_id) {
    countSummary = `出力済 ${session.dataset.episodes}件`;
  } else if (usable > 0) {
    countSummary =
      converted > 0
        ? `変換済 ${converted}/${usable}件`
        : needsEdit > 0
          ? `有効 ${usable}件（要カット/IK編集 ${needsEdit}）`
          : `収録OK ${usable}件`;
  } else if (attempted > 0) {
    countSummary = `有効データなし（${attempted}件失敗）`;
  }
  const timeText = formatSessionTime(session.updated_at);
  return [session.settings.repo_id, countSummary, timeText, formatPhaseLabel(session.phase)]
    .filter(Boolean)
    .join(" · ");
}

/** True when a recorded attempt passed capture sync and can be compared, edited, or exported. */
export function isUsableTake(row: TakeRowLike): boolean {
  return ["accepted", "converted"].includes(row.status) || Boolean(row.can_retry_ik);
}

/**
 * Split session attempts cleanly into sequentially numbered usable episodes
 * (`Episode 1, Episode 2, ...`) and discarded/failed attempts.
 */
export function partitionSessionTakes<T extends TakeRowLike>(
  episodes: T[] | undefined,
): { usable: TaggedTake<T>[]; discarded: TaggedTake<T>[] } {
  const ordered = [...(episodes ?? [])].sort((a, b) => a.attempt - b.attempt);
  const usable: TaggedTake<T>[] = [];
  const discarded: TaggedTake<T>[] = [];
  for (const row of ordered) {
    if (isUsableTake(row)) {
      const episodeNumber = usable.length + 1;
      usable.push({ row, episodeNumber, label: `Episode ${episodeNumber}` });
    } else {
      discarded.push({ row, label: `記録 #${row.attempt + 1}（対象外）` });
    }
  }
  return { usable, discarded };
}

/** Describe a take status badge without exposing ambiguous raw internal states alone. */
export function describeTakeBadge(row: TakeRowLike): {
  text: string;
  tone: "emerald" | "sky" | "amber" | "rose" | "slate";
} {
  if (row.status === "converted") {
    return { text: `Dataset 出力済 (ep ${row.dataset_episode_index ?? 0})`, tone: "emerald" };
  }
  if (row.status === "accepted") {
    return { text: "収録OK（比較・出力待ち）", tone: "sky" };
  }
  if (row.status === "rejected" && row.can_retry_ik) {
    const match = row.reason?.match(/in\s+(\d+)\s+frames?/i);
    const frameHint = match ? `（IK範囲外 ${match[1]}フレーム）` : "";
    return { text: `要カット/IK編集${frameHint}`, tone: "amber" };
  }
  if (row.status === "failed") {
    return { text: "エラー失敗", tone: "rose" };
  }
  if (row.reason?.startsWith("Synchronization failed")) {
    return { text: "同期失敗（対象外）", tone: "slate" };
  }
  if (row.reason === "Re-record requested") {
    return { text: "撮り直し破棄", tone: "slate" };
  }
  if (row.reason === "Excluded by operator") {
    return { text: "手動除外", tone: "slate" };
  }
  return { text: "未完了・対象外", tone: "slate" };
}

/** Translate technical rejection reasons into plain Japanese explanations. */
export function formatTakeReason(row: TakeRowLike): string | null {
  const reason = row.reason?.trim();
  if (!reason) return null;
  const ikMatch = reason.match(/Final IK validation failed in (\d+) frames?/i);
  if (ikMatch) {
    return `映像と Mocopi の同期は正常です（IK 可動域外が ${ikMatch[1]} フレームあります）。下の「各 IK 手法を比較」で別ソルバを試すか、「エピソードを編集（カット/保存）」で該当区間を切り取ると変換できます。`;
  }
  if (reason.startsWith("Synchronization failed for ")) {
    const detail = reason.slice("Synchronization failed for ".length);
    return `カメラまたは Mocopi のフレーム取得タイミングがずれたため除外されました（${detail}）。`;
  }
  if (reason === "Re-record requested") return "録画中の撮り直し（←キー）で破棄されました。";
  if (reason === "Excluded by operator") return "操作により変換対象から除外されました。";
  if (reason === "Paused; incomplete take retained") return "一時停止で中断した未完了データです。";
  if (reason === "Stopped") return "録画停止により終了した未完了データです。";
  return reason;
}

/** Add plain Japanese recovery guidance for common startup/hardware session errors. */
export function formatSessionError(error?: string | null): { message: string; hint?: string } | null {
  const trimmed = error?.trim();
  if (!trimmed) return null;
  if (trimmed.includes("Camera is unavailable")) {
    return {
      message: trimmed,
      hint: "指定されたカメラに接続できませんでした（USB ケーブル抜け・差し替え・ハブの電力/帯域不足で切断された可能性があります）。USB 接続を確認して「Physical cameras（物理カメラ設定）」でカメラを再検出してください（複数カメラは別々の USB ポートまたは外部電源付き USB ハブへの接続を推奨します）。",
    };
  }
  return { message: trimmed };
}
