export type EditorSegment = {
  id: string;
  start: number;
  end: number;
  keep: boolean;
};

export type IssueRange = {
  start_s: number;
  end_s: number;
  frame_count?: number;
  reason?: string;
};

const EPS = 1e-4;

export function createInitialSegments(durationS: number): EditorSegment[] {
  const duration = Math.max(0, Number.isFinite(durationS) ? durationS : 0);
  if (duration <= EPS) return [];
  return [{ id: "seg-0", start: 0, end: duration, keep: true }];
}

export function normalizeSegments(segments: EditorSegment[], durationS: number): EditorSegment[] {
  if (!segments.length || durationS <= EPS) return createInitialSegments(durationS);
  const sorted = [...segments]
    .map(seg => ({
      ...seg,
      start: Math.max(0, Math.min(durationS, seg.start)),
      end: Math.max(0, Math.min(durationS, seg.end)),
    }))
    .filter(seg => seg.end - seg.start > EPS)
    .sort((a, b) => a.start - b.start);

  const merged: EditorSegment[] = [];
  for (const seg of sorted) {
    const prev = merged[merged.length - 1];
    if (prev && prev.keep === seg.keep && Math.abs(prev.end - seg.start) <= EPS) {
      prev.end = Math.max(prev.end, seg.end);
    } else {
      merged.push({ ...seg, id: `seg-${merged.length}` });
    }
  }
  return merged;
}

export function splitSegmentsAt(segments: EditorSegment[], timeS: number, durationS: number): EditorSegment[] {
  if (timeS <= EPS || timeS >= durationS - EPS) return segments;
  const out: EditorSegment[] = [];
  for (const seg of segments) {
    if (seg.start + EPS < timeS && timeS < seg.end - EPS) {
      out.push({ id: `${seg.id}-a`, start: seg.start, end: timeS, keep: seg.keep });
      out.push({ id: `${seg.id}-b`, start: timeS, end: seg.end, keep: seg.keep });
    } else {
      out.push(seg);
    }
  }
  return out.map((seg, idx) => ({ ...seg, id: `seg-${idx}` }));
}

export function toggleSegmentKeep(segments: EditorSegment[], targetId: string, durationS: number): EditorSegment[] {
  const toggled = segments.map(seg => (seg.id === targetId ? { ...seg, keep: !seg.keep } : seg));
  return normalizeSegments(toggled, durationS);
}

export function applyInPoint(segments: EditorSegment[], timeS: number, durationS: number): EditorSegment[] {
  const t = Math.max(0, Math.min(durationS - EPS, timeS));
  const split = splitSegmentsAt(segments, t, durationS);
  const updated = split.map(seg => (seg.end <= t + EPS ? { ...seg, keep: false } : seg));
  return normalizeSegments(updated, durationS);
}

export function applyOutPoint(segments: EditorSegment[], timeS: number, durationS: number): EditorSegment[] {
  const t = Math.max(EPS, Math.min(durationS, timeS));
  const split = splitSegmentsAt(segments, t, durationS);
  const updated = split.map(seg => (seg.start >= t - EPS ? { ...seg, keep: false } : seg));
  return normalizeSegments(updated, durationS);
}

export function markRangesDeleted(
  segments: EditorSegment[],
  ranges: IssueRange[],
  durationS: number,
  marginS = 0.05,
): EditorSegment[] {
  let next = [...segments];
  for (const issue of ranges) {
    const lo = Math.max(0, issue.start_s - marginS);
    const hi = Math.min(durationS, issue.end_s + marginS);
    if (hi - lo <= EPS) continue;
    next = splitSegmentsAt(next, lo, durationS);
    next = splitSegmentsAt(next, hi, durationS);
    next = next.map(seg => (seg.start >= lo - EPS && seg.end <= hi + EPS ? { ...seg, keep: false } : seg));
  }
  return normalizeSegments(next, durationS);
}

export function keptSummary(segments: EditorSegment[]) {
  let keptSeconds = 0;
  let deletedSeconds = 0;
  const keepRanges: [number, number][] = [];
  for (const seg of segments) {
    const len = Math.max(0, seg.end - seg.start);
    if (seg.keep) {
      keptSeconds += len;
      keepRanges.push([Number(seg.start.toFixed(4)), Number(seg.end.toFixed(4))]);
    } else {
      deletedSeconds += len;
    }
  }
  return { keptSeconds, deletedSeconds, keepRanges };
}

export function formatTimecode(seconds: number): string {
  const safe = Math.max(0, Number.isFinite(seconds) ? seconds : 0);
  const mins = Math.floor(safe / 60);
  const rem = safe - mins * 60;
  return `${String(mins).padStart(2, "0")}:${rem.toFixed(2).padStart(5, "0")}`;
}
