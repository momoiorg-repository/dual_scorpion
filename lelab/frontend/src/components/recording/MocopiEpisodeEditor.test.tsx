// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { afterEach, expect, test, vi } from "vitest";
import MocopiEpisodeEditor from "./MocopiEpisodeEditor";
import {
  applyInPoint,
  applyOutPoint,
  createInitialSegments,
  keptSummary,
  markRangesDeleted,
  splitSegmentsAt,
  toggleSegmentKeep,
} from "./episodeEditorTimeline";

vi.mock("@/components/UrdfViewer", () => ({
  default: () => <div data-testid="editor-urdf" />,
}));

afterEach(() => {
  document.body.innerHTML = "";
});

test("timeline helpers split, mark keep/delete ranges, trim In/Out, and auto-cut issues cleanly", () => {
  let segs = createInitialSegments(10);
  expect(segs).toEqual([{ id: "seg-0", start: 0, end: 10, keep: true }]);

  segs = applyInPoint(segs, 1.5, 10);
  segs = applyOutPoint(segs, 9.0, 10);
  expect(keptSummary(segs)).toMatchObject({ keepRanges: [[1.5, 9]] });

  segs = splitSegmentsAt(segs, 4.0, 10);
  segs = splitSegmentsAt(segs, 6.0, 10);
  const middle = segs.find(s => s.start === 4 && s.end === 6)!;
  segs = toggleSegmentKeep(segs, middle.id, 10);
  expect(keptSummary(segs).keepRanges).toEqual([
    [1.5, 4],
    [6, 9],
  ]);

  const autoCut = markRangesDeleted(createInitialSegments(12), [{ start_s: 10.5, end_s: 12.0 }], 12, 0.1);
  expect(keptSummary(autoCut).keepRanges).toEqual([[0, 10.4]]);
});

test("MocopiEpisodeEditor auto-marks IK out-of-range issues as deleted and saves keep_segments", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);

  const initialState = {
    attempt: 0,
    status: "rejected",
    reason: "Final IK validation failed in 15 frames",
    task: "Pick cube",
    fps: 30,
    duration_s: 10,
    frame_count: 300,
    has_original_backup: false,
    issue_ranges: [{ start_s: 8.8, end_s: 10.0, frame_count: 15, reason: "right: IK out of reach" }],
    ik_mode: "trajectory-opt",
    playback: {
      video_id: "a".repeat(64),
      fps: 30,
      frames: 300,
      motion: { mode: "trajectory-opt", blocking_frames: [264], joints_deg: Array(300).fill(Array(16).fill(0)) },
    },
  };

  const api = vi.fn(async (path: string, _body?: unknown) => {
    if (path.endsWith("/editor")) return initialState;
    if (path.endsWith("/editor/save")) {
      return {
        status: "edited",
        attempt: 0,
        ik_passed: true,
        ik_error: null,
        editor: {
          ...initialState,
          status: "accepted",
          duration_s: 8.75,
          has_original_backup: true,
          issue_ranges: [],
        },
        session: { id: "s1", episodes: [{ attempt: 0, status: "accepted" }] },
      };
    }
    if (path.endsWith("/editor/reset")) {
      return {
        status: "reset",
        attempt: 0,
        editor: initialState,
        session: { id: "s1", episodes: [{ attempt: 0, status: "rejected" }] },
      };
    }
    throw new Error(`Unexpected path: ${path}`);
  });
  const onSaved = vi.fn();

  try {
    await act(async () => {
      root.render(
        <MocopiEpisodeEditor
          api={api as <T>(p: string, b?: unknown) => Promise<T>}
          baseUrl="http://localhost:8000"
          sessionId="s1"
          attempt={0}
          ikMode="trajectory-opt"
          canCheckIk
          onSaved={onSaved}
          onClose={() => {}}
        />,
      );
    });

    expect(host.textContent).toContain("8.80s–10.00s");
    const autoCutBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("IKエラー区間を自動で削除に設定"),
    );
    expect(autoCutBtn).toBeDefined();

    await act(async () => {
      autoCutBtn!.click();
    });

    const saveBtn = [...host.querySelectorAll("button")].find(b => b.textContent?.includes("編集を保存"));
    expect(saveBtn).toBeDefined();

    await act(async () => {
      saveBtn!.click();
    });

    expect(api).toHaveBeenCalledWith(
      "/mocopi-recording/sessions/s1/attempt/0/editor/save",
      expect.objectContaining({
        keep_segments: [[0, 8.75]],
        recheck_ik: true,
        ik_mode: "trajectory-opt",
      }),
    );
    expect(onSaved).toHaveBeenCalledTimes(1);
    expect(host.textContent).toContain("IK 全フレーム合格");

    const resetBtn = [...host.querySelectorAll("button")].find(b => b.textContent?.includes("元の未編集に戻す"));
    expect(resetBtn).toBeDefined();
    await act(async () => {
      resetBtn!.click();
    });
    expect(api).toHaveBeenCalledWith("/mocopi-recording/sessions/s1/attempt/0/editor/reset", {});
  } finally {
    act(() => root.unmount());
  }
});
