// @vitest-environment jsdom
import React, { act } from "react";
import { createRoot } from "react-dom/client";
import { afterEach, expect, test, vi } from "vitest";
import MocopiRecording from "./MocopiRecording";

const stableApi = {
  baseUrl: "http://localhost:8000",
  fetchWithHeaders: vi.fn(async (input: RequestInfo | URL) => {
    const url = String(input);
    const json = (data: unknown) =>
      new Response(JSON.stringify(data), { status: 200, headers: { "Content-Type": "application/json" } });
    if (url.endsWith("/mocopi-recording/sessions")) {
      return json([{ id: "sess1", phase: "stopped", saved_episodes: 0, settings: { repo_id: "local/hg", task: "Pick", fps: 30, mode: "human-gripper" } }]);
    }
    if (url.endsWith("/mocopi-recording/calibrations")) return json([]);
    if (url.endsWith("/mocopi-recording/follower-export/options")) {
      return json({
        mappings: [{ name: "dual_scorpion_follower_2026_1026-mapping.yaml", path: "/m.yaml", verified: true }],
        limits: [],
        kinematic_datasets: [{ repo_id: "local/hg", total_episodes: 3, fps: 30 }],
      });
    }
    if (url.endsWith("/mocopi-recording/serial-ports")) return json({ ports: [], by_id: {} });
    if (url.endsWith("/mocopi-recording/sessions/sess1")) {
      return json({
        id: "sess1",
        current_phase: "stopped",
        recording_active: false,
        current_episode: 1,
        total_episodes: 1,
        attempted_episodes: 1,
        saved_episodes: 0,
        converted_episodes: 0,
        rejected_episodes: 1,
        failed_episodes: 0,
        remaining_s: null,
        phase_elapsed_seconds: 0,
        reference_index: 0,
        reference_required: 0,
        error: null,
        disk_free_bytes: 1e11,
        preview: {},
        device_status: {},
        dataset: null,
        settings: {
          repo_id: "local/hg",
          task: "Pick cube",
          fps: 30,
          mode: "human-gripper",
          calibration: "cal.json",
          reference_points: [],
        },
        episodes: [
          {
            attempt: 0,
            status: "rejected",
            reason: "Final IK validation failed in 12 frames",
            raw: "/tmp/sess1/attempt-0000/raw",
            duration_s: 12.5,
            frame_count: 375,
            can_retry_ik: true,
          },
        ],
      });
    }
    if (url.endsWith("/editor")) {
      return json({
        attempt: 0,
        status: "rejected",
        task: "Pick cube",
        fps: 30,
        duration_s: 12.5,
        frame_count: 375,
        has_original_backup: false,
        issue_ranges: [{ start_s: 11.4, end_s: 12.5, frame_count: 12, reason: "out of reach" }],
        ik_mode: "trajectory-opt",
        playback: null,
      });
    }
    return json({});
  }),
};

vi.mock("react-router-dom", () => ({
  Link: ({ children, to }: { children: React.ReactNode; to: string }) => <a href={to}>{children}</a>,
  useNavigate: () => vi.fn(),
}));
vi.mock("@/contexts/ApiContext", () => ({ useApi: () => stableApi }));
vi.mock("@/components/UrdfViewer", () => ({ default: () => <div data-testid="urdf-mock" /> }));
vi.mock("./MocopiCameraSettings", () => ({
  __esModule: true,
  default: () => <div data-testid="camera-settings-mock" />,
  CameraQuality: () => null,
}));
vi.mock("./TablePivotWizard", () => ({ default: () => null }));
vi.mock("./TrackingStudioPanel", () => ({
  default: () => <div id="tracking-studio-panel" data-testid="tracking-studio-mock">AprilTag · 6軸IMU · 新7軸IK 統合スタジオ</div>,
}));
vi.mock("./HardwareReplayDialog", () => ({ default: () => null }));
vi.mock("@/components/ui/PortDetectionModal", () => ({ default: () => null }));

afterEach(() => {
  document.body.innerHTML = "";
  localStorage.clear();
});

test("hides Tracking Studio on open, defaults IK mode to trajectory-opt, labels settings in Japanese, and opens Episode Editor on rejected take", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  localStorage.setItem("lelab.mocopi.session", "sess1");
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);

  try {
    await act(async () => {
      root.render(<MocopiRecording />);
    });

    // Studio is hidden on initial render
    expect(host.querySelector('[data-testid="tracking-studio-mock"]')).toBeNull();

    // Default IK mode is trajectory-opt
    const ikSelect = [...host.querySelectorAll("label")].find(l => l.textContent?.includes("IK mode"))?.querySelector("select");
    expect(ikSelect?.value).toBe("trajectory-opt");

    // Japanese labels sit beside Recording settings and Progress headings
    expect(host.textContent).toContain("Recording settings（録画設定）");
    expect(host.textContent).toContain("Voice/Beep cues（環境リセット・開始音声合図）");
    expect(host.textContent).toContain("ACT 学習用変換（CAD 角度 → 実機 Follower モーター角）");
    expect(host.textContent).toContain("Episode progress（収録進捗）");
    expect(host.textContent).toContain("Episode review（エピソード確認・編集・再生）");

    // Toggle Tracking Studio open via header button
    const studioBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("AprilTag・IMU・新IK スタジオ"),
    );
    expect(studioBtn).toBeDefined();
    await act(async () => {
      studioBtn!.click();
    });
    expect(host.querySelector('[data-testid="tracking-studio-mock"]')).not.toBeNull();

    // Rejected take can be opened directly in the Episode Editor
    const editBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("エピソードを編集（カット/保存）"),
    );
    expect(editBtn).toBeDefined();
    await act(async () => {
      editBtn!.click();
    });
    expect(host.textContent).toContain("エピソード編集（動画カット・保存区間エディタ）");
  } finally {
    vi.useRealTimers();
    act(() => root.unmount());
  }
});

test("compares IK solvers side by side, adopts winning solver, and exports dataset with follower mapping", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  vi.stubGlobal("ResizeObserver", class { observe() {} unobserve() {} disconnect() {} });
  localStorage.setItem("lelab.mocopi.session", "sess1");

  const posted: { url: string; body: unknown }[] = [];
  const compareView = {
    attempt: 0,
    fps: 30,
    time_s: [0, 0.0333, 0.0667],
    active_sides: ["right"],
    video: null,
    modes: {
      "trajectory-opt": {
        blocking_frames: [],
        collision_counts: [0, 0, 0],
        joints_deg: Array(3).fill(Array(16).fill(0)),
        series: {
          right: {
            tcp_pos_err_mm: [1.1, 1.2, 1.0],
            tcp_ori_err_deg: [0.5, 0.6, 0.5],
            upper_arm_err_deg: [2.0, 2.0, 2.0],
            max_joint_vel_deg_s: [0, 12.0, 14.0],
          },
        },
      },
      "temporal-7dof": {
        blocking_frames: [],
        collision_counts: [0, 0, 0],
        joints_deg: Array(3).fill(Array(16).fill(1)),
        series: {
          right: {
            tcp_pos_err_mm: [1.5, 1.4, 1.3],
            tcp_ori_err_deg: [0.8, 0.9, 0.7],
            upper_arm_err_deg: [2.5, 2.4, 2.3],
            max_joint_vel_deg_s: [0, 18.0, 19.0],
          },
        },
      },
    },
  };
  const compareJobResult = {
    attempt: 0,
    plot: "comparison/summary.png",
    compare_view_file: "comparison/compare_view.json",
    files: ["comparison/summary.png", "comparison/compare_view.json"],
    metrics: {
      "trajectory-opt": {
        arms: { right: { position_error_m: { rmse: 0.001, p95: 0.0015 }, orientation_error_deg: { rmse: 0.5 }, success_rate: 1, velocity_deg_s: { p95: 14 }, jerk_deg_s3: { p95: 50 } } },
        collision_rate: 0,
        blocking_frames: 0,
      },
      "temporal-7dof": {
        arms: { right: { position_error_m: { rmse: 0.0014, p95: 0.0018 }, orientation_error_deg: { rmse: 0.8 }, success_rate: 1, velocity_deg_s: { p95: 19 }, jerk_deg_s3: { p95: 80 } } },
        collision_rate: 0,
        blocking_frames: 0,
      },
    },
  };

  let comparePolls = 0;
  vi.mocked(stableApi.fetchWithHeaders).mockImplementation(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = String(input);
    const json = (data: unknown) =>
      new Response(JSON.stringify(data), { status: 200, headers: { "Content-Type": "application/json" } });
    if (init?.method === "POST" && init.body) {
      posted.push({ url, body: JSON.parse(String(init.body)) });
    }
    if (url.endsWith("/mocopi-recording/sessions")) {
      return json([{ id: "sess1", phase: "stopped", saved_episodes: 1, settings: { repo_id: "local/hg", task: "Pick", fps: 30, mode: "human-gripper" } }]);
    }
    if (url.endsWith("/mocopi-recording/calibrations")) return json([]);
    if (url.endsWith("/mocopi-recording/follower-export/options")) {
      return json({
        mappings: [{ name: "dual_scorpion_follower_2026_1026-mapping.yaml", path: "/m.yaml", verified: true }],
        limits: [],
        kinematic_datasets: [],
      });
    }
    if (url.endsWith("/mocopi-recording/serial-ports")) return json({ ports: [], by_id: {} });
    if (url.endsWith("/mocopi-recording/sessions/sess1")) {
      return json({
        id: "sess1",
        current_phase: "stopped",
        recording_active: false,
        current_episode: 1,
        total_episodes: 1,
        attempted_episodes: 1,
        saved_episodes: 1,
        converted_episodes: 0,
        rejected_episodes: 0,
        failed_episodes: 0,
        remaining_s: null,
        phase_elapsed_seconds: 0,
        reference_index: 0,
        reference_required: 0,
        error: null,
        disk_free_bytes: 1e11,
        preview: {},
        device_status: {},
        dataset: null,
        settings: { repo_id: "local/hg", task: "Pick cube", fps: 30, mode: "human-gripper", calibration: "cal.json", reference_points: [] },
        episodes: [{ attempt: 0, status: "accepted", raw: "/tmp/sess1/attempt-0000/raw", duration_s: 3.0, frame_count: 90, quality: { passes: true }, reference: { pose: "neutral" } }],
      });
    }
    if (url.endsWith("/evaluation/run")) return json({ id: "0123456789abcdef0123456789abcdef", status: "running" });
    if (url.endsWith("/jobs/0123456789abcdef0123456789abcdef")) {
      comparePolls += 1;
      if (comparePolls === 1) {
        return json({
          status: "running",
          kind: "evaluation-compare",
          attempt: 0,
          progress: {
            attempt: 0,
            step: 1,
            total: 2,
            current_mode: "temporal-7dof",
            completed_modes: ["trajectory-opt"],
            modes: ["trajectory-opt", "temporal-7dof"],
            stage: "solving",
            elapsed_s: 12.3,
          },
        });
      }
      return json({ status: "completed", result: compareJobResult });
    }
    if (url.endsWith("/files/comparison/compare_view.json")) {
      return json(compareView);
    }
    if (url.endsWith("/editor")) {
      return json({
        attempt: 0,
        status: "accepted",
        task: "Pick cube",
        fps: 30,
        duration_s: 3.0,
        frame_count: 90,
        has_original_backup: false,
        issue_ranges: [{ start_s: 2.5, end_s: 3.0, frame_count: 15, reason: "out of reach" }],
        ik_mode: "trajectory-opt",
        playback: null,
      });
    }
    if (url.endsWith("/editor/save")) {
      return json({
        status: "edited",
        attempt: 0,
        ik_passed: true,
        ik_error: null,
        editor: {
          attempt: 0,
          status: "accepted",
          task: "Pick cube",
          fps: 30,
          duration_s: 2.0,
          frame_count: 60,
          has_original_backup: true,
          issue_ranges: [],
          ik_mode: "trajectory-opt",
          playback: null,
        },
        session: {
          id: "sess1",
          current_phase: "stopped",
          recording_active: false,
          current_episode: 1,
          total_episodes: 1,
          attempted_episodes: 1,
          saved_episodes: 1,
          converted_episodes: 0,
          rejected_episodes: 0,
          failed_episodes: 0,
          remaining_s: null,
          phase_elapsed_seconds: 0,
          reference_index: 0,
          reference_required: 0,
          error: null,
          disk_free_bytes: 1e11,
          preview: {},
          device_status: {},
          dataset: null,
          settings: { repo_id: "local/hg", task: "Pick cube", fps: 30, mode: "human-gripper", calibration: "cal.json", reference_points: [] },
          episodes: [{ attempt: 0, status: "accepted", raw: "/tmp/sess1/attempt-0000/raw", duration_s: 2.0, frame_count: 60, edited: true, quality: { passes: true }, reference: { pose: "neutral" } }],
        },
      });
    }
    if (url.endsWith("/rebuild/dataset")) return json({ id: "fedcba9876543210fedcba9876543210", status: "running" });
    if (url.endsWith("/jobs/fedcba9876543210fedcba9876543210")) {
      return json({
        status: "completed",
        result: {
          repo_id: "local/hg-temporal-7dof",
          episodes: 1,
          ik_mode: "temporal-7dof",
          follower_export: { kind: "follower-export", exported_repo_id: "local/hg-temporal-7dof-follower", robot_type: "dual_scorpion_follower", episodes: 1, cameras: { head: "observation.images.head" }, initial_pose: {} },
        },
      });
    }
    return json({});
  });

  vi.useFakeTimers();
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  try {
    await act(async () => {
      root.render(<MocopiRecording />);
    });

    const compareBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("各 IK 手法を比較（3D SIM ＋ グラフ）"),
    );
    expect(compareBtn).toBeDefined();
    await act(async () => {
      compareBtn!.click();
    });
    expect(posted.some(p => p.url.endsWith("/evaluation/run") && (p.body as { include_temporal?: boolean }).include_temporal === true)).toBe(true);

    await act(async () => {
      await vi.advanceTimersByTimeAsync(500);
    });
    expect(host.textContent).toContain("IK 並列比較を実行中");
    expect(host.textContent).toContain("1 / 2 完了");
    expect(host.textContent).toContain("temporal-7dof を計算中");

    await act(async () => {
      await vi.advanceTimersByTimeAsync(500);
    });
    await act(async () => {
      await Promise.resolve();
      await Promise.resolve();
    });

    expect(host.textContent).toContain("各 IK 手法の並列比較（3D SIM ＋ 時系列グラフ）");
    expect(host.textContent).toContain("🏆 ベスト手法（おすすめ）: trajectory-opt");

    // Open Episode Editor from Compare Viewer, save edited cut, and verify Compare auto-refreshes!
    const cutBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("このテイクを動画編集（カット/保存）で修正"),
    );
    expect(cutBtn).toBeDefined();
    await act(async () => {
      cutBtn!.click();
    });
    const saveEditBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("編集を保存"),
    );
    expect(saveEditBtn).toBeDefined();
    const compareCallsBeforeEdit = posted.filter(p => p.url.endsWith("/evaluation/run")).length;
    await act(async () => {
      saveEditBtn!.click();
    });
    const compareCallsAfterEdit = posted.filter(p => p.url.endsWith("/evaluation/run")).length;
    expect(compareCallsAfterEdit).toBe(compareCallsBeforeEdit + 1);
    await act(async () => {
      await vi.advanceTimersByTimeAsync(1000);
    });
    await act(async () => {
      await Promise.resolve();
      await Promise.resolve();
    });

    const adoptBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("この手法 (temporal-7dof) を採用"),
    );
    expect(adoptBtn).toBeDefined();
    await act(async () => {
      adoptBtn!.click();
    });

    const rebuildBtn = [...host.querySelectorAll("button")].find(b =>
      b.textContent?.includes("Rebuild selected takes using temporal-7dof"),
    ) as HTMLButtonElement | undefined;
    expect(rebuildBtn).toBeDefined();
    expect(rebuildBtn?.disabled).toBe(false);
    await act(async () => {
      rebuildBtn!.click();
    });

    const rebuildPost = posted.find(p => p.url.endsWith("/rebuild/dataset"))?.body as Record<string, unknown>;
    expect(rebuildPost).toMatchObject({
      repo_id: "local/hg-temporal-7dof",
      ik_mode: "temporal-7dof",
      attempts: [0],
      follower_output_repo_id: "local/hg-temporal-7dof-follower",
      mapping: "dual_scorpion_follower_2026_1026-mapping.yaml",
    });

    await act(async () => {
      vi.advanceTimersByTime(500);
    });
    expect(host.textContent).toContain("実機 Follower ACT データセット作成完了: local/hg-temporal-7dof-follower");
  } finally {
    vi.useRealTimers();
    act(() => root.unmount());
  }
});

test("provides dataset selector, filters calibration sessions by default, deletes sessions safely, and labels usable episodes cleanly", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  localStorage.setItem("lelab.mocopi.session", "a".repeat(32));
  const confirmSpy = vi.spyOn(window, "confirm").mockReturnValue(true);
  const calls: { url: string; method: string }[] = [];

  vi.mocked(stableApi.fetchWithHeaders).mockImplementation(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = String(input);
    const method = init?.method ?? "GET";
    calls.push({ url, method });
    const json = (data: unknown) =>
      new Response(JSON.stringify(data), { status: 200, headers: { "Content-Type": "application/json" } });
    if (url.endsWith("/mocopi-recording/sessions")) {
      return json([
        {
          id: "a".repeat(32),
          phase: "stopped",
          saved_episodes: 0,
          editable_episodes: 2,
          attempted_episodes: 3,
          converted_episodes: 0,
          rejected_episodes: 3,
          updated_at: 1796714880,
          settings: { repo_id: "syun88/hg-dual_Pick_4", task: "Pick cube", fps: 30, mode: "human-gripper" },
        },
        {
          id: "b".repeat(32),
          phase: "completed",
          saved_episodes: 1,
          editable_episodes: 1,
          attempted_episodes: 1,
          converted_episodes: 0,
          updated_at: 1796714000,
          settings: { repo_id: "local/calibration-raw", task: "Cal", fps: 30, mode: "mocopi", raw_only: true },
        },
      ]);
    }
    if (url.endsWith("/datasets?scope=local")) {
      return json([{ repo_id: "local/exported-cube-v1", last_modified: "2026-12-08T07:00:00Z", private: false, source: "local" }]);
    }
    if (url.endsWith("/mocopi-recording/calibrations")) return json([]);
    if (url.endsWith("/mocopi-recording/follower-export/options")) {
      return json({
        mappings: [{ name: "dual_scorpion_follower_2026_1026-mapping.yaml", path: "/m.yaml", verified: true }],
        limits: [],
        kinematic_datasets: [{ repo_id: "syun88/hg-dual_Pick_3-kin", total_episodes: 2, fps: 30 }],
      });
    }
    if (url.endsWith("/mocopi-recording/serial-ports")) return json({ ports: [], by_id: {} });
    if (url.endsWith("/mocopi-recording/sessions/" + "a".repeat(32)) && method === "GET") {
      return json({
        id: "a".repeat(32),
        current_phase: "stopped",
        recording_active: false,
        current_episode: 1,
        total_episodes: 3,
        attempted_episodes: 3,
        saved_episodes: 0,
        converted_episodes: 0,
        rejected_episodes: 3,
        failed_episodes: 0,
        remaining_s: null,
        phase_elapsed_seconds: 0,
        reference_index: 0,
        reference_required: 0,
        error: null,
        disk_free_bytes: 1e11,
        preview: {},
        device_status: {},
        dataset: null,
        settings: { repo_id: "syun88/hg-dual_Pick_4", task: "Pick cube", fps: 30, mode: "human-gripper", calibration: "cal.json", reference_points: [] },
        episodes: [
          {
            attempt: 0,
            status: "rejected",
            reason: "Synchronization failed for wrist_left (29.5/30 fps, max frame gap 64 ms), mocopi (4 unsynchronized frames)",
            raw: "/tmp/sess/attempt-0000/raw",
            duration_s: 11.2,
            frame_count: 330,
          },
          {
            attempt: 1,
            status: "rejected",
            reason: "Final IK validation failed in 31 frames",
            raw: "/tmp/sess/attempt-0001/raw",
            duration_s: 12.4,
            frame_count: 373,
            quality: { passes: true },
            reference: "ref.json",
            can_retry_ik: true,
          },
          {
            attempt: 2,
            status: "accepted",
            raw: "/tmp/sess/attempt-0002/raw",
            duration_s: 12.6,
            frame_count: 378,
            quality: { passes: true },
            reference: "ref.json",
          },
        ],
      });
    }
    if (url.endsWith("/mocopi-recording/sessions/" + "a".repeat(32)) && method === "DELETE") {
      return json({ deleted: "a".repeat(32) });
    }
    return json({});
  });

  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  try {
    await act(async () => {
      root.render(<MocopiRecording />);
    });

    // Session select shows editable count clearly and hides raw_only calibration takes by default
    const sessionSelect = host.querySelector('select[aria-label="Recover recording"]') as HTMLSelectElement;
    expect(sessionSelect).not.toBeNull();
    expect(sessionSelect.textContent).toContain("有効 2件（要カット/IK編集 2）");
    expect(sessionSelect.textContent).not.toContain("local/calibration-raw");

    // Reveals raw_only calibration takes when toggled on
    const showCalCheckbox = [...host.querySelectorAll("label")].find(l => l.textContent?.includes("calibration-raw"))?.querySelector("input") as HTMLInputElement;
    expect(showCalCheckbox).toBeDefined();
    await act(async () => {
      showCalCheckbox.click();
    });
    expect(sessionSelect.textContent).toContain("local/calibration-raw");

    // Local datasets select lists both kinematic and exported LeRobotDatasets
    const datasetSelect = host.querySelector('select[aria-label="Select local dataset"]') as HTMLSelectElement;
    expect(datasetSelect).not.toBeNull();
    expect(datasetSelect.textContent).toContain("local/exported-cube-v1");
    expect(datasetSelect.textContent).toContain("syun88/hg-dual_Pick_3-kin");

    // Usable attempts appear in chronological order as Episode 1 / Episode 2 (not confusing Take 5..1)
    expect(host.textContent).toContain("Episode 1");
    expect(host.textContent).toContain("Episode 2");
    expect(host.textContent).toContain("要カット/IK編集（IK範囲外 31フレーム）");
    expect(host.textContent).toContain("撮影失敗・除外テイク (1件)");
    expect(host.textContent).not.toContain("Take 3（テイク 3）");

    // Clicking "削除" invokes DELETE /mocopi-recording/sessions/<id>
    const deleteBtn = [...host.querySelectorAll("button")].find(b => b.textContent?.trim() === "削除");
    expect(deleteBtn).toBeDefined();
    await act(async () => {
      deleteBtn!.click();
    });
    expect(calls.some(c => c.method === "DELETE" && c.url.endsWith("/mocopi-recording/sessions/" + "a".repeat(32)))).toBe(true);
  } finally {
    confirmSpy.mockRestore();
    act(() => root.unmount());
  }
});

test("shows startup camera unavailable error inline inside Episode progress with guidance", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  localStorage.setItem("lelab.mocopi.session", "c".repeat(32));
  vi.mocked(stableApi.fetchWithHeaders).mockImplementation(async (input: RequestInfo | URL) => {
    const url = String(input);
    const json = (data: unknown) =>
      new Response(JSON.stringify(data), { status: 200, headers: { "Content-Type": "application/json" } });
    if (url.endsWith("/mocopi-recording/sessions/" + "c".repeat(32))) {
      return json({
        id: "c".repeat(32),
        current_phase: "failed",
        recording_active: false,
        current_episode: 1,
        total_episodes: 3,
        attempted_episodes: 0,
        saved_episodes: 0,
        converted_episodes: 0,
        rejected_episodes: 0,
        failed_episodes: 0,
        remaining_s: null,
        phase_elapsed_seconds: 0,
        reference_index: 0,
        reference_required: 0,
        error: "wrist_left: Camera is unavailable: /dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.2.4:1.0-video-index0",
        disk_free_bytes: 12.6e9,
        preview: {},
        device_status: {},
        dataset: null,
        settings: { repo_id: "syun88/hg-dual_Pick_5", task: "Pick cube", fps: 30, mode: "human-gripper", reference_points: [] },
        episodes: [],
      });
    }
    if (url.endsWith("/mocopi-recording/sessions") || url.endsWith("/mocopi-recording/calibrations") || url.endsWith("/datasets?scope=local")) {
      return json([]);
    }
    return json({});
  });

  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  try {
    await act(async () => {
      root.render(<MocopiRecording />);
    });
    expect(host.textContent).toContain("デバイス初期化エラー: wrist_left: Camera is unavailable:");
    expect(host.textContent).toContain("Physical cameras（物理カメラ設定）");
  } finally {
    act(() => root.unmount());
  }
});
