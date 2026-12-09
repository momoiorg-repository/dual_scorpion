// @vitest-environment jsdom
import React, { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import EpisodeViewer from "./EpisodeViewer";
import { EpisodeDetail } from "@/lib/datasetApi";

vi.mock("@/contexts/ApiContext", () => ({
  useApi: () => ({ baseUrl: "http://localhost:8000" }),
}));
vi.mock("./FilmStrip", () => ({ default: () => null }));
vi.mock("./MotionTrace", () => ({ default: () => null }));
vi.mock("./ReplayButton", () => ({ default: () => <button type="button" data-testid="replay-btn-mock">Play on robot（実機再生）</button> }));
vi.mock("@/components/UrdfViewer", () => ({ default: () => <div data-testid="sim-urdf" /> }));
vi.mock("@/components/recording/HardwareReplayDialog", () => ({
  default: ({ session, attempt }: { session: string; attempt: number | null }) =>
    attempt !== null ? <div data-testid="hw-dialog-mock">{`${session}:${attempt}`}</div> : null,
}));

test.each([0, 4])("playback loops at file end with an episode offset of %s seconds", async (offset) => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.createElement("div");
  const root = createRoot(host);
  const detail: EpisodeDetail = {
    success: true, repo_id: "owner/demo", episode_index: 1,
    length: 10, duration_s: 1, tasks: [], fps: 10, robot_type: "test",
    cameras: [{ name: "top", chunk: 0, file_index: 0,
      from_timestamp: offset, to_timestamp: offset + 1 }],
    prev_episode: 0, next_episode: null, total_episodes: 2,
  };
  act(() => root.render(<EpisodeViewer repoId="owner/demo" detail={detail} onNavigate={() => {}} />));
  const video = host.querySelector("video")!;
  let paused = false;
  let ended = false;
  Object.defineProperties(video, {
    paused: { get: () => paused },
    ended: { get: () => ended },
  });
  video.play = vi.fn(async () => { paused = false; });
  try {
    act(() => video.dispatchEvent(new Event("play")));
    // At natural EOF the browser is already paused when timeupdate runs,
    // then delivers pause and ended. Seeking alone does not resume playback.
    paused = true;
    ended = true;
    video.currentTime = offset + 1;
    await act(async () => {
      for (const type of ["timeupdate", "pause", "ended"]) {
        video.dispatchEvent(new Event(type));
      }
    });
    expect(video.currentTime).toBe(offset);
    expect(paused).toBe(false);
  } finally {
    act(() => root.unmount());
  }
});

test("exposes Dataset SIM Replay (MuJoCo) and Real Robot Replay for dual_scorpion_kinematic datasets", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const originalFetch = globalThis.fetch;
  globalThis.fetch = vi.fn(async (input: RequestInfo | URL) => {
    const url = String(input);
    const json = (data: unknown) =>
      new Response(JSON.stringify(data), { status: 200, headers: { "Content-Type": "application/json" } });
    if (url.endsWith("/dataset-sim-replay")) {
      return json({ job_id: "a".repeat(32), status: "running" });
    }
    if (url.includes("/dataset-sim-replay/")) {
      return json({
        job_id: "a".repeat(32),
        status: "completed",
        video_url: "/dataset-sim-replay/" + "a".repeat(32) + "/video.mp4",
        result: {
          repo_id: "local/hg",
          episode_index: 0,
          frames: 10,
          fps: 30,
          collision_frames: 0,
          max_joint_step_deg: 2.1,
          max_joint_vel_deg_s: 63.0,
          left_span_xy_mm: 140.5,
          right_span_xy_mm: 15.2,
          has_video: true,
          joint_frames: [{ joints: { joint0_L: 0.1 }, motor_positions: {} }],
        },
      });
    }
    if (url.endsWith("/mocopi-recording/datasets/locate-hardware-source")) {
      return json({ found: true, session_id: "sess-hw", attempt: 2 });
    }
    if (url.includes("/dataset-scorpion-joints")) {
      return json({ frames: [] });
    }
    return json({});
  }) as unknown as typeof fetch;

  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const detail: EpisodeDetail = {
    success: true,
    repo_id: "local/hg",
    episode_index: 0,
    length: 10,
    duration_s: 0.33,
    tasks: ["Pick cube"],
    fps: 30,
    robot_type: "dual_scorpion_kinematic",
    cameras: [{ name: "head", chunk: 0, file_index: 0, from_timestamp: 0, to_timestamp: 0.33 }],
    prev_episode: null,
    next_episode: null,
    total_episodes: 1,
  };

  try {
    await act(async () => {
      root.render(<EpisodeViewer repoId="local/hg" detail={detail} onNavigate={() => {}} />);
    });

    const simBtn = [...host.querySelectorAll("button")].find(b => b.textContent?.includes("SIM 再生"));
    const hwBtn = [...host.querySelectorAll("button")].find(b => b.textContent?.includes("実機再生"));
    expect(simBtn).toBeDefined();
    expect(hwBtn).toBeDefined();

    await act(async () => {
      simBtn!.click();
    });
    await act(async () => {
      await new Promise(resolve => setTimeout(resolve, 420));
    });
    expect(host.textContent).toContain("左TCP移動: 140.5 mm");
    expect(host.textContent).toContain("接触フレーム: 0");

    await act(async () => {
      hwBtn!.click();
    });
    expect(host.querySelector('[data-testid="hw-dialog-mock"]')?.textContent).toBe("sess-hw:2");

    // Also verify dual_scorpion_follower dataset shows Play on robot button when not simulationOnly
    const followerDetail: EpisodeDetail = { ...detail, repo_id: "local/hg-follower", robot_type: "dual_scorpion_follower" };
    await act(async () => {
      root.render(<EpisodeViewer repoId="local/hg-follower" detail={followerDetail} onNavigate={() => {}} />);
    });
    expect(host.querySelector('[data-testid="replay-btn-mock"]')).not.toBeNull();
  } finally {
    act(() => root.unmount());
    host.remove();
    globalThis.fetch = originalFetch;
  }
});
