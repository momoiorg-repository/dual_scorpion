// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import MocopiTakePlayback from "./MocopiTakePlayback";

vi.mock("@/components/UrdfViewer", () => ({
  default: ({ recordedFrame }: { recordedFrame: { joints: Record<string, number> } }) =>
    <span data-testid="right-joint">{recordedFrame.joints.joint0_R}</span>,
}));

test.each([false, true])("keeps the compared frame when calibration starts adjusted = %s", async (adjusted) => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.createElement("div");
  const root = createRoot(host);
  const api = vi.fn(async (_path: string, body?: unknown) => {
    const manual = Boolean((body as { calibration?: string })?.calibration);
    return {
      video_id: "same-cameras",
      fps: 10,
      frames: 2,
      motion: {
        mode: "hand-6dof",
        joints_deg: [Array(16).fill(0), Array(16).fill(manual ? 45 : 90)],
        blocking_frames: manual ? [] : [1],
      },
    };
  });
  const request = async <T,>(path: string, body?: unknown) => await api(path, body) as T;
  try {
    await act(async () => {
      root.render(<MocopiTakePlayback api={request} baseUrl="http://localhost:8000" path="/playback"
        calibrations={[{ path: "manual.json", label: "別の校正" }]}
        initialCalibration={adjusted ? "manual.json" : ""} />);
    });
    const video = host.querySelector("video")!;
    video.pause = vi.fn();
    await act(async () => {
      video.currentTime = 0.1;
      video.dispatchEvent(new Event("seeked"));
    });
    expect(Number(host.querySelector('[data-testid="right-joint"]')?.textContent))
      .toBeCloseTo(Math.PI / (adjusted ? 4 : 2));
    expect(host.textContent?.includes("IK 基準外")).toBe(!adjusted);

    const select = host.querySelector("select")!;
    await act(async () => {
      select.value = adjusted ? "" : "manual.json";
      select.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(api).toHaveBeenLastCalledWith("/playback", { calibration: adjusted ? null : "manual.json" });
    expect(host.querySelector("video")).toBe(video);
    expect(video.currentTime).toBe(0.1);
    expect(Number(host.querySelector('[data-testid="right-joint"]')?.textContent))
      .toBeCloseTo(Math.PI / (adjusted ? 2 : 4));
    expect(host.textContent?.includes("IK 基準外")).toBe(adjusted);
  } finally {
    act(() => root.unmount());
  }
});
