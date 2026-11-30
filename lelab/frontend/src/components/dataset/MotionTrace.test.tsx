// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import type { ReactNode } from "react";
import { ApiProvider } from "@/contexts/ApiContext";
import MotionTrace from "./MotionTrace";

vi.mock("recharts", () => ({
  ResponsiveContainer: ({ children }: { children: ReactNode }) => <div>{children}</div>,
  LineChart: ({ children }: { children: ReactNode }) => <div>{children}</div>,
  Line: ({ dataKey, name }: { dataKey: string; name: string }) => <div data-series={dataKey}>{name}</div>,
  XAxis: ({ dataKey }: { dataKey: string }) => <div data-axis={dataKey} />,
  YAxis: () => null,
  Tooltip: () => null,
  Legend: () => null,
  ReferenceLine: () => null,
}));

test("renders every numeric channel with a distinct key and a time axis", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const fetcher = vi.fn(async (_url: string) => Response.json({ success: true, groups: [{
    feature: "action", unit: "deg",
    series: ["left_joint0.pos", "right_joint0.pos", "left_gripper.pos"].map((name, index) => ({
      name, id: `channel_${index}`,
    })),
    samples: [
      { frame: 0, time_s: 0, channel_0: 0, channel_1: 2, channel_2: 3 },
      { frame: 1, time_s: 0.03, channel_0: 2, channel_1: 0, channel_2: 3 },
      { frame: 2, time_s: 0.07, channel_0: 0, channel_1: 1, channel_2: 5 },
    ],
  }] }));
  vi.stubGlobal("fetch", fetcher);
  const host = document.createElement("div");
  const root = createRoot(host);
  try {
    await act(async () => root.render(
      <ApiProvider><MotionTrace repoId="local/synthetic" episodeIndex={0} currentFrame={0} onSeekFrame={() => {}} /></ApiProvider>,
    ));
    expect(String(fetcher.mock.calls[0]?.[0])).toContain("channels=true");
    expect(Array.from(host.querySelectorAll("[data-series]"), (node) => node.textContent)).toEqual([
      "left_joint0.pos", "right_joint0.pos", "left_gripper.pos",
    ]);
    expect(host.querySelector('[data-axis="time_s"]')).not.toBeNull();
  } finally {
    await act(async () => root.unmount());
    vi.unstubAllGlobals();
  }
});
