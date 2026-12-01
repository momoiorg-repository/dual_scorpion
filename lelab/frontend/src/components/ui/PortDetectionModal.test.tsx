// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import { ApiProvider } from "@/contexts/ApiContext";
import PortDetectionModal from "./PortDetectionModal";

test("keeps the existing follower detection and save flow", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const port = "/dev/ttyACM0";
  const fetchMock = vi.fn()
    .mockResolvedValueOnce(Response.json({ status: "success", data: { ports_before: [port] } }))
    .mockResolvedValueOnce(Response.json({ status: "success", port }))
    .mockResolvedValueOnce(Response.json({ status: "success" }));
  vi.stubGlobal("fetch", fetchMock);
  vi.useFakeTimers();
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const onDetected = vi.fn();
  const onOpenChange = vi.fn();
  try {
    await act(async () => root.render(<ApiProvider>
      <PortDetectionModal open robotType="follower" onOpenChange={onOpenChange} onPortDetected={onDetected} />
    </ApiProvider>));
    expect(fetchMock.mock.calls.map(([url, options]) => [new URL(url).pathname, JSON.parse(options.body)])).toEqual([
      ["/start-port-detection", { robot_type: "follower" }],
      ["/detect-port-after-disconnect", { ports_before: [port] }],
      ["/save-robot-port", { robot_type: "follower", port }],
    ]);
    await act(async () => { await vi.advanceTimersByTimeAsync(2000); });
    expect(onDetected).toHaveBeenCalledWith(port);
    expect(onOpenChange).toHaveBeenCalledWith(false);
  } finally {
    await act(async () => root.unmount());
    host.remove();
    vi.useRealTimers();
    vi.unstubAllGlobals();
  }
});
