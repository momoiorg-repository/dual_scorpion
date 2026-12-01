// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import HardwareReplayDialog from "./HardwareReplayDialog";

test("opens offline review without starting motion and requires manual confirmation", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.createElement("div");
  document.body.append(host);
  const root = createRoot(host);
  const request = vi.fn(async (path: string) => {
    if (path.endsWith("/serial-ports")) return { ports: [] };
    if (path.endsWith("/preflight")) return { id: "preflight-id" };
    return { status: "completed", result: { replay_status: "offline_checks_passed" } };
  });
  const api = async <T,>(path: string, _body?: unknown): Promise<T> => await request(path) as T;
  const button = (label: string) => [...document.body.querySelectorAll("button")]
    .find(item => item.textContent?.trim() === label);
  try {
    await act(async () => {
      root.render(<HardwareReplayDialog api={api} baseUrl="" session="test" attempt={3} close={() => {}} />);
    });
    expect(request.mock.calls.map(([path]) => path)).toEqual(["/mocopi-recording/serial-ports"]);
    expect(button("実機再生を開始")).toBeUndefined();
    await act(async () => { button("オフライン事前検証")?.click(); });
    expect(request).toHaveBeenCalledWith("/mocopi-recording/sessions/test/hardware/preflight");
    expect(button("実機再生を開始")?.disabled).toBe(true);
    expect(request.mock.calls.some(([path]) => path.endsWith("/hardware/start"))).toBe(false);
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});
