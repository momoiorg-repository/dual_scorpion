// @vitest-environment jsdom
import { act, type ComponentProps } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import TablePivotWizard from "./TablePivotWizard";

test("guides distinct pivot takes, permits a retake, and hands off the accepted Raw paths", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/calibration-jobs")) return { id: (body as { command: string }).command };
    if (path.endsWith("/cad")) return { status: "completed" };
    return { status: "completed", result: {
      offset_mm: [10, 20, 30], validation: { pivot: { fixed_point_error_m: { p95: 0.003, max: 0.004 } } },
    } };
  });
  const capture = vi.fn<Props["capture"]>();
  const continueCalibration = vi.fn();
  const props: Omit<Props, "status"> = {
    open: true, setOpen: vi.fn(), initialSide: "right", initialReference: "lab-table",
    api: async <T,>(path: string, body?: unknown) => await request(path, body) as T,
    baseUrl: "", blocked: false, captureError: "", stop: vi.fn(), capture, continueCalibration,
  };
  const display = (status: Props["status"]) => act(async () => { root.render(<TablePivotWizard {...props} status={status} />); });
  const click = (label: string) => act(async () => {
    const button = Array.from(document.body.querySelectorAll("button")).find(node => node.textContent === label);
    expect(button?.disabled).toBe(false);
    button?.click();
  });
  const take = (id: string, raw: string, status = "accepted"): NonNullable<Props["status"]> => ({
    id, recording_active: false, current_phase: "completed", remaining_s: null, error: null,
    episodes: [{ raw, status, reason: status === "failed" ? "Camera disconnected" : undefined }],
  });
  try {
    await display(null);
    await click("CADの赤い角を表示");
    expect(document.querySelector("img")?.getAttribute("src")).toContain("/cad/right-contact.png");
    await act(async () => { document.querySelector<HTMLInputElement>("input[type=checkbox]")?.click(); });
    await click("収録へ進む");
    const first = take("first", "/raw/fit");
    capture.mockResolvedValueOnce(first);
    await click("1本目を25秒収録");
    await display({ ...first, recording_active: true, current_phase: "recording", remaining_s: 12 });
    expect(document.body.textContent).toContain("持ち手を前後に傾ける");
    await display(first);
    const failed = take("failed-second", "/raw/failed", "failed");
    capture.mockResolvedValueOnce(failed);
    await click("2本目を25秒収録");
    await display(failed);
    expect(document.querySelector("[role=alert]")?.textContent).toContain("Camera disconnected");
    const second = take("second", "/raw/validation");
    capture.mockResolvedValueOnce(second);
    await click("2本目を25秒収録");
    await display(second);
    await click("2本を比較して判定");
    expect(capture).toHaveBeenCalledWith({ task: "Table pivot right fit", referenceId: "lab-table", seconds: 25 });
    expect(request).toHaveBeenCalledWith("/mocopi-recording/calibration-jobs", {
      command: "pivot", side: "right", fit: "/raw/fit", validation: "/raw/validation",
    });
    expect(document.body.textContent).toContain("検証 P95 3.0 mm");
    await click("次へ · 机の位置と向きを合わせる");
    expect(continueCalibration).toHaveBeenCalledWith("right", "lab-table", "/raw/fit", "/raw/validation");
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});
