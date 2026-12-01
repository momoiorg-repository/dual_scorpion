// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import { ApiProvider } from "@/contexts/ApiContext";
import HumanGripperSetupDialog from "./HumanGripperSetupDialog";

async function withGripperDialog(fetchMock: typeof fetch, verify: (dialog: HTMLElement) => Promise<void>) {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  vi.stubGlobal("fetch", fetchMock);
  const host = document.createElement("div");
  document.body.append(host);
  const root = createRoot(host);

  try {
    await act(async () => {
      root.render(<ApiProvider><HumanGripperSetupDialog /></ApiProvider>);
    });
    await act(async () => host.querySelector("button")!.click());
    const dialog = document.querySelector<HTMLElement>('[role="dialog"]')!;
    await verify(dialog);
  } finally {
    await act(async () => root.unmount());
    host.remove();
    vi.unstubAllGlobals();
  }
}

async function selectGripper(dialog: HTMLElement, name: string) {
  await act(async () => {
    for (const [id, value] of [
      ["human-gripper-name", name],
      ["human-gripper-port", "/dev/ttyACM1"],
    ]) {
      const select = dialog.querySelector<HTMLSelectElement>(`#${id}`)!;
      select.value = value;
      select.dispatchEvent(new Event("change", { bubbles: true }));
    }
  });
}

test("writes the selected gripper settings only when submitted", async () => {
  const fetchMock = vi.fn()
    .mockResolvedValueOnce(Response.json({ status: "success", ports: ["/dev/tty0", "/dev/ttyACM1"] }))
    .mockResolvedValueOnce(Response.json({ name: "HumanGripper_R", motor_id: 1, baudrate: 1_000_000 }));

  await withGripperDialog(fetchMock, async (dialog) => {
    const submit = dialog.querySelector<HTMLButtonElement>('button[type="submit"]')!;
    expect(submit.disabled).toBe(true);
    expect(dialog.querySelector('option[value="/dev/tty0"]')).toBeNull();

    await selectGripper(dialog, "HumanGripper_R");
    expect(fetchMock).toHaveBeenCalledTimes(1);
    expect(submit.disabled).toBe(false);
    await act(async () => submit.click());

    expect(fetchMock).toHaveBeenCalledWith(
      expect.stringMatching(/\/setup-human-gripper$/),
      expect.objectContaining({
        method: "POST",
        body: JSON.stringify({ name: "HumanGripper_R", port: "/dev/ttyACM1", model: "sts3215", motor_id: 1 }),
      }),
    );
    expect(dialog.querySelector('[role="status"]')?.textContent).toContain("HumanGripper_R set to motor ID 1");
  });
});

test("finds the selected gripper by unplugging and uses its new port after reconnecting", async () => {
  const previous = "/dev/ttyACM1";
  const reconnected = "/dev/ttyACM2";
  const other = "/dev/ttyUSB0";
  let connectedPorts = [other, previous];
  let polls = 0;
  const fetchMock = vi.fn(async (input: RequestInfo | URL, options?: RequestInit) => {
    const path = new URL(String(input)).pathname;
    if (path === "/available-ports") {
      return Response.json({ status: "success", ports: ["/dev/tty", "/dev/tty0", "/dev/ttyprintk", ...connectedPorts] });
    }
    expect(path).toBe("/detect-port-after-disconnect");
    expect(JSON.parse(String(options?.body)).ports_before).toEqual([other, previous]);
    if (polls++ === 0) return Response.json({ detail: "Timed out waiting" }, { status: 408 });
    connectedPorts = [other];
    return Response.json({ status: "success", port: previous });
  });

  vi.useFakeTimers();
  try {
    await withGripperDialog(fetchMock, async (dialog) => {
      await selectGripper(dialog, "HumanGripper_R");
      const find = Array.from(dialog.querySelectorAll("button")).find((button) => button.textContent === "Find port")!;
      await act(async () => find.click());
      const detection = [...document.querySelectorAll('[role="dialog"]')].at(-1)!;
      expect(detection.textContent).toContain("Reconnect HumanGripper_R");
      expect(dialog.querySelector<HTMLButtonElement>('button[type="submit"]')?.disabled).toBe(true);
      expect(polls).toBe(2);

      connectedPorts = [other, reconnected];
      await act(async () => { await vi.advanceTimersByTimeAsync(400); });
      expect(detection.textContent).toContain(reconnected);
      await act(async () => { await vi.advanceTimersByTimeAsync(2000); });
      const select = dialog.querySelector<HTMLSelectElement>("#human-gripper-port")!;
      expect(select.value).toBe(reconnected);
      expect(select.querySelector(`option[value="${previous}"]`)).toBeNull();
      expect(document.querySelectorAll('[role="dialog"]')).toHaveLength(1);
      expect(fetchMock.mock.calls.map(([url]) => new URL(String(url)).pathname)).not.toContain("/save-robot-port");
    });
  } finally {
    vi.useRealTimers();
  }
});

test("captures three gripper positions through the calibration session", async () => {
  const prompts = ["Hold the gripper halfway open", "Fully close the gripper", "Fully open the gripper"];
  const captured: number[] = [];
  const fetchMock = vi.fn(async (input: RequestInfo | URL) => {
    const url = new URL(String(input));
    if (url.pathname === "/available-ports") {
      return Response.json({ status: "success", ports: ["/dev/ttyACM1"] });
    }
    if (url.pathname === "/start-human-gripper-calibration") {
      return Response.json({ session_id: "calibration-session" });
    }
    if (url.pathname === "/complete-calibration-step") {
      expect(url.searchParams.get("session_id")).toBe("calibration-session");
      captured.push(Number(url.searchParams.get("step")));
      return Response.json({ success: true });
    }
    expect(url.pathname).toBe("/calibration-status");
    const active = captured.length < prompts.length;
    return Response.json({
      session_id: "calibration-session",
      calibration_active: active,
      status: active ? "waiting" : "completed",
      message: active ? prompts[captured.length] : "Calibration saved to HumanGripper_L.json",
      step: captured.length + 1,
      total_steps: prompts.length,
    });
  });

  vi.useFakeTimers();
  try {
    await withGripperDialog(fetchMock, async (dialog) => {
      await selectGripper(dialog, "HumanGripper_L");
      await act(async () => dialog.querySelector<HTMLButtonElement>('button[value="calibrate"]')!.click());
      for (const [index, prompt] of prompts.entries()) {
        expect(dialog.querySelector('[role="status"]')?.textContent).toContain(prompt);
        expect(captured).toHaveLength(index);
        const label = index === 2 ? "Save Calibration" : "Capture Position";
        const button = Array.from(dialog.querySelectorAll("button")).find((entry) => entry.textContent === label);
        await act(async () => button!.click());
        await act(async () => { await vi.advanceTimersByTimeAsync(400); });
      }
      expect(captured).toEqual([1, 2, 3]);
      expect(dialog.querySelector('[role="status"]')?.textContent).toContain("HumanGripper_L.json");
    });
  } finally {
    vi.useRealTimers();
  }
});
