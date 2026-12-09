// @vitest-environment jsdom
import { act, useCallback, useState } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import type { ManagedCamera, ManagedCameraRole } from "@/lib/cameraConfig";
import MocopiCameraSettings from "./MocopiCameraSettings";

type Cameras = Record<ManagedCameraRole, ManagedCamera>;
const defaults: ManagedCamera = {
  device: "", name: "", enabled: true, width: 640, height: 480, fps: 30, fourcc: "MJPG", rotation: 0,
};
const initial: Cameras = {
  head: defaults, wrist_left: { ...defaults, enabled: false }, wrist_right: { ...defaults, enabled: false },
};
const camera = (index: number, port: string, name = "Innomaker", hardware_id = "0c45/6366/SN0001") => ({
  device: `/dev/v4l/by-path/${port}-video-index0`, node: `/dev/video${index}`, aliases: [], index,
  name, physical_id: port, hardware_id, capture: true,
});
const left = camera(2, "usb-3");
const right = camera(0, "usb-1");
const head = camera(6, "usb-4", "C270", "046d/0825/unique");
const catalog = [left, right, head, { ...camera(3, "usb-3-metadata"), capture: false }];

let root: Root;
let container: HTMLDivElement;
beforeEach(() => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  container = document.createElement("div");
  root = createRoot(container);
});
afterEach(() => act(() => root.unmount()));

function mockApi(devices = catalog) {
  return vi.fn(async (path: string, _body?: unknown) => {
    if (path.endsWith("/devices")) return {
      devices, defaults: { head: { ...defaults, device: left.node, preferred_device_name: "C270" } },
    };
    if (path.endsWith("/previews")) return {
      devices: devices.filter(item => item.capture),
      previews: Object.fromEntries(devices.map(item => [item.device, { image: `frame-${item.index}` }])),
    };
    if (path.endsWith("/test")) return { id: "camera-test" };
    if (path.endsWith("/jobs/camera-test")) return { status: "completed", result: { cameras: {}, images: {} } };
    throw new Error(`Unexpected request ${path}`);
  });
}

function Harness({ api, settings = initial }: { api: ReturnType<typeof mockApi>; settings?: Cameras }) {
  const [cameras, setCameras] = useState(settings);
  const seed = useCallback((updates: Partial<Cameras>, overwrite: boolean) => {
    setCameras(old => ({
      ...old,
      ...Object.fromEntries(Object.entries(updates).filter(([role]) => overwrite || !old[role as ManagedCameraRole].device)),
    }));
  }, []);
  const onBusy = useCallback(() => {}, []);
  const request = useCallback(async <T,>(path: string, body?: unknown) => await api(path, body) as T, [api]);
  return <MocopiCameraSettings cameras={cameras} api={request} seed={seed} fake={false} fps={30} onBusy={onBusy}
    change={(role, value) => setCameras(old => ({ ...old, [role]: value }))} />;
}

function click(label: string) {
  const button = [...container.querySelectorAll("button")].find(item =>
    item.textContent?.trim() === label || item.getAttribute("aria-label") === label,
  );
  expect(button).toBeDefined();
  return act(async () => { button!.click(); });
}

test("assigns cameras from their previews and tests each selected USB port once", async () => {
  const api = mockApi();
  await act(async () => { root.render(<Harness api={api} />); });
  await click("映像でカメラを選ぶ");
  expect([...container.querySelectorAll("img")].map(image => image.alt)).toEqual([
    "Innomaker · video0 のプレビュー", "Innomaker · video2 のプレビュー", "C270 · video6 のプレビュー",
  ]);
  expect(container.querySelector('input[list^="physical-cameras"]')).toBeNull();
  await click("Innomaker · video2 を Left Wrist に設定");
  await click("Innomaker · video0 を Right Wrist に設定");
  await click("Test enabled cameras together");
  expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/test$/), expect.objectContaining({ cameras: {
    head: expect.objectContaining({ device: head.device, enabled: true }),
    wrist_left: expect.objectContaining({ device: left.device, enabled: true, physical_id: left.physical_id }),
    wrist_right: expect.objectContaining({ device: right.device, enabled: true, physical_id: right.physical_id }),
  } }));
  await click("Innomaker · video2 を Right Wrist に設定");
  const leftField = [...container.querySelectorAll("select")].find(item => item.parentElement?.textContent?.startsWith("Left wrist camera"));
  expect(leftField?.value).toBe("off");
});

test("restores the verified USB port when a saved video number now belongs to the other camera", async () => {
  const api = mockApi([camera(7, left.physical_id), camera(2, right.physical_id)]);
  const settings: Cameras = { ...initial, head: { ...defaults, enabled: false, device: "disabled" }, wrist_left: {
    ...defaults, device: left.node, physical_id: left.physical_id, hardware_id: left.hardware_id, rotation: 90,
  } };
  await act(async () => { root.render(<Harness api={api} settings={settings} />); });
  await click("Test enabled cameras together");
  expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/test$/), expect.objectContaining({ cameras: expect.objectContaining({
    wrist_left: expect.objectContaining({ device: left.device, rotation: 90 }),
  }) }));
});
