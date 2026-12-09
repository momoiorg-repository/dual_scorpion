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
  let firstPivotComparison = true;
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/calibration-jobs")) return { id: (body as { command: string }).command };
    if (path.endsWith("/cad")) return { status: "completed" };
    if (firstPivotComparison) {
      firstPivotComparison = false;
      return { status: "failed", error: "支点の周り 5 mm に 10.6% のフレームしか収まりませんでした。" };
    }
    return { status: "completed", result: {
      offset_mm: [10, 20, 30], validation: { pivot: { fixed_point_error_m: { p95: 0.003, max: 0.004 } } },
    } };
  });
  const capture = vi.fn<Props["capture"]>();
  const continueCalibration = vi.fn();
  const progress = {
    second_axis_deg_target: 4, inlier_percent_target: 70, contact_threshold_mm: 5,
    points: [{ elapsed_s: 1, first_axis_deg: 10, second_axis_deg: 1.5, inlier_percent: null }],
  };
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
    vi.stubGlobal("ResizeObserver", class { observe() {} unobserve() {} disconnect() {} });
    await display(null);
    await click("CADの赤い角を表示");
    expect(document.querySelector("img")?.getAttribute("src")).toContain("/cad/right-contact.png");
    await act(async () => { document.querySelector<HTMLInputElement>("input[type=checkbox]")?.click(); });
    await click("収録へ進む");
    const first = take("first", "/raw/fit");
    capture.mockResolvedValueOnce(first);
    await click("1本目を25秒収録");
    await display({ ...first, recording_active: true, current_phase: "recording", remaining_s: 12, preview: { pivot: progress } });
    expect(document.body.textContent).toContain("持ち手を前後に傾ける");
    expect(document.body.textContent).toContain("2方向目 1.5° · 目安 4°以上");
    expect(document.body.textContent).toContain("支点の一致率 — · 目安 70%以上");
    const updated = { ...progress, points: [...progress.points, {
      elapsed_s: 18, first_axis_deg: 12, second_axis_deg: 5.2, inlier_percent: 42,
    }] };
    await display({ ...first, recording_active: true, current_phase: "recording", remaining_s: 7, preview: { pivot: updated } });
    expect(document.body.textContent).toContain("2方向目 5.2° · 目安 4°以上");
    expect(document.body.textContent).toContain("支点の一致率 42.0% · 目安 70%以上");
    expect(document.body.textContent).toContain("固定指の角が同じ印に当たっているか確認してください。");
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
    expect(document.querySelector("[role=alert]")?.textContent).toContain("10.6%");
    await click("2本を比較して判定");
    expect(capture).toHaveBeenCalledWith({ task: "Table pivot right fit", referenceId: "lab-table", seconds: 25, side: "right" });
    expect(request).toHaveBeenCalledWith("/mocopi-recording/calibration-jobs", {
      command: "pivot", side: "right", fit: "/raw/fit", validation: "/raw/validation",
    });
    expect(document.body.textContent).toContain("検証 P95 3.0 mm");
    await click("次へ · 机の位置と向きを合わせる");
    expect(continueCalibration).toHaveBeenCalledWith("right", "lab-table", "/raw/fit", "/raw/validation");
  } finally {
    act(() => root.unmount());
    host.remove();
    vi.unstubAllGlobals();
  }
});

test("completes stationary touch calibration and applies the generated calibration JSON", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const samples = {
    fit_position: [] as unknown[],
    validation_position: [] as unknown[],
    fit_orientation: [] as unknown[],
    validation_orientation: [] as unknown[],
  };
  const makeStatus = () => ({
    id: "stat-1", active: true, side: "right", reference_id: "lab-stat",
    hz: 50, age_s: 0.02, frames: 25, bones: [0, 10, 18], wrist_mm: [100, 200, 1100], error: null,
    samples: {
      fit_position: [...samples.fit_position],
      validation_position: [...samples.validation_position],
      fit_orientation: [...samples.fit_orientation],
      validation_orientation: [...samples.validation_orientation],
    },
  });
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/stationary-calibration/start")) return makeStatus();
    if (path.endsWith("/stationary-calibration/stat-1/sample")) {
      const req = body as { split: "fit" | "validation"; kind: "position" | "orientation"; index: number };
      const key = `${req.split}_${req.kind}` as keyof typeof samples;
      const entry = { ...req, timestamp_s: 1.0, spread_mm: 1.2, frames: 15 };
      samples[key] = [...samples[key].filter(item => (item as { index: number }).index !== req.index), entry];
      return { sample: entry, status: makeStatus() };
    }
    if (path.endsWith("/stationary-calibration/stat-1/finish")) {
      return {
        calibration_path: "/tmp/jobs/stat-1/calibration.json",
        motor_calibration_path: "/tmp/HumanGripper_R.json",
        calibration: {
          calibration_id: "abc",
          registration: { fit_m: { p95: 0.01, max: 0.012 }, validation_m: { p95: 0.015, max: 0.018 }, threshold_m: 0.04 },
          sides: {
            right: {
              pivot: { offset_m: [-0.03, 0.15, -0.02] },
              orientation: { fit_deg: { p95: 2.0, max: 2.5 }, validation_deg: { p95: 3.0, max: 3.0 }, threshold_deg: 20 },
            },
          },
        },
      };
    }
    return makeStatus();
  });
  const applyCalibration = vi.fn();
  const setOpen = vi.fn();
  const props: Props = {
    open: true, setOpen, initialSide: "right", initialReference: "lab-stat", initialMode: "stationary",
    api: async <T,>(path: string, body?: unknown) => await request(path, body) as T,
    baseUrl: "", status: null, blocked: false, captureError: "", stop: vi.fn(),
    capture: vi.fn(), continueCalibration: vi.fn(), applyCalibration,
  };
  const clickFirst = (label: string) => act(async () => {
    const button = Array.from(document.body.querySelectorAll("button")).find(node => node.textContent === label);
    expect(button, `button "${label}"`).toBeTruthy();
    expect(button?.disabled).toBe(false);
    button?.click();
  });
  try {
    await act(async () => { root.render(<TablePivotWizard {...props} />); });
    await clickFirst("Mocopi に接続して静止タッチ開始");
    for (let i = 0; i < 5; i++) {
      await clickFirst("この点を記録");
    }
    await clickFirst("姿勢1を記録");
    await clickFirst("検証姿勢を記録");
    await clickFirst("校正 JSON を作成");
    expect(document.body.textContent).toContain("静止タッチ校正 合格");
    await clickFirst("この校正を収録設定へ反映して閉じる");
    expect(applyCalibration).toHaveBeenCalledWith(expect.objectContaining({
      side: "right",
      referenceId: "lab-stat",
      calibrationPath: "/tmp/jobs/stat-1/calibration.json",
      motorCalibrationPath: "/tmp/HumanGripper_R.json",
    }));
    expect(setOpen).toHaveBeenCalledWith(false);
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});

test("runs Mocopi-compensated pivot profile and hands off pivot mode", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/calibration-jobs")) return { id: (body as { command: string }).command };
    if (path.endsWith("/cad")) return { status: "completed" };
    return {
      status: "completed",
      result: {
        offset_mm: [-48.5, 28.7, -76.9],
        pivot_mode: "mocopi",
        repeatability_m: 0.0264,
        validation: {
          pivot: {
            dispersion_m: { p95: 0.0528, max: 0.0716 },
            fixed_point_error_m: { p95: 0.112, max: 0.14 },
          },
        },
      },
    };
  });
  const capture = vi.fn<Props["capture"]>();
  const continueCalibration = vi.fn();
  const props: Omit<Props, "status"> = {
    open: true, setOpen: vi.fn(), initialSide: "right", initialReference: "lab-mocopi",
    defaultPivotProfile: "mocopi",
    api: async <T,>(path: string, body?: unknown) => await request(path, body) as T,
    baseUrl: "", blocked: false, captureError: "", stop: vi.fn(), capture, continueCalibration,
  };
  const display = (status: Props["status"]) => act(async () => { root.render(<TablePivotWizard {...props} status={status} />); });
  const click = (label: string) => act(async () => {
    const button = Array.from(document.body.querySelectorAll("button")).find(node => node.textContent === label);
    expect(button?.disabled).toBe(false);
    button?.click();
  });
  const take = (id: string, raw: string): NonNullable<Props["status"]> => ({
    id, recording_active: false, current_phase: "completed", remaining_s: null, error: null,
    episodes: [{ raw, status: "accepted" }],
  });
  try {
    await display(null);
    await click("CADの赤い角を表示");
    await act(async () => { document.querySelector<HTMLInputElement>("input[type=checkbox]")?.click(); });
    await click("収録へ進む");
    const first = take("first", "/raw/fit");
    capture.mockResolvedValueOnce(first);
    await click("1本目を25秒収録");
    await display(first);
    const second = take("second", "/raw/validation");
    capture.mockResolvedValueOnce(second);
    await click("2本目を25秒収録");
    await display(second);
    await click("2本を比較して判定");
    expect(capture).toHaveBeenCalledWith({
      task: "Table pivot right fit", referenceId: "lab-mocopi", seconds: 25, side: "right", pivotMode: "mocopi",
    });
    expect(request).toHaveBeenCalledWith("/mocopi-recording/calibration-jobs", {
      command: "cad", side: "right", support: "vertical",
    });
    expect(request).toHaveBeenCalledWith("/mocopi-recording/calibration-jobs", {
      command: "pivot", side: "right", fit: "/raw/fit", validation: "/raw/validation", pivot_mode: "mocopi",
    });
    expect(document.body.textContent).toContain("接触点 Pivot 合格（Mocopi 補正）");
    expect(document.body.textContent).toContain("検証 P95 52.8 mm · 最大 71.6 mm · 再現性 26.4 mm");
    await click("次へ · 机の位置と向きを合わせる");
    expect(continueCalibration).toHaveBeenCalledWith("right", "lab-mocopi", "/raw/fit", "/raw/validation", "mocopi");
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});

test("hands off Mocopi pivot result directly into live desk & orientation calibration tab", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const samples = {
    fit_position: [] as unknown[],
    validation_position: [] as unknown[],
    fit_orientation: [] as unknown[],
    validation_orientation: [] as unknown[],
  };
  const makeStatus = () => ({
    id: "piv-stat-1", active: true, side: "right", sides: ["right"], pivot_sides: ["right"],
    reference_id: "lab-mocopi", hz: 50, age_s: 0.02, frames: 25, bones: [0, 10, 18],
    wrist_mm: [100, 200, 1100], wrist_mm_by_side: { right: [100, 200, 1100] }, error: null,
    samples: {
      fit_position: [...samples.fit_position],
      validation_position: [...samples.validation_position],
      fit_orientation: [...samples.fit_orientation],
      validation_orientation: [...samples.validation_orientation],
    },
  });
  let startedPayload: unknown = null;
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/recent-pivots")) return { latest_by_side: {}, pairs: [] };
    if (path.endsWith("/calibration-jobs")) return { id: (body as { command: string }).command };
    if (path.endsWith("/cad")) return { status: "completed" };
    if (path.endsWith("/pivot")) {
      return {
        status: "completed",
        result: {
          offset_mm: [-34.2, 99.5, -1.6], pivot_mode: "mocopi", repeatability_m: 0.0384,
          validation: { pivot: { dispersion_m: { p95: 0.052, max: 0.071 }, fixed_point_error_m: { p95: 0.1, max: 0.13 } } },
        },
      };
    }
    if (path.endsWith("/stationary-calibration/start")) {
      startedPayload = body;
      return makeStatus();
    }
    if (path.endsWith("/stationary-calibration/piv-stat-1/sample")) {
      const req = body as { split: "fit" | "validation"; kind: "position" | "orientation"; index: number };
      const key = `${req.split}_${req.kind}` as keyof typeof samples;
      const entry = { side: "right", ...req, timestamp_s: 1.0, spread_mm: 1.1, frames: 12 };
      samples[key] = [...samples[key].filter(item => (item as { index: number }).index !== req.index), entry];
      return { sample: entry, status: makeStatus() };
    }
    if (path.endsWith("/stationary-calibration/piv-stat-1/finish")) {
      return {
        calibration_path: "/tmp/jobs/piv-stat-1/calibration.json",
        motor_calibration_path: "/tmp/HumanGripper_R.json",
        motor_calibration_paths: { right: "/tmp/HumanGripper_R.json" },
        sides: ["right"],
        calibration: {
          calibration_id: "xyz",
          registration: { fit_m: { p95: 0.012, max: 0.015 }, validation_m: { p95: 0.018, max: 0.022 }, threshold_m: 0.04 },
          sides: {
            right: {
              pivot: { mode: "pivot", pivot_mode: "mocopi", offset_m: [-0.0342, 0.0995, -0.0016] },
              orientation: { fit_deg: { p95: 2.1, max: 2.5 }, validation_deg: { p95: 3.2, max: 3.2 }, threshold_deg: 20 },
            },
          },
        },
      };
    }
    return makeStatus();
  });
  const capture = vi.fn<Props["capture"]>();
  const applyCalibration = vi.fn();
  const setOpen = vi.fn();
  const props: Omit<Props, "status"> = {
    open: true, setOpen, initialSide: "right", initialReference: "lab-mocopi",
    defaultPivotProfile: "mocopi",
    api: async <T,>(path: string, body?: unknown) => await request(path, body) as T,
    baseUrl: "", blocked: false, captureError: "", stop: vi.fn(), capture,
    continueCalibration: vi.fn(), applyCalibration,
  };
  const display = (status: Props["status"]) => act(async () => { root.render(<TablePivotWizard {...props} status={status} />); });
  const click = (label: string) => act(async () => {
    const button = Array.from(document.body.querySelectorAll("button")).find(node => node.textContent === label);
    expect(button, `button "${label}"`).toBeTruthy();
    expect(button?.disabled).toBe(false);
    button?.click();
  });
  const take = (id: string, raw: string): NonNullable<Props["status"]> => ({
    id, recording_active: false, current_phase: "completed", remaining_s: null, error: null,
    episodes: [{ raw, status: "accepted" }],
  });
  try {
    await display(null);
    await click("CADの赤い角を表示");
    await act(async () => { document.querySelector<HTMLInputElement>("input[type=checkbox]")?.click(); });
    await click("収録へ進む");
    const first = take("first", "/raw/fit");
    capture.mockResolvedValueOnce(first);
    await click("1本目を25秒収録");
    await display(first);
    const second = take("second", "/raw/validation");
    capture.mockResolvedValueOnce(second);
    await click("2本目を25秒収録");
    await display(second);
    await click("2本を比較して判定");
    await click("次へ · 机の位置と向きを合わせる");
    expect(setOpen).not.toHaveBeenCalled();
    expect(document.body.textContent).toContain("引き継ぐ Pivot 収録データ（自動検出）");
    await click("Mocopi に接続して静止タッチ開始");
    expect(startedPayload).toEqual(expect.objectContaining({
      side: "right",
      pivot_sources: {
        right: expect.objectContaining({ fit: "/raw/fit", validation: "/raw/validation", pivot_mode: "mocopi" }),
      },
    }));
    for (let i = 0; i < 5; i++) await click("この点を記録");
    await click("姿勢1を記録");
    await click("検証姿勢を記録");
    await click("校正 JSON を作成");
    expect(document.body.textContent).toContain("Pivot + 机の位置・向き校正 合格");
    await click("この校正を収録設定へ反映して閉じる");
    expect(applyCalibration).toHaveBeenCalledWith(expect.objectContaining({
      side: "right", sides: ["right"], calibrationPath: "/tmp/jobs/piv-stat-1/calibration.json",
    }));
    expect(setOpen).toHaveBeenCalledWith(false);
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});

test("completes two-click neutral-pose calibration with auto-discovered dual Pivot without desk marks", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const samples = {
    fit_position: [] as unknown[],
    validation_position: [] as unknown[],
    fit_orientation: [] as unknown[],
    validation_orientation: [] as unknown[],
    fit_neutral: [] as unknown[],
    validation_neutral: [] as unknown[],
  };
  const makeStatus = () => ({
    id: "neut-1", active: true, calibration_mode: "neutral_pose", pose_preset: "forward_cam_up",
    side: "right", sides: ["right", "left"], pivot_sides: ["left", "right"],
    reference_id: "hg-r-table-01", hz: 50, age_s: 0.02, frames: 25, bones: [0, 10, 14, 18],
    wrist_mm: [100, -100, 900], wrist_mm_by_side: { right: [100, -100, 900], left: [100, 100, 900] }, error: null,
    samples: {
      fit_position: [], validation_position: [], fit_orientation: [], validation_orientation: [],
      fit_neutral: [...samples.fit_neutral], validation_neutral: [...samples.validation_neutral],
    },
  });
  let startedPayload: unknown = null;
  const request = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/recent-pivots")) {
      return {
        latest_by_side: {
          left: { side: "left", reference_id: "hg-r-table-01", fit: "/raw/l-fit", validation: "/raw/l-val", pivot_mode: "mocopi" },
          right: { side: "right", reference_id: "hg-r-table-01", fit: "/raw/r-fit", validation: "/raw/r-val", pivot_mode: "mocopi" },
        },
        pairs: [],
      };
    }
    if (path.endsWith("/stationary-calibration/start")) {
      startedPayload = body;
      return makeStatus();
    }
    if (path.endsWith("/stationary-calibration/neut-1/sample")) {
      const req = body as { split: "fit" | "validation"; kind: "neutral"; index: number };
      const key = `${req.split}_neutral` as "fit_neutral" | "validation_neutral";
      const entry = { side: "all", ...req, timestamp_s: 1.0, spread_mm: 1.5, frames: 15 };
      samples[key] = [entry];
      return { sample: entry, status: makeStatus() };
    }
    if (path.endsWith("/stationary-calibration/neut-1/finish")) {
      return {
        calibration_path: "/tmp/jobs/neut-1/calibration.json",
        motor_calibration_path: "/tmp/HumanGripper_R.json",
        motor_calibration_paths: { left: "/tmp/HumanGripper_L.json", right: "/tmp/HumanGripper_R.json" },
        sides: ["right", "left"],
        calibration: {
          calibration_id: "neut-ok",
          registration: { mode: "neutral_pose", fit_m: { p95: 0, max: 0 }, validation_m: { p95: 0.005, max: 0.006 }, threshold_m: 0.05 },
          sides: {
            right: {
              pivot: { mode: "pivot", pivot_mode: "mocopi", offset_m: [-0.034, 0.099, -0.002] },
              orientation: { fit_deg: { p95: 0, max: 0 }, validation_deg: { p95: 1.2, max: 1.2 }, threshold_deg: 20 },
            },
            left: {
              pivot: { mode: "pivot", pivot_mode: "mocopi", offset_m: [0.009, -0.17, -0.049] },
              orientation: { fit_deg: { p95: 0, max: 0 }, validation_deg: { p95: 1.5, max: 1.5 }, threshold_deg: 20 },
            },
          },
        },
      };
    }
    return makeStatus();
  });
  const applyCalibration = vi.fn();
  const setOpen = vi.fn();
  const props: Props = {
    open: true, setOpen, initialSide: "right", initialReference: "hg-r-table-01",
    initialMode: "stationary", defaultDeskMode: "neutral_pose",
    tracking: {
      host: "0.0.0.0", port: 12351, source_ip: "", tracking_mode: "upper_body",
      motor_calibration: "/tmp/HumanGripper_R.json",
      grippers: { right: { motor_calibration: "/tmp/HumanGripper_R.json" } },
    },
    api: async <T,>(path: string, body?: unknown) => await request(path, body) as T,
    baseUrl: "", status: null, blocked: false, captureError: "", stop: vi.fn(),
    capture: vi.fn(), continueCalibration: vi.fn(), applyCalibration,
  };
  const click = (label: string) => act(async () => {
    const button = Array.from(document.body.querySelectorAll("button")).find(node => node.textContent === label);
    expect(button, `button "${label}"`).toBeTruthy();
    expect(button?.disabled).toBe(false);
    button?.click();
  });
  try {
    await act(async () => { root.render(<TablePivotWizard {...props} />); });
    // Simulate repeated parent status updates while open; /recent-pivots must only fire once.
    await act(async () => {
      root.render(<TablePivotWizard {...props} status={{ id: "old", recording_active: false, current_phase: "completed", remaining_s: null, error: null, episodes: [] }} />);
    });
    await act(async () => {
      root.render(<TablePivotWizard {...props} status={{ id: "old", recording_active: false, current_phase: "completed", remaining_s: null, error: null, episodes: [] }} />);
    });
    const recentCalls = request.mock.calls.filter(([path]) => path.endsWith("/recent-pivots"));
    expect(recentCalls).toHaveLength(1);
    expect(document.body.textContent).toContain("ニュートラル姿勢で一発合わせ");
    expect(document.body.textContent).not.toContain("机の基準点 5 点（Robot Base 座標");
    await click("Mocopi に接続してニュートラル合わせ開始");
    expect(startedPayload).toEqual(expect.objectContaining({
      calibration_mode: "neutral_pose",
      pose_preset: "forward_cam_up",
      sides: ["right", "left"],
      pivot_sources: expect.objectContaining({
        left: expect.objectContaining({ motor_calibration: null }),
        right: expect.objectContaining({ motor_calibration: "/tmp/HumanGripper_R.json" }),
      }),
    }));
    // Test hands-free one-click auto capture (set countdown to 0s for fast unit test).
    expect(document.body.textContent).toContain("5秒後に 1回目→2回目 を自動記録（両手フリー）");
    await act(async () => {
      const delaySelect = document.body.querySelector<HTMLSelectElement>('select[aria-label="カウントダウン待ち時間"]');
      expect(delaySelect).toBeTruthy();
      const setValue = Object.getOwnPropertyDescriptor(HTMLSelectElement.prototype, "value")?.set;
      setValue?.call(delaySelect, "0");
      delaySelect?.dispatchEvent(new Event("change", { bubbles: true }));
    });
    await click("1回目→2回目 を自動連続記録");
    expect(document.body.textContent).toContain("1回目・2回目とも記録完了");
    await click("校正 JSON を作成");
    await click("この校正を収録設定へ反映して閉じる");
    expect(applyCalibration).toHaveBeenCalledWith(expect.objectContaining({
      sides: ["right", "left"],
      referencePoints: "",
      calibrationPath: "/tmp/jobs/neut-1/calibration.json",
    }));
    expect(setOpen).toHaveBeenCalledWith(false);
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});

test("opens directly to simple ruler-measured TCP + neutral pose without switching to discovered pivots", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  type Props = ComponentProps<typeof TablePivotWizard>;
  const request = vi.fn(async (path: string) => {
    if (path.endsWith("/recent-pivots")) {
      return {
        latest_by_side: {
          left: { side: "left", reference_id: "old-pivot", fit: "/raw/l-fit", validation: "/raw/l-val", pivot_mode: "mocopi" },
        },
        pairs: [],
      };
    }
    return {};
  });
  const props: Props = {
    open: true,
    setOpen: vi.fn(),
    initialSide: "left",
    initialReference: "ruler-table",
    initialMode: "stationary",
    defaultDeskMode: "neutral_pose",
    defaultOffsetMode: "manual",
    api: async <T,>(path: string, _body?: unknown) => await request(path) as T,
    baseUrl: "",
    status: null,
    blocked: false,
    captureError: "",
    stop: vi.fn(),
    capture: vi.fn(),
    continueCalibration: vi.fn(),
  };
  try {
    await act(async () => { root.render(<TablePivotWizard {...props} />); });
    expect(document.body.textContent).toContain("定規でシンプル手測定 ＋ ニュートラル姿勢一発合わせ（Pivot なし");
    expect(document.body.textContent).toContain("定規で測る場所：Mocopi センサー中心 → TCP（動く指の付け根ピン）");
    expect(document.body.querySelector('svg[aria-label*="手首MocopiセンサーからTCPピンまでの実機CADガイド"]')).not.toBeNull();
    expect(document.body.querySelector('svg[aria-label*="実機CAD"]')).not.toBeNull();
    expect(document.body.textContent).not.toContain("引き継ぐ Pivot 収録データ（自動検出）");

    const yInput = document.body.querySelector<HTMLInputElement>('input[aria-label="手首→TCP Y mm"]')!;
    const zInput = document.body.querySelector<HTMLInputElement>('input[aria-label="手首→TCP Z mm"]')!;
    expect(yInput.value).toBe("0");
    await act(async () => {
      const setVal = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")?.set;
      setVal?.call(yInput, "85");
      yInput.dispatchEvent(new Event("change", { bubbles: true }));
    });
    await act(async () => {
      const setVal = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")?.set;
      setVal?.call(zInput, "25");
      zInput.dispatchEvent(new Event("change", { bubbles: true }));
    });
    const combined = document.body.querySelector<HTMLInputElement>('input[aria-label="手首→TCP(ヒンジ軸) XYZ [mm]"]')!;
    expect(combined.value).toBe("0 85 25");
    expect(document.body.textContent).toContain("水平 Y = 85 mm");
    expect(document.body.textContent).toContain("上下 Z = 25 mm");
    expect(document.body.textContent).toContain("赤い斜め直線ではなく直角に測る");
    // Side-by-side layout wrapper contains both X/Y/Z input and CAD diagram container
    const diagram = document.body.querySelector('[aria-label*="実機CAD測定図"]')!;
    const sideBySideGrid = yInput.closest(".md\\:grid-cols-\\[minmax\\(250px\\,0\\.84fr\\)_minmax\\(0\\,1\\.32fr\\)\\]");
    expect(sideBySideGrid).not.toBeNull();
    expect(sideBySideGrid!.contains(diagram)).toBe(true);
  } finally {
    act(() => root.unmount());
    host.remove();
  }
});
