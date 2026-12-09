// @vitest-environment jsdom
import { act, useState } from "react";
import { createRoot } from "react-dom/client";
import { expect, test, vi } from "vitest";
import CharucoCalibrationGuide from "./CharucoCalibrationGuide";
import OpticalCalibrationControls, { MultiMarkerMountCalibration } from "./OpticalCalibrationControls";
import TrackingStudioPanel from "./TrackingStudioPanel";
import WitMotionSetup from "./WitMotionSetup";

test("TrackingStudioPanel renders all 5 tabs and drives AprilTag, calibration, IMU, Mode C/D capture, and Exp A-E comparison", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const previousBoard = localStorage.getItem("lelab.tracking.board");
  localStorage.removeItem("lelab.tracking.board");
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);

  const mockState = {
    detector_backend: "opencv_aruco_tag36h11",
    profiles: {
      intrinsics: [{ name: "cam0", path: "/profiles/intr.json", meta: { reprojection_error_px: 0.42 } }],
      extrinsics: [{ name: "ext0", path: "/profiles/ext.json", meta: { reprojection_rmse_px: 0.65 } }],
      imu: [{ name: "imu_l", path: "/profiles/imu_l.json", meta: { side: "left" } }],
      base: [{ name: "base0", path: "/profiles/base.json", meta: {} }],
      boards: [],
    },
    tracking_modes: [
      { id: "mode_a_mocopi", label: "Mode A", requires_mocopi: true },
      { id: "mode_c_apriltag", label: "Mode C", requires_mocopi: false },
      { id: "mode_d_apriltag_imu", label: "Mode D", requires_mocopi: false },
    ],
    tcp_offset_modes: [
      { id: "cad", label: "CAD Default" },
      { id: "zero_offset", label: "Zero Offset" },
    ],
    ik_modes: [
      { id: "trajectory-opt", label: "trajectory-opt" },
      { id: "temporal-7dof", label: "temporal-7dof" },
      { id: "hand-6dof", label: "hand-6dof" },
    ],
  };

  const api = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/state")) return mockState;
    if (path.endsWith("/captures")) return [];
    if (path.endsWith("/apriltag/generate")) {
      return {
        job_id: "apriltags-1234",
        board_sha256: "abcdef1234567890",
        marker_count: 8,
        table_marker_ids: [100, 101, 102, 103],
        urls: { pdf: "/mocopi-recording/tracking/artifacts/apriltags-1234/sheet.pdf", charuco_png: "/charuco.png" },
      };
    }
    if (path.endsWith("/extrinsics/fit-visible-table")) {
      return {
        path: "/profiles/table-extrinsics.json",
        board_path: "/profiles/table-layout.json",
        reference_marker_id: 103,
        black_edge_sizes_mm: [65],
        reprojection_error_px: 0.58,
        detected_table_markers: [100, 101, 102, 103],
        preview_url: "/table-preview.jpg",
      };
    }
    if (path.endsWith("/apriltag/check-visibility")) {
      return {
        frames: 40, duration_s: 4.8, camera_moved: false, table_verified_frames: 40,
        table_markers: [{ id: 102, frames: 3, enabled: true, median_short_edge_px: 19 }],
        sides: { left: { valid_frames: 34, longest_untracked_ms: 360, markers: [] } },
      };
    }
    if (path.endsWith("/imu/probe")) {
      return { connected: true, count: 50, hz: 100.0, latest: { accel_mps2: [0, 0, 9.81], gyro_rads: [0, 0, 0] } };
    }
    if (path.endsWith("/conversion-jobs")) {
      const options = (body as { options: { tracking_mode: string; ik_mode: string } }).options;
      const result = {
        job_id: "conv-abcd",
        tracking_mode: options.tracking_mode,
        ik_mode: options.ik_mode,
        tcp_offset_mode: "cad",
        summary: {
          frames: 15,
          collision_frames: 0,
          collision_rate: 0,
          sides: {
            left: {
              tracking_availability: 1.0,
              horizontal_span_xy_mm: 185.0,
              ik_pos_rmse_mm: 0.14,
              ik_ori_rmse_deg: 0.12,
              max_joint_vel_deg_s: 140.0,
              rms_joint_jerk_deg_s3: 24000.0,
            },
          },
        },
        video_url: "/mocopi-recording/tracking/artifacts/conv-abcd/side_by_side.mp4",
        plan_path: "/tmp/replay_plan.json",
        csv_url: "/mocopi-recording/tracking/artifacts/conv-abcd/frames.csv",
        plan_url: "/mocopi-recording/tracking/artifacts/conv-abcd/replay_plan.json",
        dataset_manifest: null,
      };
      return { job_id: "batch-abcd", status: "completed", total: 1, results: [{ attempt: 0, result, error: null }] };
    }
    if (path.endsWith("/compare-modes")) {
      return {
        job_id: "cmp-ef12",
        summary: {
          modes: {
            "mode_c_apriltag+trajectory-opt": {
              collision_rate: 0.0,
              sides: {
                left: {
                  tracking_availability: 1.0,
                  horizontal_span_xy_mm: 185.0,
                  ik_tcp_position_error_m: { rmse: 0.00014 },
                  ik_tcp_orientation_error_deg: { rmse: 0.12 },
                  max_joint_velocity_deg_s: 140.0,
                  rms_joint_jerk_deg_s3: 24000.0,
                },
              },
            },
          },
        },
        skipped: {},
        plot_url: "/plot.png",
        csv_url: "/cmp.csv",
        json_url: "/cmp.json",
      };
    }
    return {};
  });

  const headCamera = {
    device: "/dev/video0",
    name: "Head",
    enabled: true,
    width: 640,
    height: 480,
    fps: 30,
    fourcc: "MJPG",
    rotation: 0 as const,
  };

  const clickButton = async (contains: string) => {
    const btn = Array.from(host.querySelectorAll("button")).find(b => b.textContent?.includes(contains));
    expect(btn, `Missing button containing ${contains}`).toBeTruthy();
    await act(async () => {
      btn!.click();
    });
  };

  try {
    await act(async () => {
      root.render(
        <TrackingStudioPanel
          api={api as never}
          baseUrl="http://localhost:8000"
          headCamera={headCamera}
          sessionId={"a".repeat(32)}
          selectedAttempt={0}
        />,
      );
    });

    // Should land on Tab 5 when selectedAttempt is provided; test Tab 1 AprilTag generation too
    await clickButton("1. AprilTag");
    expect(host.textContent).toContain("上級設定 固定筐体タグの相対姿勢を測る");
    await clickButton("印刷用 AprilTag");
    expect(host.textContent).toContain("abcdef123456");

    await clickButton("2. カメラ・座標校正");
    expect(host.textContent).toContain("見えているタグ1枚で始める");
    expect(host.textContent).not.toContain("上面と側面を同じ画像に");
    await clickButton("いまの配置を撮影して校正");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/extrinsics\/fit-visible-table$/), {
      intrinsics_path: "/profiles/intr.json",
      board_path: null,
      camera: expect.objectContaining({ device: "/dev/video0" }),
    });
    expect(host.textContent).toContain("机の配置とカメラ姿勢を保存しました");
    expect(host.textContent).toContain("校正に使った黒枠寸法 65 mm");

    await clickButton("3. 6軸 IMU");
    await clickButton("IMU 接続テスト");
    expect(host.textContent).toContain("接続OK");

    await clickButton("4. 光学収録");
    await clickButton("タグの見え方を約5秒測る");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/apriltag\/check-visibility$/), {
      camera: expect.objectContaining({ device: "/dev/video0" }), intrinsics_path: "/profiles/intr.json",
      extrinsics_path: "/profiles/table-extrinsics.json", board_path: "/profiles/table-layout.json",
      active_sides: ["left", "right"],
    });
    expect(host.textContent).toContain("机タグのいずれかで確認できた画像 40/40 枚");
    expect(host.textContent).toContain("机 タグ 102 · 3/40 枚");
    expect(host.textContent).toContain("左グリッパーの姿勢有効率 85.0%");

    await clickButton("5. 再変換");
    await clickButton("この設定で再変換");
    expect(host.querySelector("video")?.getAttribute("src")).toContain("side_by_side.mp4");
    expect(host.textContent).toContain("185.0 mm");

    await clickButton("Mode A〜E & IK 比較評価");
    expect(host.textContent).toContain("mode_c_apriltag+trajectory-opt");
  } finally {
    await act(async () => {
      root.unmount();
    });
    host.remove();
    if (previousBoard !== null) localStorage.setItem("lelab.tracking.board", previousBoard);
    else localStorage.removeItem("lelab.tracking.board");
  }
});

test("measures relative marker mounts in advanced settings using the detected IDs", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  const saved = vi.fn();
  const api = vi.fn(async (path: string, _body: unknown) => path.endsWith("/boards/fit") ? {
    path: "/boards/measured.json", metrics: { fit_inliers: 6 },
  } : {
    annotated_url: "/preview.jpg",
    housing_markers: { left: [30, 31], right: [42, 56] },
    detections: [56, 42].map(marker_id => ({ marker_id, min_edge_px: 30, cam_from_marker: identity, reprojection_rmse_px: 0.4 })),
    body_estimates: {},
  });
  try {
    await act(async () => root.render(<MultiMarkerMountCalibration api={api as never}
      baseUrl="http://localhost:8000" camera={{}} boardPath="/boards/custom.json"
      intrinsicsPath="/profiles/intrinsics.json" extrinsicsPath="/profiles/extrinsics.json"
      onSaved={saved} />));
    const side = host.querySelector("select")!;
    await act(async () => {
      side.value = "right";
      side.dispatchEvent(new Event("change", { bubbles: true }));
    });
    const capture = Array.from(host.querySelectorAll("button")).find(button => button.textContent?.includes("サンプルを追加"));
    expect(capture).toBeTruthy();
    await act(async () => capture!.click());
    expect(host.textContent).toContain("上面と側面を確認しました");
    expect(host.textContent).toContain("推定 1 枚");
    expect(host.textContent).not.toContain("上面 ID・側面 ID");
    for (let i = 0; i < 5; i++) await act(async () => capture!.click());
    await act(async () => host.querySelector<HTMLInputElement>('input[type="checkbox"]')!.click());
    for (let i = 0; i < 3; i++) await act(async () => capture!.click());
    const save = Array.from(host.querySelectorAll("button")).find(button => button.textContent?.includes("検証・保存"));
    await act(async () => save!.click());
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/calibration\/boards\/fit$/), {
      top_id: 42, side_id: 56, board_path: "/boards/custom.json",
      fit: Array.from({ length: 6 }, () => [identity, identity]),
      validation: Array.from({ length: 3 }, () => [identity, identity]),
    });
    expect(saved).toHaveBeenCalledWith("/boards/measured.json", "right");
  } finally {
    await act(async () => root.unmount());
    host.remove();
  }
});

test("uses a visible side tag through Pivot and TCP and leaves an occluded sample out", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  const saved = vi.fn();
  let visible = 31;
  const api = vi.fn(async (path: string, _body?: unknown) => {
    if (path.endsWith("/boards/use-anchor")) return { path: "/boards/anchor.json" };
    if (path.endsWith("/tcp/optical")) return { path: "/profiles/tcp.json", metrics: { valid: true } };
    return {
      annotated_url: "/preview.jpg",
      housing_markers: { left: [30, 31], right: [42, 56] },
      detections: [{ marker_id: visible, min_edge_px: 35 }],
      camera_monitor: { camera_moved: false, table_markers_visible: 1 },
      body_estimates: { left: { world_from_body: identity, valid: true, reprojection_rmse_px: 0.4, single_marker_ambiguous: false } },
    };
  });
  function Harness() {
    const [board, setBoard] = useState("/boards/custom.json");
    return <OpticalCalibrationControls api={api as never} baseUrl="http://localhost:8000" camera={{}}
      boardPath={board} intrinsicsPath="/profiles/intrinsics.json" extrinsicsPath="/profiles/extrinsics.json"
      onBoardSaved={setBoard} onTcpSaved={saved} onMocopiSaved={vi.fn()} referenceId="" />;
  }
  const click = async (label: string) => {
    const button = Array.from(host.querySelectorAll("button")).find(item => item.textContent?.includes(label));
    expect(button).toBeTruthy();
    await act(async () => button!.click());
  };
  const check = async () => {
    const checkbox = host.querySelector<HTMLInputElement>('input[type="checkbox"]')!;
    await act(async () => checkbox.click());
  };
  const textInput = async (label: string, value: string) => {
    const input = Array.from(host.querySelectorAll("label")).find(item => item.textContent?.includes(label))!.querySelector("input")!;
    await act(async () => {
      Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(input, value);
      input.dispatchEvent(new Event("input", { bubbles: true }));
    });
  };
  try {
    await act(async () => root.render(<Harness />));
    expect(host.textContent).not.toContain("上面と側面");
    await click("見えているタグ1枚で始める");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/boards\/use-anchor$/), {
      side: "left", marker_id: 31, board_path: "/boards/custom.json",
    });
    expect(host.textContent).toContain("側面タグで校正中");
    visible = 30;
    await click("サンプルを追加");
    expect(host.textContent).toContain("側面タグが隠れています");
    expect(host.textContent).toContain("推定 0 枚");
    visible = 31;
    for (let i = 0; i < 12; i++) await click("サンプルを追加");
    await check();
    for (let i = 0; i < 8; i++) await click("サンプルを追加");
    await click("TCP 姿勢へ進む");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/apriltag\/detect-frame$/),
      expect.objectContaining({ board_path: "/boards/anchor.json", calibration_step: "pose", calibration_side: "left" }));
    await textInput("既知 TCP 姿勢", "0 0 0 1");
    await textInput("固定接触点", "0 0 0.025");
    await textInput("接触点と軸を規定する治具", "keyed fixture");
    for (let i = 0; i < 3; i++) await click("サンプルを追加");
    await check();
    for (let i = 0; i < 2; i++) await click("サンプルを追加");
    await click("光学 TCP を検証・保存");
    expect(saved).toHaveBeenCalledWith("left", "/profiles/tcp.json");
  } finally {
    await act(async () => root.unmount());
    host.remove();
  }
});

test("guides ChArUco photos, retakes one accepted view, and saves automatically", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const saved = vi.fn();
  const profile = { path: "/profiles/head.json", reprojection_error_px: 0.31, image_size_wh: [1280, 720] };
  let shots = 0;
  let captured = 0;

  const api = vi.fn(async (path: string, body?: { preview_only?: boolean }) => {
    if (path.endsWith("/start")) return { session_id: "guide" };
    if (path.endsWith("/finish")) return profile;
    if (path.endsWith("/retake-last")) return { captured: --captured };
    if (body?.preview_only) {
      return { captured: 0, accepted: false, ready_to_finish: false, reason: null, preview_url: "/preview.jpg" };
    }
    const accepted = ++shots > 1;
    if (accepted) captured += 1;
    return {
      captured,
      accepted,
      reason: accepted ? null : "board_not_found",
      preview_url: "/capture.jpg",
      ready_to_finish: captured === 6,
    };
  });
  const click = async (label: string) => {
    const button = Array.from(host.querySelectorAll("button")).find(item => item.textContent?.includes(label));
    expect(button).toBeTruthy();
    await act(async () => button!.click());
  };

  try {
    await act(async () => root.render(<CharucoCalibrationGuide api={api as never} baseUrl="http://localhost:8000"
      camera={{ device: "/dev/video0", name: "C270", width: 1280, height: 720, fps: 30 }} onSaved={saved} />));
    await click("撮影ガイドを始める");
    expect(host.textContent).toContain("次に写す位置 中央");
    await click("この位置で撮影");
    expect(host.textContent).toContain("用紙が見つかりませんでした");
    expect(host.textContent).toContain("0 / 6 枚採用");
    await click("この位置で撮影");
    expect(host.textContent).toContain("次に写す位置 左");
    await click("この位置で撮影");
    expect(host.textContent).toContain("次に写す位置 右");
    await click("直前の1枚を撮り直す");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/guide\/retake-last$/), {});
    expect(host.textContent).toContain("1 / 6 枚採用");
    expect(host.textContent).toContain("次に写す位置 左");
    expect(saved).not.toHaveBeenCalled();
    for (let i = 0; i < 5; i++) await click("この位置で撮影");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/guide\/finish$/), { max_reprojection_error_px: 1 });
    expect(saved).toHaveBeenCalledExactlyOnceWith(profile);
    expect(host.textContent).toContain("Head カメラの内部校正を保存しました");
    expect(host.textContent).toContain("はじめから撮り直す");
    await click("直前の1枚を撮り直す");
    expect(host.textContent).toContain("5 / 6 枚採用");
    expect(host.textContent).toContain("次に写す位置 別の距離と角度");
    expect(api.mock.calls.filter(([path]) => path.endsWith("/start"))).toHaveLength(1);
  } finally {
    await act(async () => root.unmount());
    host.remove();
  }
});

test("16-step Guided Wizard, per-marker diagnostics, IMU magnetic evaluation, and LiveSensorMonitor", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  vi.stubGlobal("ResizeObserver", class { observe() {} unobserve() {} disconnect() {} });
  const prevChecks = localStorage.getItem("lelab.tracking.wizard.manual_checks");
  localStorage.removeItem("lelab.tracking.wizard.manual_checks");
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);

  const mockState = {
    detector_backend: "opencv_aruco_tag36h11",
    witmotion_addresses: { left: "AA:BB:CC:DD:EE:01", right: "AA:BB:CC:DD:EE:02" },
    profiles: {
      intrinsics: [{ name: "intr0", path: "/profiles/intr.json", meta: { reprojection_error_px: 0.35 } }],
      extrinsics: [{ name: "ext0", path: "/profiles/ext.json", meta: { reprojection_rmse_px: 0.45 } }],
      imu: [{ name: "imu-left-bias", path: "/profiles/imu-left-bias.json", meta: { side: "left", valid: false } }],
      base: [{ name: "base0", path: "/profiles/base.json", meta: {} }],
      boards: [],
    },
    tracking_modes: [{ id: "mode_d_apriltag_imu", label: "Mode D", requires_mocopi: false }],
    tcp_offset_modes: [{ id: "cad", label: "CAD" }],
    ik_modes: [{ id: "trajectory-opt", label: "trajectory-opt" }],
  };

  let monActive = true;
  const monSnapshot = () => ({
    monitor_id: "mon-1234",
    active: monActive,
    elapsed_s: 1.5,
    error: null,
    head: { connected: true, frames: 24, detected_tags: [2, 100], camera_moved: false, sides: {} },
    wrist_cameras: {
      left: { connected: true, frames: 18 },
      right: { connected: true, frames: 17 },
    },
    encoders: {
      left: { connected: true, count: 1500, physical_deg: 18.5, robot_joint_deg: -18.5 },
      right: { connected: true, count: 1620, physical_deg: 22.0, robot_joint_deg: -22.0 },
    },
    imu_devices: { left: { connected: true, received: 100 } },
    imu_streams: {
      left: {
        samples: 100,
        hz: 102.0,
        jitter_ms: 1.8,
        latest: null,
        series: [
          { t: 0.0, gx: 1.0, gy: 0.5, gz: -0.2, ax: 0, ay: 0, az: 9.81, roll: 0, pitch: 0, yaw: 0 },
          { t: 0.1, gx: 2.0, gy: -0.5, gz: 0.4, ax: 0, ay: 0, az: 9.81, roll: 1, pitch: 0, yaw: 2 },
        ],
      },
      right: { samples: 95, hz: 98.0, jitter_ms: 2.1, latest: null, series: [] },
    },
    mocopi: { connected: true, frames: 42, bone_count: 27, stream_epoch: 1, last_timestamp_s: 1.4 },
    sensors: { head: { connected: true, frames: 24 } },
  });

  const api = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/state")) return mockState;
    if (path.endsWith("/captures")) return [];
    if (path.endsWith("/apriltag/detect-frame")) {
      return {
        count: 2,
        detections: [
          { marker_id: 2, area_px2: 400, min_edge_px: 20 },
          { marker_id: 100, area_px2: 2500, min_edge_px: 50 },
        ],
        marker_diagnostics: [
          {
            marker_id: 2, target: "left", rigidity: "fixed_body", enabled: true, size_mm: 20,
            detected: true, min_edge_px: 20, area_px2: 400, incidence_deg: 18.4,
            reprojection_rmse_px: 0.42, ambiguity: false, pose_confidence: 0.91,
          },
          {
            marker_id: 6, target: "right", rigidity: "fixed_body", enabled: true, size_mm: 20,
            detected: false, min_edge_px: null, area_px2: null, incidence_deg: null,
            reprojection_rmse_px: null, ambiguity: null, pose_confidence: null,
          },
        ],
        body_estimates: { left: { valid: true, status: "tracking_valid", confidence: 0.91, reprojection_rmse_px: 0.42 } },
        annotated_url: "/detect.jpg",
      };
    }
    if (path.endsWith("/imu/compare-orientations")) {
      return {
        side: "left",
        frames: 45,
        duration_s: 1.5,
        imu_samples: 150,
        onboard_9axis: { available: true, yaw_rmse_deg: 14.2, yaw_max_deg: 21.8, yaw_drift_deg: 19.5, tilt_rmse_deg: 1.1, rmse_3d_deg: 14.3 },
        imu_6axis: { available: true, yaw_rmse_deg: 0.85, yaw_max_deg: 1.4, yaw_drift_deg: 0.6, tilt_rmse_deg: 0.7, rmse_3d_deg: 1.1 },
        apriltag_eskf: { available: true, yaw_rmse_deg: 0.42, yaw_max_deg: 0.7, yaw_drift_deg: 0.2, tilt_rmse_deg: 0.4, rmse_3d_deg: 0.6 },
        magnetic_interference_suspected: true,
        recommended_mode: "6axis_plus_apriltag",
        summary: "磁気干渉の兆候あり: 9軸内蔵姿勢に Yaw 歪み・ドリフトが検出されました。",
        series: [
          { t_s: 0.0, onboard_9axis_yaw_err_deg: 0.2, imu_6axis_yaw_err_deg: 0.0, apriltag_eskf_yaw_err_deg: 0.0 },
          { t_s: 1.0, onboard_9axis_yaw_err_deg: 19.5, imu_6axis_yaw_err_deg: 0.6, apriltag_eskf_yaw_err_deg: 0.2 },
        ],
      };
    }
    if (path.endsWith("/live-monitor/start")) {
      monActive = true;
      expect((body as { imu_source_type: string }).imu_source_type).toBeDefined();
      return monSnapshot();
    }
    if (path.endsWith("/live-monitor/mon-1234")) return monSnapshot();
    if (path.endsWith("/live-monitor/mon-1234/stop")) {
      monActive = false;
      return monSnapshot();
    }
    return {};
  });

  const clickButton = async (contains: string) => {
    const btn = Array.from(host.querySelectorAll("button")).find(b => b.textContent?.includes(contains));
    expect(btn, `Missing button containing ${contains}`).toBeTruthy();
    await act(async () => { btn!.click(); });
  };

  try {
    await act(async () => {
      root.render(
        <TrackingStudioPanel
          api={api as never}
          baseUrl="http://localhost:8000"
          headCamera={{ device: "/dev/video0", name: "C270", enabled: true, width: 1280, height: 720, fps: 30, fourcc: "MJPG", rotation: 0 }}
          captureSetup={{
            grippers: { left: { port: "/dev/ttyACM0" }, right: { port: "/dev/ttyACM1" } },
            wrist_cameras: {
              left: { device: "/dev/video2", name: "Wrist L", enabled: true, width: 640, height: 480, fps: 30, fourcc: "MJPG", rotation: 0 },
              right: { device: "/dev/video4", name: "Wrist R", enabled: true, width: 640, height: 480, fps: 30, fourcc: "MJPG", rotation: 0 },
            },
            mocopi: { host: "0.0.0.0", port: 12351, source_ip: null, reference_id: "chest_ref" },
          }}
        />,
      );
    });

    // 1. Wizard Tab shows all 16 steps + Mode C/D/E toggle + jump action
    await clickButton("0. 全16工程 Wizard");
    expect(host.textContent).toContain("全16工程 ガイド付きワークフロー");
    expect(host.textContent).toContain("進捗");
    const modeSelect = host.querySelector<HTMLSelectElement>('select[aria-label="Wizard 目標モード"]')!;
    await act(async () => {
      modeSelect.value = "mode_c_apriltag";
      modeSelect.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(host.textContent).toContain("任意");
    await act(async () => {
      modeSelect.value = "mode_d_apriltag_imu";
      modeSelect.dispatchEvent(new Event("change", { bubbles: true }));
    });

    // 2. Per-marker diagnostics in Tab 1
    await clickButton("1. AprilTag");
    await clickButton("検出テスト実行");
    expect(host.textContent).toContain("ID 2");
    expect(host.textContent).toContain("18.4°");
    expect(host.textContent).toContain("91%");
    expect(host.textContent).toContain("未検出");

    // 3. Stationary profile reuse + Magnetic interference compare in Tab 3
    await clickButton("3. 6軸 IMU");
    const saveMountBtn = Array.from(host.querySelectorAll("button")).find(b => b.textContent?.includes("2テイクで検証・保存"));
    expect(saveMountBtn).toBeTruthy();
    const rawInput = Array.from(host.querySelectorAll("input")).find(i => i.placeholder.includes("raw テイクフォルダパス"))!;
    expect(rawInput).toBeTruthy();
    const setReactInput = (el: HTMLInputElement, val: string) => {
      const setter = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!;
      setter.call(el, val);
      el.dispatchEvent(new Event("input", { bubbles: true }));
    };
    await act(async () => setReactInput(rawInput, "/tmp/mag-take"));
    await clickButton("磁気干渉・Yaw誤差を比較 (9軸 vs 6軸 vs AprilTag)");
    expect(host.textContent).toContain("磁気干渉の兆候あり");
    expect(host.textContent).toContain("14.20");
    expect(host.textContent).toContain("0.85");

    // 4. Live Multi-Sensor Monitor start / display / stop in Tab 4
    await clickButton("4. 光学収録");
    await clickButton("全センサー ライブ表示を開始");
    expect(host.textContent).toContain("Count: 1500");
    expect(host.textContent).toContain("102 Hz");
    expect(host.textContent).toContain("Frames: 42");
    await clickButton("ライブ表示を停止");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/live-monitor\/mon-1234\/stop$/), {});
  } finally {
    vi.unstubAllGlobals();
    await act(async () => { root.unmount(); });
    host.remove();
    if (prevChecks !== null) localStorage.setItem("lelab.tracking.wizard.manual_checks", prevChecks);
    else localStorage.removeItem("lelab.tracking.wizard.manual_checks");
  }
});

test("supports CAD TCP preset shortcuts, tabletop orientation presets, and WitMotion BLE workflow", async () => {
  Object.assign(globalThis, { IS_REACT_ACT_ENVIRONMENT: true });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  const identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  const saved = vi.fn();
  const api = vi.fn(async (path: string, body?: unknown) => {
    if (path.endsWith("/boards/use-anchor")) return { path: "/boards/anchor.json" };
    if (path.endsWith("/tcp/cad")) return { path: "/profiles/left-cad-001.json", mode: "cad", metrics: null };
    if (path.endsWith("/imu/witmotion/settings") && body === undefined) return { addresses: {}, rate_hz: 100, configure_rate: false };
    if (path.endsWith("/imu/witmotion/settings") && body !== undefined) return body;
    if (path.endsWith("/imu/witmotion/scan")) return { devices: [{ name: "WT901BLE67", address: "AA:11:22:33:44:55", rssi: -55 }] };
    if (path.endsWith("/imu/witmotion/test")) return { sides: { left: { connected: true, received: 50, hz: 100 } } };
    return {
      annotated_url: "/preview.jpg",
      housing_markers: { left: [30, 31], right: [42, 56] },
      detections: [{ marker_id: 31, min_edge_px: 35 }],
      camera_monitor: { camera_moved: false, table_markers_visible: 1 },
      body_estimates: { left: { world_from_body: identity, valid: true, reprojection_rmse_px: 0.4, single_marker_ambiguous: false } },
    };
  });
  const click = async (label: string) => {
    const button = Array.from(host.querySelectorAll("button")).find(item => item.textContent?.includes(label));
    expect(button).toBeTruthy();
    await act(async () => button!.click());
  };
  function Harness() {
    const [board, setBoard] = useState("/boards/custom.json");
    return <OpticalCalibrationControls api={api as never} baseUrl="http://localhost:8000" camera={{}}
      boardPath={board} intrinsicsPath="/profiles/intrinsics.json" extrinsicsPath="/profiles/extrinsics.json"
      onBoardSaved={setBoard} onTcpSaved={saved} onMocopiSaved={vi.fn()} referenceId="" />;
  }
  try {
    await act(async () => root.render(<Harness />));
    await click("CAD 既定値で保存");
    expect(api).toHaveBeenCalledWith(expect.stringMatching(/\/calibration\/tcp\/cad$/), expect.objectContaining({
      side: "left",
      fit: null,
      validation: null,
    }));
    expect(saved).toHaveBeenCalledWith("left", "/profiles/left-cad-001.json");
    await click("見えているタグ1枚で始める");

    // Verify Pivot stage shows both preset shortcuts and Stage 2 fills tabletop XYZW cleanly
    const check = async () => {
      const checkbox = host.querySelector<HTMLInputElement>('input[type="checkbox"]')!;
      await act(async () => checkbox.click());
    };
    for (let i = 0; i < 12; i++) await click("サンプルを追加");
    await check();
    for (let i = 0; i < 8; i++) await click("サンプルを追加");
    await click("TCP 姿勢へ進む");
    expect(host.textContent).toContain("治具なし・手入力不要の手順");
    await click("水平・右向き (+X)");
    const qInput = Array.from(host.querySelectorAll("label")).find(l => l.textContent?.includes("既知 TCP 姿勢"))!.querySelector("input")!;
    expect(qInput.value).toBe("0 0 -0.7071 0.7071");
    const cInput = Array.from(host.querySelectorAll("label")).find(l => l.textContent?.includes("固定接触点"))!.querySelector("input")!;
    expect(cInput.value).toBe("0.0331 0.0798 -0.0168");

    // Verify WitMotion BLE step guide, scan, save callback, and test report
    const onSaved = vi.fn();
    await act(async () => root.render(<WitMotionSetup api={api as never} bleakAvailable={true} onSaved={onSaved} />));
    expect(host.textContent).toContain("OS Bluetooth 設定でのペアリングは不要です");
    await click("WT901BLECL をスキャン");
    expect(host.textContent).toContain("1 台の WT901BLECL を検出しました");
    const leftSelect = Array.from(host.querySelectorAll("label")).find(l => l.textContent?.includes("左グリッパー"))!.querySelector("select")!;
    await act(async () => {
      leftSelect.value = "AA:11:22:33:44:55";
      leftSelect.dispatchEvent(new Event("change", { bubbles: true }));
    });
    await click("左右の割り当てを保存");
    expect(onSaved).toHaveBeenCalledWith({ left: "AA:11:22:33:44:55" });
    await click("同時受信をテスト");
    expect(host.textContent).toContain("50 サンプル");

    // Verify 1.6 px RMSE is accepted, inline size_mm update calls use-anchor, and auto-collect fills 12+8
    let stepIdx = 0;
    const autoApi = vi.fn(async (path: string, body?: unknown) => {
      if (path.endsWith("/boards/use-anchor")) {
        const b = body as { size_mm?: number };
        return { path: b?.size_mm ? "/boards/sized.json" : "/boards/anchor.json", size_mm: b?.size_mm ?? 28 };
      }
      const angle = (stepIdx++ * 6 * Math.PI) / 180;
      const c = Math.cos(angle);
      const s = Math.sin(angle);
      const rotMat = [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0.15], [0, 0, 0, 1]];
      return {
        annotated_url: "/preview.jpg",
        housing_markers: { left: [2, 3], right: [6, 7] },
        housing_marker_sizes_mm: { left: { "2": 20, "3": 28 }, right: { "6": 20, "7": 28 } },
        detections: [{ marker_id: 3, min_edge_px: 45 }],
        camera_monitor: { camera_moved: false, table_markers_visible: 2 },
        body_estimates: {
          left: { world_from_body: rotMat, world_xyz_m: [0, 0, 0.15], valid: true, reprojection_rmse_px: 1.6, single_marker_ambiguous: false },
        },
      };
    });
    function AutoHarness() {
      const [board, setBoard] = useState("/boards/custom.json");
      return (
        <OpticalCalibrationControls api={autoApi as never} baseUrl="http://localhost:8000" camera={{}}
          boardPath={board} intrinsicsPath="/profiles/intrinsics.json" extrinsicsPath="/profiles/extrinsics.json"
          onBoardSaved={setBoard} onTcpSaved={vi.fn()} onMocopiSaved={vi.fn()} referenceId="" />
      );
    }
    await act(async () => root.render(<AutoHarness />));
    await click("見えているタグ1枚で始める");
    const sizeInput = host.querySelector<HTMLInputElement>('input[aria-label="タグ黒枠実寸 mm"]')!;
    await act(async () => {
      Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(sizeInput, "42");
      sizeInput.dispatchEvent(new Event("input", { bubbles: true }));
    });
    await click("実寸を反映");
    expect(autoApi).toHaveBeenCalledWith(expect.stringMatching(/\/boards\/use-anchor$/), expect.objectContaining({ size_mm: 42 }));
    await click("自動連続収集を開始");
    expect(host.textContent).toContain("推定 12 枚 / 検証 8 枚");
    expect(host.textContent).toContain("RMSE 1.60 px");

    // Verify ruler-measured TCP UI with schematic guide & collapsed WIP optical pivot disclosure
    const measuredApi = vi.fn(async (path: string, _body?: unknown) => {
      if (path.endsWith("/tcp/measured")) {
        return {
          path: "/profiles/left-marker-001.json",
          board_path: "/boards/left-measured-3.json",
          mode: "marker",
          metrics: { mode: "marker_ruler_measured", marker_id: 3, size_mm: 40 },
        };
      }
      return {};
    });
    const onBoard = vi.fn();
    const onTcp = vi.fn();
    await act(async () => root.render(
      <OpticalCalibrationControls api={measuredApi as never} baseUrl="http://localhost:8000" camera={{}}
        boardPath="/boards/custom.json" intrinsicsPath="/profiles/intrinsics.json" extrinsicsPath="/profiles/extrinsics.json"
        onBoardSaved={onBoard} onTcpSaved={onTcp} onMocopiSaved={vi.fn()} referenceId="" />,
    ));
    expect(host.textContent).toContain("可動指の付け根ピン中心");
    const wipDetails = Array.from(host.querySelectorAll("details")).find(el => el.textContent?.includes("[開発中 / 実験用]"));
    expect(wipDetails).toBeTruthy();
    expect(wipDetails!.open).toBe(false);
    await click("90° 時計回り");
    const mSizeInput = Array.from(host.querySelectorAll("label")).find(l => l.textContent?.includes("黒枠の一辺の実寸"))!.querySelector("input")!;
    await act(async () => {
      Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(mSizeInput, "40");
      mSizeInput.dispatchEvent(new Event("input", { bubbles: true }));
    });
    await click("定規実測値で TCP を保存");
    expect(measuredApi).toHaveBeenCalledWith(expect.stringMatching(/\/calibration\/tcp\/measured$/), expect.objectContaining({
      side: "left",
      marker_id: 3,
      size_mm: 40,
      face: "outer_side",
      sticker_rotation_deg: 90,
      tcp_in_marker_mm: [-2, 17.9, -54.9],
    }));
    expect(onBoard).toHaveBeenCalledWith("/boards/left-measured-3.json");
    expect(onTcp).toHaveBeenCalledWith("left", "/profiles/left-marker-001.json");
  } finally {
    await act(async () => root.unmount());
    host.remove();
  }
});

