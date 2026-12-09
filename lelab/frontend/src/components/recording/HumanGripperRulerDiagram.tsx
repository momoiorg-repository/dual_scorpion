import { useId, useState } from "react";
import { CAD_SIDE_PATHS_MM, CAD_TOP_RIGHT_PATHS_MM, type CadViewPaths } from "./humanGripperCadPaths";

export type GripperSide = "left" | "right";

interface HumanGripperRulerDiagramProps {
  side: GripperSide;
  xyzMm: [number, number, number];
  onSelectSide?: (side: GripperSide) => void;
  showSideToggle?: boolean;
}

function clamp(value: number, min: number, max: number): number {
  if (!Number.isFinite(value)) return 0;
  return Math.max(min, Math.min(max, value));
}

export function CadSilhouetteLayer({ paths, transform }: { paths: CadViewPaths; transform?: string }) {
  return (
    <g transform={transform}>
      {/* Fixed camera mount / chassis */}
      <path d={paths.mount} fill="#334155" fillRule="evenodd" stroke="#94a3b8" strokeWidth="0.9" opacity="0.92" />
      {/* Rear wrist servo horn */}
      <path d={paths.horn} fill="#475569" stroke="#cbd5e1" strokeWidth="0.8" />
      {/* Gripper servo housing */}
      <path d={paths.motor} fill="#1e293b" stroke="#64748b" strokeWidth="0.9" />
      {/* Moving jaw (link_8) centered at Joint 8 pin = (0,0) */}
      <path d={paths.movingJaw} fill="#b45309" fillOpacity="0.85" fillRule="evenodd" stroke="#fbbf24" strokeWidth="1.0" />
      {/* Fixed & moving TPU hex pads */}
      <path d={paths.fixedTpu} fill="#0f766e" fillOpacity="0.9" stroke="#2dd4bf" strokeWidth="0.85" />
      <path d={paths.movingTpu} fill="#047857" fillOpacity="0.9" stroke="#34d399" strokeWidth="0.85" />
      {/* Wrist camera (Innomaker U20CAM) */}
      <path d={paths.camBoard} fill="#065f46" stroke="#34d399" strokeWidth="0.85" />
      <path d={paths.camConnector} fill="#475569" stroke="#94a3b8" strokeWidth="0.7" />
      <path d={paths.camHousing} fill="#0f172a" stroke="#93c5fd" strokeWidth="0.9" />
      <path d={paths.camLens} fill="#1d4ed8" stroke="#bfdbfe" strokeWidth="0.9" />
    </g>
  );
}

export function HumanGripperRulerDiagram({
  side,
  xyzMm,
  onSelectSide,
  showSideToggle = false,
}: HumanGripperRulerDiagramProps) {
  const [wx, wy, wz] = xyzMm;

  // Side view SVG coords (in mm): x = +Y_mm (forward toward fingers), y = -Z_mm (+Z up toward camera).
  // Sensor in TCP coords is (-wx, -wy, -wz) -> side SVG: sx = -wy, sy = +wz.
  const sideSx = clamp(-wy, -135, 78);
  const sideSy = clamp(wz, -68, 60);
  const sideClamped = Math.abs(-wy - sideSx) > 0.5 || Math.abs(wz - sideSy) > 0.5;

  // Top view SVG coords (in mm): x = +X_mm (right), y = -Y_mm (+Y forward away from body).
  // Sensor in TCP coords is (-wx, -wy, -wz) -> top SVG: tx = -wx, ty = +wy.
  const topTx = clamp(-wx, -78, 78);
  const topTy = clamp(wy, -78, 128);
  const topClamped = Math.abs(-wx - topTx) > 0.5 || Math.abs(wy - topTy) > 0.5;

  const isZeroOffset = Math.hypot(wx, wy, wz) < 1;
  const hasDiagonalSide = Math.abs(wy) >= 4 && Math.abs(wz) >= 4;
  const hasDiagonalTop = Math.abs(wy) >= 4 && Math.abs(wx) >= 4;
  const uid = useId().replace(/:/g, "");
  const arrowYId = `${uid}-arrow-y`;
  const arrowZId = `${uid}-arrow-z`;
  const arrowXId = `${uid}-arrow-x`;
  const [viewMode, setViewMode] = useState<"both" | "side" | "top">("both");
  const sideLabel = side === "left" ? "左手 (Left)" : "右手 (Right)";

  return (
    <div
      className="space-y-2 rounded-lg border border-border/80 bg-slate-950/80 p-3 text-slate-100"
      aria-label={`手首MocopiセンサーからTCPピンまでの実機CAD測定図（${sideLabel}）`}
    >
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex flex-wrap items-center gap-1.5 text-[11px]">
          <span className="inline-flex items-center gap-1 rounded bg-emerald-500/15 px-1.5 py-0.5 font-medium text-emerald-300">
            ● 始点: Mocopi 中心
          </span>
          <span className="inline-flex items-center gap-1 rounded bg-red-500/20 px-1.5 py-0.5 font-medium text-red-300">
            ◎ 終点: TCP (Joint 8 ピン軸)
          </span>
        </div>
        <div className="flex flex-wrap items-center gap-1.5">
          <div className="inline-flex rounded border border-slate-700 bg-slate-900 p-0.5 text-[11px]" role="group" aria-label="拡大表示切替">
            {([["both", "両方表示"], ["side", "側面拡大"], ["top", "上面拡大"]] as const).map(([modeKey, label]) => (
              <button
                key={modeKey}
                type="button"
                onClick={() => setViewMode(modeKey)}
                className={`rounded px-2 py-0.5 transition-colors ${
                  viewMode === modeKey ? "bg-emerald-600 font-medium text-white" : "text-slate-300 hover:text-white"
                }`}
              >
                {label}
              </button>
            ))}
          </div>
          {showSideToggle && onSelectSide && (
            <div className="inline-flex rounded border border-slate-700 bg-slate-900 p-0.5 text-[11px]" role="group" aria-label="図の左右表示切替">
              {(["left", "right"] as const).map(candidate => (
                <button
                  key={candidate}
                  type="button"
                  onClick={() => onSelectSide(candidate)}
                  className={`rounded px-2 py-0.5 transition-colors ${
                    side === candidate ? "bg-sky-600 font-medium text-white" : "text-slate-300 hover:text-white"
                  }`}
                >
                  {candidate === "left" ? "左手 CAD" : "右手 CAD"}
                </button>
              ))}
            </div>
          )}
        </div>
      </div>

      <div className="grid gap-2.5">
        {/* ① Side View: +Y right (fingertips), +Z up (wrist camera) */}
        {viewMode !== "top" && (
        <svg
          viewBox="-152 -82 246 156"
          className={`w-full rounded border border-slate-800 bg-slate-950/90 ${viewMode === "side" ? "min-h-[300px]" : "min-h-[210px]"}`}
          role="img"
          aria-label="横から見た手首MocopiセンサーからTCPピンまでの実機CADガイド"
        >
          <defs>
            <marker id={`${arrowYId}-s`} viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#fbbf24" />
            </marker>
            <marker id={`${arrowZId}-s`} viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#38bdf8" />
            </marker>
          </defs>

          {/* Millimeter background reference grid */}
          <g stroke="#1e293b" strokeWidth="0.5">
            {[-100, -50, 0, 50].map(gx => (
              <line key={`sgx${gx}`} x1={gx} y1={-70} x2={gx} y2={64} />
            ))}
            {[-50, 0, 50].map(gy => (
              <line key={`sgy${gy}`} x1={-148} y1={gy} x2={90} y2={gy} />
            ))}
          </g>

          {/* Header inside view */}
          <text x="-148" y="-71" fill="#e2e8f0" fontSize="6.8" fontWeight="bold">
            ① 横から見た実機 ({side === "left" ? "左" : "右"} · 指先 +Y 右 / カメラ +Z 上)
          </text>

          {/* Subtle forearm & wrist band silhouette positioned relative to sensor */}
          {!isZeroOffset && (
            <g opacity="0.55">
              <path
                d={`M -150 ${sideSy - 13} L ${Math.max(-130, sideSx + 14)} ${sideSy - 10} Q ${Math.max(-122, sideSx + 18)} ${sideSy} ${Math.max(-130, sideSx + 14)} ${sideSy + 10} L -150 ${sideSy + 13} Z`}
                fill="#1e293b"
                stroke="#475569"
                strokeWidth="0.7"
              />
              <rect
                x={sideSx - 9}
                y={sideSy - 11}
                width="18"
                height="22"
                rx="2.5"
                fill="#064e3b"
                stroke="#34d399"
                strokeWidth="0.9"
              />
              <text x={Math.max(-145, sideSx - 12)} y={sideSy + 19} fill="#34d399" fontSize="5.6">
                手首バンド(装着位置)
              </text>
            </g>
          )}

          {/* Real Dual Scorpion With-Camera CAD Side View */}
          <CadSilhouetteLayer paths={CAD_SIDE_PATHS_MM} />

          {/* Diagonal vs Orthogonal ruler lines */}
          {hasDiagonalSide && (
            <line
              x1={sideSx}
              y1={sideSy}
              x2={0}
              y2={0}
              stroke="#f43f5e"
              strokeWidth="1.0"
              strokeDasharray="2.5 2"
              opacity="0.8"
            />
          )}
          {!isZeroOffset && (
            <>
              {/* Orthogonal L-guide corner */}
              {Math.abs(wy) >= 2 && (
                <line
                  x1={sideSx}
                  y1={sideSy}
                  x2={0}
                  y2={sideSy}
                  stroke="#fbbf24"
                  strokeWidth="1.5"
                  markerEnd={`url(#${arrowYId}-s)`}
                />
              )}
              {Math.abs(wz) >= 2 && (
                <>
                  <line x1={0} y1={sideSy} x2={0} y2={0} stroke="#38bdf8" strokeWidth="1.5" markerEnd={`url(#${arrowZId}-s)`} />
                  <line x1={-3} y1={sideSy} x2={3} y2={sideSy} stroke="#38bdf8" strokeWidth="0.7" />
                </>
              )}
            </>
          )}

          {/* Mocopi Sensor Center Marker */}
          <g transform={`translate(${sideSx}, ${sideSy})`}>
            <circle r="4.2" fill="#10b981" stroke="#ecfdf5" strokeWidth="1.1" />
            <circle r="1.4" fill="#064e3b" />
          </g>

          {/* TCP (Joint 8 pin / link_8 origin) Crosshair */}
          <g>
            <circle cx="0" cy="0" r="5.2" fill="none" stroke="#ef4444" strokeWidth="1.3" />
            <circle cx="0" cy="0" r="2.1" fill="#ef4444" stroke="#ffffff" strokeWidth="0.6" />
            <line x1="-8" y1="0" x2="8" y2="0" stroke="#f87171" strokeWidth="0.6" />
            <line x1="0" y1="-8" x2="0" y2="8" stroke="#f87171" strokeWidth="0.6" />
          </g>

          {/* Hardware landmarks pointing at actual CAD parts */}
          <text x="-8" y="-56" fill="#93c5fd" fontSize="5.8" fontWeight="bold">
            ← カメラ (25°下向き)
          </text>
          <line x1="5" y1="-2" x2="14" y2="-11" stroke="#f87171" strokeWidth="0.75" />
          <text x="15" y="-12" fill="#fca5a5" fontSize="6.0" fontWeight="bold">
            TCP: Joint 8 ピン上端
          </text>
          <text x="27" y="4" fill="#fde68a" fontSize="5.4">
            動く指
          </text>
          <text x="-11" y="45" fill="#94a3b8" fontSize="5.2">
            モーターケース
          </text>
          <text x="38" y="37" fill="#5eead4" fontSize="5.4">
            TPU指先 (+83mm) ↑
          </text>

          {/* Live ruler readout banner inside SVG */}
          <text x="-148" y="69" fill="#fbbf24" fontSize="6.2" fontWeight="bold">
            水平 Y = {wy} mm {Math.abs(wz) >= 1 ? ` /  上下 Z = ${wz} mm` : ""}
            {hasDiagonalSide ? "  (※赤い斜め直線ではなく直角に測る)" : ""}
            {sideClamped ? " [縮尺表示]" : ""}
          </text>
        </svg>
        )}

        {/* ② Top View: +Y up (fingertips), +X right */}
        {viewMode !== "side" && (
        <svg
          viewBox="-84 -92 168 202"
          className={`w-full rounded border border-slate-800 bg-slate-950/90 ${viewMode === "top" ? "min-h-[300px]" : "min-h-[195px]"}`}
          role="img"
          aria-label="上から見たXとYのプラスマイナス方向（実機CAD）"
        >
          <defs>
            <marker id={`${arrowYId}-t`} viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#fbbf24" />
            </marker>
            <marker id={`${arrowXId}-t`} viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#fb7185" />
            </marker>
          </defs>
          {/* Reference grid */}
          <g stroke="#1e293b" strokeWidth="0.5">
            {[-50, 0, 50].map(gx => (
              <line key={`tgx${gx}`} x1={gx} y1={-84} x2={gx} y2={104} />
            ))}
            {[-50, 0, 50, 100].map(gy => (
              <line key={`tgy${gy}`} x1={-80} y1={gy} x2={80} y2={gy} />
            ))}
          </g>

          <text x="-80" y="-82" fill="#e2e8f0" fontSize="6.6" fontWeight="bold">
            ② 上から ({side === "left" ? "左手" : "右手"} · +Y前 / +X右)
          </text>

          {/* CAD mirrored cleanly across X=0 for left arm */}
          <CadSilhouetteLayer
            paths={CAD_TOP_RIGHT_PATHS_MM}
            transform={side === "left" ? "scale(-1, 1)" : undefined}
          />

          {/* Orthogonal Y then X ruler guide */}
          {hasDiagonalTop && (
            <line
              x1={topTx}
              y1={topTy}
              x2={0}
              y2={0}
              stroke="#f43f5e"
              strokeWidth="0.9"
              strokeDasharray="2.5 2"
              opacity="0.8"
            />
          )}
          {!isZeroOffset && (
            <>
              {Math.abs(wy) >= 2 && (
                <line
                  x1={topTx}
                  y1={topTy}
                  x2={topTx}
                  y2={0}
                  stroke="#fbbf24"
                  strokeWidth="1.5"
                  markerEnd={`url(#${arrowYId}-t)`}
                />
              )}
              {Math.abs(wx) >= 2 && (
                <line
                  x1={topTx}
                  y1={0}
                  x2={0}
                  y2={0}
                  stroke="#fb7185"
                  strokeWidth="1.5"
                  markerEnd={`url(#${arrowXId}-t)`}
                />
              )}
            </>
          )}

          {/* Mocopi Sensor Center Marker */}
          <g transform={`translate(${topTx}, ${topTy})`}>
            <circle r="4.2" fill="#10b981" stroke="#ecfdf5" strokeWidth="1.1" />
            <circle r="1.4" fill="#064e3b" />
            <text x={topTx > 20 ? -42 : 7} y="3" fill="#34d399" fontSize="5.6" fontWeight="bold">
              Mocopi中心
            </text>
          </g>

          {/* TCP (Joint 8 pin / link_8 origin) */}
          <g>
            <circle cx="0" cy="0" r="5" fill="none" stroke="#ef4444" strokeWidth="1.3" />
            <circle cx="0" cy="0" r="2" fill="#ef4444" stroke="#ffffff" strokeWidth="0.6" />
          </g>

          {/* Axis compass at bottom right */}
          <g transform="translate(36, 74)">
            <line x1="0" y1="0" x2="26" y2="0" stroke="#fb7185" strokeWidth="1.3" markerEnd={`url(#${arrowXId}-t)`} />
            <text x="16" y="-4" fill="#fda4af" fontSize="5.8">+X 右</text>
            <line x1="0" y1="0" x2="0" y2="-26" stroke="#fbbf24" strokeWidth="1.3" markerEnd={`url(#${arrowYId}-t)`} />
            <text x="-12" y="-29" fill="#fde68a" fontSize="5.8">+Y 指先</text>
          </g>

          {/* Annotations tied to actual arm side */}
          <text x={side === "left" ? 18 : -58} y="-38" fill="#cbd5e1" fontSize="5.4">
            固定指
          </text>
          <text x={side === "left" ? -34 : 8} y="-38" fill="#fcd34d" fontSize="5.4">
            動く指
          </text>
          <text x={side === "left" ? 12 : -58} y="2" fill="#fca5a5" fontSize="5.6" fontWeight="bold">
            ← TCP (Joint 8)
          </text>

          <text x="-80" y="104" fill="#cbd5e1" fontSize="6.0">
            入力中: X={wx} / Y={wy} / Z={wz} mm{topClamped ? " [縮尺]" : ""}
          </text>
        </svg>
        )}
      </div>

      <p className="text-[11px] leading-relaxed text-slate-300">
        <strong className="text-slate-100">実機CAD基準寸法：</strong>
        TCP = <span className="text-amber-300">動く指（Joint 8）回転ピン上端</span>（モーターケース上面）。
        長さ XYZ はセンサー固定座標のため腕ごと動かしても変わりませんが、<strong>手首関節を曲げると距離が変わるため、手首は極力まっすぐ固定</strong>して測ってください。
      </p>
    </div>
  );
}
