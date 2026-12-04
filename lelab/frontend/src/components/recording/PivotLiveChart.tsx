import { CartesianGrid, Line, LineChart, ReferenceLine, ResponsiveContainer, XAxis, YAxis } from "recharts";

type PivotPoint = {
  elapsed_s: number;
  first_axis_deg: number;
  second_axis_deg: number;
  inlier_percent: number | null;
};

export type PivotProgress = {
  second_axis_deg_target: number;
  inlier_percent_target: number;
  contact_threshold_mm: number;
  points: PivotPoint[];
};

export default function PivotLiveChart({ progress, duration, title = "収録中の目安", completed = false }: {
  progress: PivotProgress; duration: number; title?: string; completed?: boolean;
}) {
  const current = progress.points.at(-1);
  const secondAxis = current?.second_axis_deg;
  const inliers = current?.inlier_percent;
  const axisTarget = progress.second_axis_deg_target;
  const inlierTarget = progress.inlier_percent_target;
  const hint = inliers != null && inliers < inlierTarget
    ? "固定指の角が同じ印に当たっているか確認してください。"
    : secondAxis != null && secondAxis < axisTarget
      ? "角をその場に保ち、今までと別の方向にも傾けてください。"
      : inliers != null ? "2つの目安に達しています。支点を保って収録を続けます。"
        : "複数の方向の動きが集まると、支点の一致率が表示されます。";

  return <section aria-label={title} className="space-y-2 rounded-md border p-3">
    <div className="flex flex-wrap items-baseline justify-between gap-1">
      <h4 className="text-sm font-medium">{title}</h4>
      <p className="text-xs text-muted-foreground">最終判定は独立した2本を比較します</p>
    </div>
    <div className="grid gap-3 sm:grid-cols-2">
      <div role="img" aria-label="2方向目の回転の広がりと基準線" className="min-w-0">
        <p className="text-xs">2方向目 <strong>{secondAxis == null ? "—" : `${secondAxis.toFixed(1)}°`}</strong> · 目安 {axisTarget}°以上</p>
        <ResponsiveContainer width="100%" height={115}>
          <LineChart data={progress.points} margin={{ top: 8, right: 16, bottom: 0, left: 0 }}>
            <CartesianGrid vertical={false} stroke="hsl(var(--border))" />
            <XAxis dataKey="elapsed_s" type="number" domain={[0, duration]} unit="秒" tick={{ fontSize: 10 }} />
            <YAxis unit="°" width={32} domain={[0, (max: number) => Math.max(8, max || 0)]} tick={{ fontSize: 10 }} />
            <ReferenceLine y={axisTarget} stroke="#64748b" strokeDasharray="4 3"
              label={{ value: `${axisTarget}°`, position: "insideTopRight", fontSize: 10 }} />
            <Line dataKey="first_axis_deg" stroke="#94a3b8" strokeWidth={1} dot={false} isAnimationActive={false} />
            <Line dataKey="second_axis_deg" stroke="#0ea5e9" strokeWidth={2} dot={false} isAnimationActive={false} />
          </LineChart>
        </ResponsiveContainer>
        <p className="text-xs text-muted-foreground">灰色は一番広がっている方向、青は2方向目</p>
      </div>
      <div role="img" aria-label="推定支点の一致率と基準線" className="min-w-0">
        <p className="text-xs">支点の一致率 <strong>{inliers == null ? "—" : `${inliers.toFixed(1)}%`}</strong> · 目安 {inlierTarget}%以上</p>
        <ResponsiveContainer width="100%" height={115}>
          <LineChart data={progress.points} margin={{ top: 8, right: 16, bottom: 0, left: 0 }}>
            <CartesianGrid vertical={false} stroke="hsl(var(--border))" />
            <XAxis dataKey="elapsed_s" type="number" domain={[0, duration]} unit="秒" tick={{ fontSize: 10 }} />
            <YAxis unit="%" width={36} domain={[0, 100]} tick={{ fontSize: 10 }} />
            <ReferenceLine y={inlierTarget} stroke="#64748b" strokeDasharray="4 3"
              label={{ value: `${inlierTarget}%`, position: "insideTopRight", fontSize: 10 }} />
            <Line dataKey="inlier_percent" stroke="#14b8a6" strokeWidth={2} dot={false} isAnimationActive={false} />
          </LineChart>
        </ResponsiveContainer>
        <p className="text-xs text-muted-foreground">今のテイクで推定した支点の {progress.contact_threshold_mm} mm 以内に入る割合</p>
      </div>
    </div>
    {!completed && <p className="text-xs">{hint}</p>}
  </section>;
}
