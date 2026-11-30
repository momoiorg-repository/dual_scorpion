import { useEffect, useState } from "react";
import { Legend, Line, LineChart, ReferenceLine, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import { useApi } from "@/contexts/ApiContext";
import { getMotion, type MotionResponse } from "@/lib/datasetApi";

interface MotionTraceProps {
  repoId: string;
  episodeIndex: number;
  currentFrame: number;
  onSeekFrame: (frameIndex: number) => void;
}

const colors = [
  "#38bdf8", "#f97316", "#a3e635", "#c084fc", "#f472b6", "#facc15", "#34d399", "#f87171",
  "#67e8f9", "#fdba74", "#d9f99d", "#ddd6fe", "#fbcfe8", "#fef08a", "#99f6e4", "#fecaca",
];

export default function MotionTrace({ repoId, episodeIndex, currentFrame, onSeekFrame }: MotionTraceProps) {
  const { baseUrl, fetchWithHeaders } = useApi();
  const [groups, setGroups] = useState<MotionResponse["groups"]>([]);
  const [selection, setSelection] = useState(0);
  const [hidden, setHidden] = useState<string[]>([]);
  const [message, setMessage] = useState<string | null>(null);

  useEffect(() => {
    const controller = new AbortController();
    setGroups([]);
    setSelection(0);
    setHidden([]);
    setMessage(null);
    getMotion(baseUrl, fetchWithHeaders, repoId, episodeIndex, controller.signal)
      .then((result) => {
        if (controller.signal.aborted) return;
        if (!result.success || !result.groups?.length) {
          setMessage(result.message ?? "No numeric action or state channels");
          return;
        }
        setGroups(result.groups);
      })
      .catch((error: unknown) => {
        if (!controller.signal.aborted) setMessage(error instanceof Error ? error.message : "Unable to read channels");
      });
    return () => controller.abort();
  }, [baseUrl, fetchWithHeaders, repoId, episodeIndex]);

  const group = groups?.[selection];
  if (!group) {
    return <p className="rounded-md border border-gray-800 p-2 text-xs text-gray-400">{message ?? "Loading channels…"}</p>;
  }
  const cursor = group.samples.find((sample) => sample.frame === currentFrame)?.time_s;
  return (
    <section aria-label="Episode channels" className="rounded-md border border-gray-800 bg-gray-950 p-2">
      <label className="text-xs text-gray-300">
        Channels{" "}
        <select
          className="rounded bg-gray-800 px-2 py-1 text-white"
          value={selection}
          onChange={(event) => {
            setSelection(Number(event.target.value));
            setHidden([]);
          }}
        >
          {groups?.map((entry, index) => (
            <option key={`${entry.feature}:${entry.unit}`} value={index}>
              {entry.feature} ({entry.unit})
            </option>
          ))}
        </select>
      </label>
      <div className="h-[244px] w-full cursor-pointer">
        <ResponsiveContainer width="100%" height="100%">
          <LineChart
            data={group.samples}
            margin={{ top: 8, right: 18, bottom: 15, left: 12 }}
            onClick={(event) => {
              const index = Number(event?.activeTooltipIndex);
              if (Number.isInteger(index) && group.samples[index]) onSeekFrame(group.samples[index].frame);
            }}
          >
            <XAxis
              dataKey="time_s"
              type="number"
              domain={["dataMin", "dataMax"]}
              tick={{ fontSize: 10 }}
              tickFormatter={(value: number) => value.toFixed(2)}
              label={{ value: "Time (s)", position: "insideBottom", offset: -10, fontSize: 10 }}
            />
            <YAxis tick={{ fontSize: 10 }} label={{ value: group.unit, angle: -90, position: "insideLeft", fontSize: 10 }} />
            <Tooltip labelFormatter={(value: number) => `${Number(value).toFixed(3)} s`} />
            <Legend
              verticalAlign="top"
              wrapperStyle={{ fontSize: 10 }}
              onClick={(entry) => {
                const id = String(entry.dataKey);
                setHidden((previous) => previous.includes(id) ? previous.filter((item) => item !== id) : [...previous, id]);
              }}
            />
            {group.series.map((series, index) => (
              <Line
                key={series.id}
                dataKey={series.id}
                name={series.name}
                hide={hidden.includes(series.id)}
                stroke={colors[index % colors.length]}
                strokeDasharray={index >= colors.length ? "4 2" : undefined}
                isAnimationActive={false}
                dot={false}
                connectNulls={false}
              />
            ))}
            {cursor !== undefined && <ReferenceLine x={cursor} stroke="#e5e7eb" />}
          </LineChart>
        </ResponsiveContainer>
      </div>
    </section>
  );
}
