import { useState } from "react";
import { Button } from "@/components/ui/button";

const inputs = [
  ["pose_fit", "Position / orientation fit Raw folder"],
  ["pose_validation", "Independent position / orientation Raw folder"],
  ["sensor_id", "Sensor ID"],
  ["mount_id", "Mount ID"],
  ["physical_contact_evidence", "How the fixed CAD corner was matched to the gripper"],
  ["table", "Base table origin / inward point / along-edge point, three XYZ lines in metres"],
  ["position_fit", "Registration fit, time (s) and Base XYZ (m) on each line"],
  ["position_validation", "Independent registration, time (s) and Base XYZ (m) on each line"],
  ["orientation_fit", "Orientation fit, time (s) and signed axes along table +X and +Z"],
  ["orientation_validation", "Independent orientation, time (s) and signed axes along table +X and +Z"],
  ["max_registration_mm", "Position tolerance (mm, optional; default 5 or 40 in Mocopi mode)"],
  ["max_orientation_deg", "Orientation tolerance (deg, optional; default 3 or 20 in Mocopi mode)"],
  ["human_closed_count", "Closed HumanGripper encoder count"],
  ["motor_calibration", "HumanGripper motor calibration JSON path"],
  ["gripper_basis", "Physical angle measurement method"],
  ["gripper_fit", "Gripper fit, encoder count / physical degrees / CAD degrees, one sample per line"],
  ["gripper_validation", "Independent gripper measurements, same format"],
  ["gripper_limits", "Safe CAD degrees, lower and upper"],
  ["gripper_max_deg", "Maximum independent gripper error (degrees)"],
] as const;

function lines(text: string) {
  return text.trim().split("\n").filter(Boolean).map(row => row.trim().split(/[ ,]+/));
}

function numbers(text: string, size: number) {
  const rows = lines(text).map(row => row.map(Number));
  if (!rows.length || rows.some(row => row.length !== size || row.some(value => !Number.isFinite(value)))) {
    throw new Error(`Enter ${size} numbers per line.`);
  }
  return rows;
}

export default function TableCalibrationMeasurements({
  disabled, submit, error, useSavedGripper,
}: { disabled: boolean; submit: (values: unknown) => void; error: (message: string) => void; useSavedGripper: boolean }) {
  const [values, setValues] = useState<Record<string, string>>({});
  function build() {
    try {
      const marks = numbers(values.table ?? "", 3);
      if (marks.length !== 3) throw new Error("Enter three table reference points.");
      const required = ["sensor_id", "mount_id", "physical_contact_evidence", "pose_fit", "pose_validation"];
      if (!useSavedGripper) required.push("motor_calibration", "gripper_basis");
      for (const key of required) {
        if (!values[key]?.trim()) throw new Error("Fill in all measured calibration fields.");
      }
      submit({
        ...values,
        table_marks_base_m: { origin: marks[0], x_inward: marks[1], y_along: marks[2] },
        position_fit: numbers(values.position_fit ?? "", 4),
        position_validation: numbers(values.position_validation ?? "", 4),
        orientation_fit: lines(values.orientation_fit ?? ""),
        orientation_validation: lines(values.orientation_validation ?? ""),
        ...(!useSavedGripper && {
          human_closed_count: numbers(values.human_closed_count ?? "", 1)[0][0],
          gripper_fit: numbers(values.gripper_fit ?? "", 3),
          gripper_validation: numbers(values.gripper_validation ?? "", 3),
          gripper_limits: numbers(values.gripper_limits ?? "", 2)[0],
          gripper_max_deg: numbers(values.gripper_max_deg ?? "", 1)[0][0],
        }),
      });
    } catch (e) { error((e as Error).message); }
  }
  return <details className="space-y-3 rounded-lg border p-3">
    <summary className="cursor-pointer text-sm font-medium">Enter table measurements</summary>
    <div className="grid gap-3 sm:grid-cols-2">
      {inputs.filter(([key]) => !useSavedGripper || (key !== "human_closed_count" && !key.startsWith("gripper_"))).map(([key, label]) => <label key={key} className="grid gap-1 text-sm text-muted-foreground">
        {label}{key === "motor_calibration" && useSavedGripper && " (optional if saved by LeLab)"}
        <textarea rows={key.endsWith("_fit") || key.endsWith("_validation") || key === "table" ? 3 : 1}
          className="rounded-md border bg-background p-2 text-foreground" value={values[key] ?? ""}
          onChange={e => setValues(old => ({ ...old, [key]: e.target.value }))} />
      </label>)}
    </div>
    <Button disabled={disabled} onClick={build}>Build calibration from measurements</Button>
  </details>;
}
