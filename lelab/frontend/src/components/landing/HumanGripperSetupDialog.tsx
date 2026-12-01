import { type FormEvent, useEffect, useRef, useState } from "react";
import { Button } from "@/components/ui/button";
import {
  Dialog,
  DialogContent,
  DialogDescription,
  DialogFooter,
  DialogHeader,
  DialogTitle,
  DialogTrigger,
} from "@/components/ui/dialog";
import { Input } from "@/components/ui/input";
import { Label } from "@/components/ui/label";
import PortDetectionModal from "@/components/ui/PortDetectionModal";
import { useApi } from "@/contexts/ApiContext";
import { apiRequest } from "@/lib/apiClient";
import { listSelectableSerialPorts } from "@/lib/serialPorts";

interface MotorSetupResult {
  name: string;
  motor_id: number;
  baudrate: number;
}

interface GripperCalibrationStatus {
  session_id: string | null;
  calibration_active: boolean;
  status: "connecting" | "waiting" | "capturing" | "stopping" | "completed" | "idle" | "error";
  message: string;
  step: number;
  total_steps: number;
}

const selectClassName = "h-10 w-full rounded-md border border-gray-700 bg-gray-800 px-3 text-sm";

export default function HumanGripperSetupDialog() {
  const { baseUrl, fetchWithHeaders } = useApi();
  const [open, setOpen] = useState(false);
  const [name, setName] = useState("");
  const [model, setModel] = useState("sts3215");
  const [motorId, setMotorId] = useState("1");
  const [port, setPort] = useState("");
  const [ports, setPorts] = useState<string[]>([]);
  const [findingPort, setFindingPort] = useState(false);
  const findPortButton = useRef<HTMLButtonElement>(null);
  const [scanning, setScanning] = useState(false);
  const [submitting, setSubmitting] = useState(false);
  const [feedback, setFeedback] = useState<{ message: string; error: boolean } | null>(null);
  const [sessionId, setSessionId] = useState<string | null>(null);
  const [calibration, setCalibration] = useState<GripperCalibrationStatus | null>(null);
  const canSubmit = name && port && model.trim() && motorId && !scanning && !findingPort && !submitting;
  const savingCalibration = calibration?.status === "capturing" && calibration.step === calibration.total_steps;

  useEffect(() => {
    if (!sessionId) return;
    const controller = new AbortController();
    let timer: number | undefined;
    let finished = false;
    const poll = async () => {
      try {
        const status = await apiRequest<GripperCalibrationStatus>(baseUrl, fetchWithHeaders, "/calibration-status", {
          signal: controller.signal,
        });
        if (controller.signal.aborted) return;
        if (status.session_id !== sessionId || !status.calibration_active) {
          finished = true;
          setSessionId(null);
          setCalibration(null);
          setFeedback({
            message: status.session_id === sessionId ? status.message : "The gripper calibration has ended.",
            error: status.status === "error",
          });
          return;
        }
        setCalibration(status);
      } catch (error) {
        if (controller.signal.aborted) return;
        setFeedback({ message: error instanceof Error ? error.message : String(error), error: true });
      }
      timer = window.setTimeout(poll, 400);
    };
    const stopOnLeave = () => {
      if (!finished) {
        void fetchWithHeaders(`${baseUrl}/stop-calibration?session_id=${sessionId}`, {
          method: "POST",
          keepalive: true,
        }).catch(() => undefined);
      }
    };
    void poll();
    window.addEventListener("pagehide", stopOnLeave);
    return () => {
      controller.abort();
      window.clearTimeout(timer);
      window.removeEventListener("pagehide", stopOnLeave);
      stopOnLeave();
    };
  }, [baseUrl, fetchWithHeaders, sessionId]);

  const scanPorts = async (preferredPort?: string) => {
    setScanning(true);
    setFeedback(null);
    try {
      const options = await listSelectableSerialPorts(baseUrl, fetchWithHeaders);
      setPorts(options);
      setPort((previous) => {
        const selected = preferredPort ?? previous;
        return options.includes(selected) ? selected : "";
      });
      if (preferredPort && !options.includes(preferredPort)) {
        setFeedback({ message: "The detected port is no longer connected. Reconnect the gripper and find its port again.", error: true });
      }
    } catch (error) {
      setPorts([]);
      setPort("");
      setFeedback({ message: error instanceof Error ? error.message : String(error), error: true });
    } finally {
      setScanning(false);
    }
  };

  const handleOpenChange = (nextOpen: boolean) => {
    if (submitting || sessionId || findingPort) return;
    setOpen(nextOpen);
    if (nextOpen && !scanning) void scanPorts();
  };

  const submitMotor = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    if (!canSubmit) return;
    setSubmitting(true);
    setFeedback(null);
    try {
      const body = { name, port, model: model.trim(), motor_id: Number(motorId) };
      if ((event.nativeEvent as SubmitEvent).submitter?.getAttribute("value") === "calibrate") {
        const result = await apiRequest<{ session_id: string }>(
          baseUrl, fetchWithHeaders, "/start-human-gripper-calibration",
          { method: "POST", body, action: "Start calibration" },
        );
        setSessionId(result.session_id);
        return;
      }
      const result = await apiRequest<MotorSetupResult>(baseUrl, fetchWithHeaders, "/setup-human-gripper", {
        method: "POST",
        body,
        action: "Motor setup",
      });
      setFeedback({
        message: `${result.name} set to motor ID ${result.motor_id} at ${result.baudrate.toLocaleString()} baud.`,
        error: false,
      });
    } catch (error) {
      setFeedback({ message: error instanceof Error ? error.message : String(error), error: true });
    } finally {
      setSubmitting(false);
    }
  };

  const sendCalibrationCommand = async (command: "capture" | "cancel") => {
    if (!sessionId || submitting) return;
    const step = calibration?.step;
    const path = command === "capture"
      ? `/complete-calibration-step?session_id=${sessionId}&step=${step}`
      : `/stop-calibration?session_id=${sessionId}`;
    setSubmitting(true);
    setFeedback(null);
    try {
      const result = await apiRequest<{ success: boolean; message: string }>(baseUrl, fetchWithHeaders, path, {
        method: "POST",
      });
      if (!result.success) throw new Error(result.message);
      setCalibration((current) => {
        if (!current || current.step !== step) return current;
        return command === "capture"
          ? { ...current, status: "capturing", message: "Reading the gripper position…" }
          : { ...current, status: "stopping", message: "Stopping calibration…" };
      });
    } catch (error) {
      setFeedback({ message: error instanceof Error ? error.message : String(error), error: true });
    } finally {
      setSubmitting(false);
    }
  };

  return (
    <Dialog open={open} onOpenChange={handleOpenChange}>
      <DialogTrigger asChild>
        <Button
          type="button"
          variant="outline"
          className="w-full border-gray-700 bg-gray-900 text-gray-200 hover:bg-gray-700 hover:text-white"
        >
          Human Gripper Motor Setup
        </Button>
      </DialogTrigger>
      <DialogContent className="border-gray-800 bg-gray-900 text-white" hideClose={submitting || !!sessionId}>
        <DialogHeader>
          <DialogTitle>Human Gripper Motor Setup</DialogTitle>
          <DialogDescription className="text-gray-400">
            Connect only the selected gripper motor to the controller. Set its ID and baud rate, then calibrate its opening range by hand.
          </DialogDescription>
        </DialogHeader>
        {sessionId ? (
          <div className="space-y-4" aria-busy={submitting}>
            <div role="status" className="space-y-1">
              {!!calibration?.step && (
                <p className="text-sm text-gray-400">Step {calibration.step} of {calibration.total_steps}</p>
              )}
              <p>{calibration?.message ?? "Connecting to gripper…"}</p>
            </div>
            <DialogFooter className="gap-2">
              <Button
                type="button"
                variant="outline"
                className="border-gray-700 bg-gray-900 hover:bg-gray-700 hover:text-white"
                disabled={submitting || savingCalibration || calibration?.status === "stopping"}
                onClick={() => void sendCalibrationCommand("cancel")}
              >
                Cancel Calibration
              </Button>
              <Button
                type="button"
                disabled={submitting || calibration?.status !== "waiting"}
                onClick={() => void sendCalibrationCommand("capture")}
              >
                {calibration && calibration.step === calibration.total_steps
                  ? "Save Calibration"
                  : "Capture Position"}
              </Button>
            </DialogFooter>
          </div>
        ) : (
          <form onSubmit={submitMotor} className="space-y-4" aria-busy={submitting}>
            <fieldset disabled={submitting || findingPort} className="space-y-4">
              <div className="space-y-2">
                <Label htmlFor="human-gripper-name">Gripper</Label>
                <select
                  id="human-gripper-name"
                  value={name}
                  onChange={(event) => { setName(event.target.value); setPort(""); }}
                  className={selectClassName}
                  required
                >
                  <option value="" disabled>Select a gripper</option>
                  <option value="HumanGripper_L">HumanGripper_L</option>
                  <option value="HumanGripper_R">HumanGripper_R</option>
                </select>
              </div>
              <div className="space-y-2">
                <Label htmlFor="human-gripper-port">Serial port</Label>
                <div className="flex flex-wrap gap-2">
                  <select
                    id="human-gripper-port"
                    value={port}
                    onChange={(event) => setPort(event.target.value)}
                    className={`${selectClassName} min-w-44 flex-1`}
                    disabled={scanning}
                    required
                  >
                    <option value="" disabled>
                      {scanning ? "Scanning…" : ports.length ? "Select a port" : "No ports found"}
                    </option>
                    {ports.map((option) => <option key={option} value={option}>{option}</option>)}
                  </select>
                  <Button
                    type="button"
                    variant="outline"
                    onClick={() => void scanPorts()}
                    disabled={scanning}
                    className="border-gray-700 bg-gray-900 hover:bg-gray-700 hover:text-white"
                  >
                    Refresh
                  </Button>
                  <Button
                    ref={findPortButton}
                    type="button"
                    variant="outline"
                    onClick={() => setFindingPort(true)}
                    disabled={!name || scanning}
                    className="border-gray-700 bg-gray-900 hover:bg-gray-700 hover:text-white"
                  >
                    Find port
                  </Button>
                </div>
              </div>
              <div className="grid grid-cols-2 gap-3">
                <div className="space-y-2">
                  <Label htmlFor="human-gripper-model">Motor model</Label>
                  <Input
                    id="human-gripper-model"
                    value={model}
                    onChange={(event) => setModel(event.target.value)}
                    className="border-gray-700 bg-gray-800"
                    required
                  />
                </div>
                <div className="space-y-2">
                  <Label htmlFor="human-gripper-id">Motor ID</Label>
                  <Input
                    id="human-gripper-id"
                    type="number"
                    min={0}
                    max={252}
                    value={motorId}
                    onChange={(event) => setMotorId(event.target.value)}
                    className="border-gray-700 bg-gray-800"
                    required
                  />
                </div>
              </div>
            </fieldset>
            <DialogFooter className="gap-2">
              <Button
                type="submit"
                variant="outline"
                className="border-gray-700 bg-gray-900 hover:bg-gray-700 hover:text-white"
                disabled={!canSubmit}
              >
                {submitting ? "Working…" : "Set Up Motor"}
              </Button>
              <Button type="submit" value="calibrate" disabled={!canSubmit}>
                Calibrate
              </Button>
            </DialogFooter>
          </form>
        )}
        {feedback && (
          <p
            role={feedback.error ? "alert" : "status"}
            className={feedback.error ? "text-sm text-red-300" : "text-sm text-green-300"}
          >
            {feedback.message}
          </p>
        )}
        <PortDetectionModal open={findingPort} onOpenChange={setFindingPort} robotType="human-gripper"
          targetLabel={name} onPortDetected={(detectedPort) => void scanPorts(detectedPort)}
          onCloseAutoFocus={(event) => {
            event.preventDefault();
            findPortButton.current?.focus();
          }} />
      </DialogContent>
    </Dialog>
  );
}
