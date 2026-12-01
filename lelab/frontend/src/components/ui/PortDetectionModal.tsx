import React, { useEffect, useRef, useState } from "react";
import { Button } from "@/components/ui/button";
import {
  Dialog,
  DialogContent,
  DialogHeader,
  DialogTitle,
  DialogDescription,
} from "@/components/ui/dialog";
import { Loader2, CheckCircle, AlertCircle } from "lucide-react";
import { useToast } from "@/hooks/use-toast";
import { useApi } from "@/contexts/ApiContext";
import { listSelectableSerialPorts } from "@/lib/serialPorts";

interface PortDetectionModalProps {
  open: boolean;
  onOpenChange: (open: boolean) => void;
  robotType: "leader" | "follower" | "human-gripper";
  targetLabel?: string;
  skipLegacySave?: boolean;
  onPortDetected: (port: string) => void;
  onCloseAutoFocus?: (event: Event) => void;
}

const SUCCESS_HOLD_MS = 2000;

const PortDetectionModal: React.FC<PortDetectionModalProps> = ({
  open,
  onOpenChange,
  robotType,
  targetLabel,
  skipLegacySave = false,
  onPortDetected,
  onCloseAutoFocus,
}) => {
  const isGripper = robotType === "human-gripper";
  const displayTarget = targetLabel || robotType;
  const deviceLabel = isGripper ? displayTarget : `${displayTarget} arm`;
  const [step, setStep] = useState<"preparing" | "detecting" | "reconnecting" | "success" | "error">(
    "preparing"
  );
  const [detectedPort, setDetectedPort] = useState<string>("");
  const [error, setError] = useState<string>("");
  const abortRef = useRef<AbortController | null>(null);
  const successTimerRef = useRef<number | null>(null);
  const { toast } = useToast();
  const { baseUrl, fetchWithHeaders } = useApi();

  const runDetection = async () => {
    abortRef.current?.abort();
    const controller = new AbortController();
    abortRef.current = controller;
    const { signal } = controller;
    setStep("preparing");
    setError("");
    setDetectedPort("");
    try {
      let portsBefore: string[];
      if (isGripper) {
        portsBefore = await listSelectableSerialPorts(baseUrl, fetchWithHeaders, signal);
        if (!portsBefore.length) throw new Error(`Connect ${deviceLabel} by USB, then try again.`);
      } else {
        const response = await fetchWithHeaders(`${baseUrl}/start-port-detection`, {
          method: "POST", body: JSON.stringify({ robot_type: robotType }), signal,
        });
        const data = await response.json();
        if (data.status !== "success") throw new Error(data.message || "Failed to start port detection");
        portsBefore = data.data.ports_before;
      }
      if (signal.aborted) return;
      setStep("detecting");

      // Poll the backend in a loop. Each call waits up to 15s for an unplug;
      // we silently retry on timeout so the user has unlimited time to read
      // and act. The loop ends on success, abort, or a non-timeout failure.
      while (!signal.aborted) {
        const response = await fetchWithHeaders(
          `${baseUrl}/detect-port-after-disconnect`,
          {
            method: "POST",
            body: JSON.stringify({ ports_before: portsBefore }),
            signal,
          }
        );
        const data = await response.json();
        if (signal.aborted) return;

        if (data.status === "success") {
          let port: string = data.port;
          if (isGripper) {
            setStep("reconnecting");
            const otherPorts = new Set(portsBefore.filter((entry) => entry !== port));
            while (!signal.aborted) {
              const connected = await listSelectableSerialPorts(baseUrl, fetchWithHeaders, signal);
              const added = connected.filter((entry) => !otherPorts.has(entry));
              if (added.length > 1) throw new Error("Multiple ports appeared. Reconnect only the selected gripper and try again.");
              if (added.length === 1) {
                port = added[0];
                break;
              }
              await new Promise((resolve) => window.setTimeout(resolve, 400));
            }
          } else if (!skipLegacySave) {
            await savePort(port, signal);
          }
          if (signal.aborted) return;
          setDetectedPort(port);
          setStep("success");
          toast({
            title: "Port Detected Successfully",
            description: `${displayTarget} port detected: ${port}`,
          });
          successTimerRef.current = window.setTimeout(() => {
            if (signal.aborted) return;
            onPortDetected(port);
            onOpenChange(false);
          }, SUCCESS_HOLD_MS);
          return;
        }

        const message =
          typeof data.message === "string"
            ? data.message
            : typeof data.detail === "string"
            ? data.detail
            : "";
        if (message.includes("Timed out")) continue;
        throw new Error(message || "Failed to detect port");
      }
    } catch (e) {
      if (signal.aborted) return;
      if (e instanceof DOMException && e.name === "AbortError") return;
      console.error("Port detection failed:", e);
      setError(e instanceof Error ? e.message : "Unknown error");
      setStep("error");
    }
  };

  const savePort = async (port: string, signal: AbortSignal) => {
    try {
      await fetchWithHeaders(`${baseUrl}/save-robot-port`, {
        method: "POST",
        body: JSON.stringify({ robot_type: robotType, port }),
        signal,
      });
    } catch (e) {
      console.error("Error saving port:", e);
    }
  };

  useEffect(() => {
    if (!open) return;
    void runDetection();
    return () => {
      abortRef.current?.abort();
      if (successTimerRef.current !== null) {
        window.clearTimeout(successTimerRef.current);
        successTimerRef.current = null;
      }
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  const handleCancel = () => {
    onOpenChange(false);
  };

  const renderStepContent = () => {
    switch (step) {
      case "preparing":
      case "detecting":
      case "reconnecting":
        return (
          <div className="space-y-6 text-center">
            <Loader2 className="w-16 h-16 text-blue-500 mx-auto animate-spin" />
            <div className="space-y-2">
              <h3 role="status" className="text-lg font-semibold text-white">
                {step === "preparing" ? "Checking connected ports…" : step === "detecting" ? `Unplug ${deviceLabel}` : `Reconnect ${deviceLabel}`}
              </h3>
              <p className="text-gray-400">
                {step === "preparing" ? "Keep the device connected until prompted." : step === "detecting"
                  ? "Disconnect only this device’s USB cable."
                  : "Plug the same USB cable back in. The connected port will be selected automatically."}
              </p>
            </div>
            <div className="flex justify-center">
              <Button
                onClick={handleCancel}
                variant="outline"
                className="border-gray-500 hover:border-gray-200 text-gray-300 hover:text-white px-8 py-2"
              >
                Cancel
              </Button>
            </div>
          </div>
        );

      case "success":
        return (
          <div className="space-y-6 text-center">
            <CheckCircle className="w-16 h-16 text-green-500 mx-auto" />
            <div className="space-y-2">
              <h3 className="text-lg font-semibold text-white">
                Port Detected
              </h3>
              <p className="text-xl font-mono text-green-400 bg-gray-800 px-4 py-2 rounded inline-block">
                {detectedPort}
              </p>
            </div>
          </div>
        );

      case "error":
        return (
          <div className="space-y-6 text-center">
            <AlertCircle className="w-16 h-16 text-red-500 mx-auto" />
            <div className="space-y-2">
              <h3 className="text-lg font-semibold text-white">
                Detection Failed
              </h3>
              <div className="bg-red-900/20 border border-red-800 rounded-lg p-3">
                <p className="text-red-400 text-sm">{error}</p>
              </div>
            </div>
            <div className="flex gap-4 justify-center">
              <Button
                onClick={() => void runDetection()}
                className="bg-blue-500 hover:bg-blue-600 text-white px-8 py-2"
              >
                Try Again
              </Button>
              <Button
                onClick={handleCancel}
                variant="outline"
                className="border-gray-500 hover:border-gray-200 text-gray-300 hover:text-white px-8 py-2"
              >
                Cancel
              </Button>
            </div>
          </div>
        );

      default:
        return null;
    }
  };

  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent onCloseAutoFocus={onCloseAutoFocus} className="bg-gray-900 border-gray-800 text-white sm:max-w-[500px] p-8">
        <DialogHeader>
          <DialogTitle className="text-white text-center text-xl font-bold">
            Port Detection
          </DialogTitle>
          <DialogDescription className="text-gray-400 text-center">
            Detect the USB port for {deviceLabel}
          </DialogDescription>
        </DialogHeader>

        <div className="py-4">{renderStepContent()}</div>
      </DialogContent>
    </Dialog>
  );
};

export default PortDetectionModal;
