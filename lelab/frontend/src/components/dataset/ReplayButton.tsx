import { robotHardwareFields } from "@/lib/types";
import React, { useEffect, useRef, useState } from "react";
import { Bot, Loader2, Square } from "lucide-react";
import { Button } from "@/components/ui/button";
import { useApi } from "@/contexts/ApiContext";
import { useToast } from "@/hooks/use-toast";
import { useRobots } from "@/hooks/useRobots";
import { apiRequest } from "@/lib/apiClient";

interface ReplayResponse {
  success: boolean;
  message: string;
}

interface ReplayStatus {
  replay_active: boolean;
  error: string | null;
}

interface ReplayButtonProps {
  repoId: string;
  episodeIndex: number;
  /** Called once the arm starts moving, so the footage can run alongside it. */
  onStart: () => void;
  /** Called once the arm is released, whether the replay ended, failed or was stopped. */
  onEnd: () => void;
}

/**
 * Plays the episode's recorded actions on the selected follower arm. Only
 * shown when that arm is ready to move.
 */
const ReplayButton: React.FC<ReplayButtonProps> = ({ repoId, episodeIndex, onStart, onEnd }) => {
  const { baseUrl, fetchWithHeaders } = useApi();
  const { selectedRecord: robot } = useRobots();
  const { toast } = useToast();
  const [phase, setPhase] = useState<"idle" | "starting" | "playing">("idle");
  // Paging to another episode while the arm connects must not drag the
  // footage back to the one being replayed.
  const episodeRef = useRef(episodeIndex);
  episodeRef.current = episodeIndex;

  // A replay keeps running when this button unmounts (another dataset, another
  // page), so pick it back up to keep it stoppable.
  useEffect(() => {
    apiRequest<ReplayStatus>(baseUrl, fetchWithHeaders, "/replay-status")
      .then((status) => {
        if (status.replay_active) setPhase("playing");
      })
      .catch(() => undefined);
  }, [baseUrl, fetchWithHeaders]);

  // Poll only while the arm moves, to notice when the episode ends or fails.
  useEffect(() => {
    if (phase !== "playing") return;
    const timer = setInterval(async () => {
      try {
        const status = await apiRequest<ReplayStatus>(baseUrl, fetchWithHeaders, "/replay-status");
        if (status.replay_active) return;
        setPhase("idle");
        onEnd();
        if (status.error) {
          toast({ title: "Replay failed", description: status.error, variant: "destructive" });
        }
      } catch {
        // Keep the Stop button: the next poll retries.
      }
    }, 500);
    return () => clearInterval(timer);
  }, [phase, baseUrl, fetchWithHeaders, toast, onEnd]);

  // Back to Play only once the status poll sees the arm released.
  const stop = async () => {
    try {
      const res = await apiRequest<ReplayResponse>(baseUrl, fetchWithHeaders, "/stop-replay", {
        method: "POST",
        action: "Stop",
      });
      if (!res.success) throw new Error(res.message);
    } catch (e) {
      toast({
        title: "Could not stop the robot",
        description: e instanceof Error ? e.message : String(e),
        variant: "destructive",
      });
    }
  };

  // A running replay stays stoppable even once the robot is no longer selected.
  if (phase === "playing") {
    return (
      <Button
        variant="outline"
        size="sm"
        onClick={stop}
        className="h-7 gap-1.5 border-red-900 bg-red-950/40 text-xs text-red-300 hover:bg-red-950 hover:text-red-200"
      >
        <Square className="h-3 w-3 fill-current" />
        実機停止 / Stop robot
      </Button>
    );
  }

  if (!robot) return null;

  const canReplay = Boolean(robot.follower_is_clean ?? robot.is_clean);
  if (!canReplay) {
    return (
      <Button
        variant="outline"
        size="sm"
        disabled
        title={robot.follower_clean_reason || "トップ画面のロボット設定（歯車アイコン）で左右 Follower ポートと校正を設定してください"}
        className="h-7 gap-1.5 border-amber-800/70 bg-amber-950/30 text-xs text-amber-300"
      >
        <Bot className="h-3.5 w-3.5" />
        実機再生不可（{robot.follower_clean_reason || "ロボット設定を確認"}）
      </Button>
    );
  }

  const start = async () => {
    setPhase("starting");
    try {
      const res = await apiRequest<ReplayResponse>(baseUrl, fetchWithHeaders, "/start-replay", {
        method: "POST",
        body: {
          ...robotHardwareFields(robot),
          follower_port: robot.follower_port,
          follower_config: robot.follower_config,
          dataset_repo_id: repoId,
          episode_index: episodeIndex,
          ...(robot.robot_model === "dual_scorpion" ? { move_to_initial_pose: true } : {}),
        },
        action: "Replay",
      });
      if (!res.success) throw new Error(res.message);
      setPhase("playing");
      if (episodeRef.current === episodeIndex) onStart();
    } catch (e) {
      setPhase("idle");
      toast({
        title: "Could not replay this episode",
        description: e instanceof Error ? e.message : String(e),
        variant: "destructive",
      });
    }
  };

  return (
    <Button
      variant="outline"
      size="sm"
      onClick={start}
      disabled={phase === "starting"}
      title={`Replay this episode on ${robot.name}`}
      className="h-7 gap-1.5 border-gray-800 bg-gray-950 text-xs text-gray-300 hover:bg-gray-900"
    >
      {phase === "starting" ? (
        <Loader2 className="h-3.5 w-3.5 animate-spin" />
      ) : (
        <Bot className="h-3.5 w-3.5" />
      )}
      Play on robot（実機再生）
    </Button>
  );
};

export default ReplayButton;
