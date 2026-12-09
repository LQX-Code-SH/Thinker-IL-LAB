import { useEffect, useState } from "react";
import { api, subscribe } from "@/lib/apiClient";
import type { LeaseInfo, RobotStatus } from "@/lib/types";

const disconnected: RobotStatus = {
  robot_id: "tienkung_dex",
  connected: false,
  estopped: false,
  lease: "idle",
  lease_owner: null,
  joint_positions: [],
  joint_names: [],
  heartbeat_age_ms: null,
  note: "RME station 未连接，真机控制不可用",
};

export function useRobotStatus(robotId = "tienkung_dex") {
  const [status, setStatus] = useState<RobotStatus>({ ...disconnected, robot_id: robotId });
  const [lease, setLease] = useState<LeaseInfo | null>(null);

  useEffect(() => {
    api.get<RobotStatus>(`/rme/status?robot_id=${robotId}`).then(setStatus).catch((error) => {
      console.error("机器人状态接口不可用", error);
      setStatus({ ...disconnected, robot_id: robotId });
    });
    api.get<LeaseInfo>(`/rme/lease?robot_id=${robotId}`).then(setLease).catch((error) => {
      console.error("租约接口不可用", error);
    });
    const stop = subscribe<RobotStatus>(`robot.${robotId}`, (payload) => setStatus(payload));
    return stop;
  }, [robotId]);

  return { status, lease };
}
