import { useEffect, useState } from "react";
import { api } from "@/lib/apiClient";
import type { HealthInfo } from "@/lib/types";

export interface SystemInfo {
  cpu_percent: number;
  memory_percent: number;
  gpu: { index: number; name: string }[];
}

export function useSystemStatus() {
  const [health, setHealth] = useState<HealthInfo | null>(null);
  const [system, setSystem] = useState<SystemInfo | null>(null);

  useEffect(() => {
    api.get<HealthInfo>("/health").then(setHealth).catch((error) => {
      console.error("健康检查失败", error);
      setHealth({
        status: "degraded",
        version: "unknown",
        transport: "unknown",
        execution_target: "unknown",
        rme_reachable: false,
        detail: "后端健康检查接口暂不可用",
      });
    });
    api.get<SystemInfo>("/system/status").then(setSystem).catch((error) => {
      console.error("系统状态获取失败", error);
    });
  }, []);

  return { health, system };
}
