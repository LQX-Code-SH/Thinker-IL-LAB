import { Activity, Radio } from "lucide-react";
import { Badge } from "@/components/ui/badge";
import type { HealthInfo, LeaseState } from "@/lib/types";

interface TopBarProps {
  title: string;
  health: HealthInfo | null;
  lease: LeaseState;
  robotId: string;
}

const leaseLabel: Record<LeaseState, string> = {
  idle: "控制空闲",
  rme_control: "RME 遥操作中",
  deploying: "部署占用中",
  inferencing: "推理占用中",
  replaying: "回放占用中",
  estopped: "急停生效",
};

const leaseVariant = {
  idle: "muted",
  rme_control: "accent",
  deploying: "warning",
  inferencing: "warning",
  replaying: "warning",
  estopped: "danger",
} as const;

export function TopBar({ title, health, lease, robotId }: TopBarProps) {
  return (
    <header className="fixed inset-x-0 top-0 z-40 flex h-14 items-center justify-between border-b border-white/10 bg-surface/85 px-5 backdrop-blur-md">
      <div className="flex items-center gap-3">
        <div className="flex h-8 w-8 items-center justify-center rounded-md bg-gradient-to-br from-primary to-accent shadow-glow">
          <Activity className="h-4 w-4 text-white" />
        </div>
        <div className="flex flex-col leading-tight">
          <span className="text-sm font-semibold tracking-wide text-white">Thinker-IL-LabView</span>
          <span className="text-[11px] text-muted">{title}</span>
        </div>
      </div>
      <div className="flex items-center gap-2">
        <Badge variant="outline" className="hidden sm:inline-flex">
          {health?.transport ?? "连接中"} · {health?.execution_target ?? "目标未知"}
        </Badge>
        <Badge variant={health?.rme_reachable ? "success" : "muted"}>
          <Radio className={`h-3 w-3 ${health?.rme_reachable ? "animate-pulse-soft" : ""}`} />
          RME {health?.rme_reachable ? "已连接" : "未连接"}
        </Badge>
        <Badge variant={leaseVariant[lease]}>{leaseLabel[lease]} · {robotId}</Badge>
      </div>
    </header>
  );
}
