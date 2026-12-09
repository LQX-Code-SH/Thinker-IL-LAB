import { CircleDot, Cpu, HardDrive, Server } from "lucide-react";
import type { SystemInfo } from "@/hooks/useSystemStatus";

interface StatusBarProps {
  system: SystemInfo | null;
  version: string;
}

export function StatusBar({ system, version }: StatusBarProps) {
  return (
    <footer className="fixed inset-x-0 bottom-0 z-40 flex h-9 items-center gap-5 border-t border-white/10 bg-surface/90 px-5 text-[11px] text-muted backdrop-blur-md">
      <span className="flex items-center gap-1.5">
        <CircleDot className="h-3 w-3 text-success" />
        后端在线
      </span>
      <span className="flex items-center gap-1.5">
        <Cpu className="h-3 w-3" />
        CPU {system ? `${system.cpu_percent.toFixed(0)}%` : "--"}
      </span>
      <span className="flex items-center gap-1.5">
        <HardDrive className="h-3 w-3" />
        内存 {system ? `${system.memory_percent.toFixed(0)}%` : "--"}
      </span>
      <span className="flex items-center gap-1.5">
        <Server className="h-3 w-3" />
        GPU {system?.gpu.length ?? 0} 张
      </span>
      <span className="ml-auto font-mono">v{version}</span>
    </footer>
  );
}
