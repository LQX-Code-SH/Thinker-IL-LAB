import { Cpu, Database, GitBranch, Rocket, Settings2, Workflow } from "lucide-react";
import { cn } from "@/lib/utils";

export type PageKey = "workspace" | "datasets" | "training" | "deployment" | "settings";

const items: { key: PageKey; label: string; icon: typeof Cpu; hint: string }[] = [
  { key: "workspace", label: "机器人工作台", icon: Workflow, hint: "RME 遥操作与状态" },
  { key: "datasets", label: "数据集", icon: Database, hint: "LeRobot v3 浏览" },
  { key: "training", label: "训练中心", icon: GitBranch, hint: "任务与曲线" },
  { key: "deployment", label: "部署推理", icon: Rocket, hint: "rollout 与常驻" },
  { key: "settings", label: "系统设置", icon: Settings2, hint: "机型与 Hub" },
];

interface SidebarProps {
  active: PageKey;
  onNavigate: (page: PageKey) => void;
}

export function Sidebar({ active, onNavigate }: SidebarProps) {
  return (
    <aside className="fixed bottom-9 left-0 top-14 z-30 flex w-[224px] flex-col border-r border-white/10 bg-surface/70 px-3 py-4 backdrop-blur-md">
      <p className="meta-label mb-3 px-2 uppercase tracking-widest">控制台</p>
      <nav className="flex flex-col gap-1">
        {items.map(({ key, label, icon: Icon, hint }) => (
          <button
            key={key}
            type="button"
            onClick={() => onNavigate(key)}
            className={cn(
              "group flex w-full items-center gap-3 rounded-md px-3 py-2.5 text-left transition-all",
              active === key
                ? "bg-gradient-to-r from-primary/25 to-accent/10 text-white shadow-glow"
                : "text-muted hover:bg-white/5 hover:text-white",
            )}
          >
            <Icon className="h-4 w-4 shrink-0" />
            <span className="flex flex-col leading-tight">
              <span className="text-[13px] font-medium">{label}</span>
              <span className="text-[10px] text-muted/80">{hint}</span>
            </span>
          </button>
        ))}
      </nav>
      <div className="mt-auto rounded-md border border-white/10 bg-black/20 p-3">
        <p className="meta-label">当前控制链路</p>
        <p className="mt-1 text-xs leading-relaxed text-cyan-300">
          RME station → bridge → dex_bridge → UDP
        </p>
        <p className="mt-2 text-[10px] leading-relaxed text-muted">
          仿真保留 legacy ROS2-ZMQ，真机不再走旧 Bridge2。
        </p>
      </div>
    </aside>
  );
}
