import { useEffect, useState } from "react";
import { AlertTriangle } from "lucide-react";
import { Sidebar, type PageKey } from "@/components/layout/Sidebar";
import { TopBar } from "@/components/layout/TopBar";
import { StatusBar } from "@/components/layout/StatusBar";
import { useSystemStatus } from "@/hooks/useSystemStatus";
import { useRobotStatus } from "@/hooks/useRobotStatus";
import Workspace from "@/pages/Workspace";
import Datasets from "@/pages/Datasets";
import Training from "@/pages/Training";
import Deployment from "@/pages/Deployment";
import Settings from "@/pages/Settings";

const pageTitles: Record<PageKey, string> = {
  workspace: "机器人工作台",
  datasets: "数据集浏览",
  training: "训练中心",
  deployment: "部署推理",
  settings: "系统设置",
};

const pageComponents: Record<PageKey, React.ComponentType> = {
  workspace: Workspace,
  datasets: Datasets,
  training: Training,
  deployment: Deployment,
  settings: Settings,
};

function initialPage(): PageKey {
  const hash = window.location.hash.replace("#", "") as PageKey;
  return hash in pageTitles ? hash : "workspace";
}

export default function App() {
  const [page, setPage] = useState<PageKey>(initialPage);
  const { health, system } = useSystemStatus();
  const { status, lease } = useRobotStatus();

  useEffect(() => {
    window.location.hash = page;
  }, [page]);

  const PageComponent = pageComponents[page];
  const leaseState = lease?.state ?? status.lease;

  return (
    <div className="min-h-screen bg-background text-foreground">
      <TopBar title={pageTitles[page]} health={health} lease={leaseState} robotId={status.robot_id} />
      <Sidebar active={page} onNavigate={setPage} />
      {leaseState !== "idle" && (
        <div className="fixed left-[224px] right-0 top-14 z-20 flex items-center gap-2 border-b border-amber-400/20 bg-warning/10 px-5 py-1.5 text-xs text-amber-300">
          <AlertTriangle className="h-3.5 w-3.5" />
          {leaseState === "estopped"
            ? "急停生效，所有控制命令已被 ControlGate 阻断"
            : `当前机器人由 ${lease?.owner ?? "其他任务"} 占用（${leaseState}），控制命令将被过滤`}
        </div>
      )}
      <main className={`min-h-screen pl-[224px] pr-5 pt-14 pb-9 ${leaseState !== "idle" ? "pt-[82px]" : ""}`}>
        <div className="mx-auto max-w-[1600px] py-5">
          <PageComponent />
        </div>
      </main>
      <StatusBar system={system} version={health?.version ?? "--"} />
    </div>
  );
}
