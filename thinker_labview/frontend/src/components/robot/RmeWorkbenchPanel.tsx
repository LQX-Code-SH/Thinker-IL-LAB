import { useState } from "react";
import { Maximize2, Minimize2, ShieldAlert } from "lucide-react";
import { Button } from "@/components/ui/button";
import { Badge } from "@/components/ui/badge";
import { cn } from "@/lib/utils";
import type { RobotStatus } from "@/lib/types";

interface RmeWorkbenchPanelProps {
  status: RobotStatus;
  canControl: boolean;
}

export function RmeWorkbenchPanel({ status, canControl }: RmeWorkbenchPanelProps) {
  const [loaded, setLoaded] = useState(false);
  const [fullscreen, setFullscreen] = useState(false);

  return (
    <div className={cn("glass-card relative overflow-hidden", fullscreen ? "fixed inset-4 z-50" : "h-[620px]")}>
      <div className="flex h-11 items-center justify-between border-b border-white/10 px-4">
        <div className="flex items-center gap-2">
          <span className="panel-title">RME 遥操作工作台</span>
          <Badge variant={loaded ? "success" : "muted"}>{loaded ? "GUI 已加载" : "GUI 加载中"}</Badge>
        </div>
        <Button
          variant="ghost"
          size="sm"
          onClick={() => setFullscreen((value) => !value)}
          title={fullscreen ? "退出全屏" : "全屏显示"}
        >
          {fullscreen ? <Minimize2 className="h-4 w-4" /> : <Maximize2 className="h-4 w-4" />}
        </Button>
      </div>
      <iframe
        src="/rme/"
        title="RobotMotion-Editor 遥操作界面"
        className="h-[calc(100%-2.75rem)] w-full border-0 bg-[#0B1220]"
        onLoad={() => setLoaded(true)}
      />
      {!canControl && (
        <div className="absolute inset-x-0 bottom-0 flex items-center gap-2 border-t border-danger/30 bg-danger/15 px-4 py-2 text-xs text-red-300 backdrop-blur-sm">
          <ShieldAlert className="h-4 w-4" />
          ControlGate 已阻断控制消息：当前机器人未持有可操作租约，急停命令仍可下发。
        </div>
      )}
      {!status.connected && (
        <div className="absolute left-4 top-14 rounded-md border border-amber-400/30 bg-surface/90 px-3 py-2 text-xs text-amber-300 shadow-glass">
          RME station 未连接，RME GUI 操作不会下发到真机。
        </div>
      )}
    </div>
  );
}
