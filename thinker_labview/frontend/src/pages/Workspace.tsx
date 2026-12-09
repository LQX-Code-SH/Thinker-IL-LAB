import { useState } from "react";
import { CircleStop, Play, Siren } from "lucide-react";
import { RmeWorkbenchPanel } from "@/components/robot/RmeWorkbenchPanel";
import { RobotStatusPanel } from "@/components/robot/RobotStatusPanel";
import { Button } from "@/components/ui/button";
import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";
import {
  Dialog,
  DialogContent,
  DialogDescription,
  DialogFooter,
  DialogHeader,
  DialogTitle,
} from "@/components/ui/dialog";
import { useRobotStatus } from "@/hooks/useRobotStatus";

export default function Workspace() {
  const { status, lease } = useRobotStatus();
  const [estopOpen, setEstopOpen] = useState(false);
  const canControl = lease?.can_control ?? (status.connected && !status.estopped);

  return (
    <div className="flex flex-col gap-4">
      <div className="flex items-center justify-between">
        <div>
          <h1 className="text-[28px] font-semibold text-white">机器人工作台</h1>
          <p className="mt-1 text-sm text-muted">
            RME GUI 负责遥操作，LabView 负责状态同步、租约互斥、录制接入与部署闭环。
          </p>
        </div>
        <Badge variant={canControl ? "success" : "danger"}>
          {canControl ? "可操作" : "控制已锁定"}
        </Badge>
      </div>

      <div className="grid grid-cols-1 gap-4 xl:grid-cols-[minmax(0,1fr)_320px]">
        <RmeWorkbenchPanel status={status} canControl={canControl} />
        <div className="flex flex-col gap-4">
          <RobotStatusPanel status={status} />
          <Card>
            <CardHeader>
              <CardTitle>录制控制</CardTitle>
            </CardHeader>
            <CardContent className="flex flex-col gap-3">
              <p className="text-xs leading-relaxed text-muted">
                状态来自 RME status，图像来自 camera channel，action 优先捕获 GUI 下发的 joint_targets。
              </p>
              <div className="flex gap-2">
                <Button size="sm" disabled={!canControl} title={canControl ? "开始录制" : "当前无控制租约"}>
                  <Play className="h-3.5 w-3.5" />
                  开始录制
                </Button>
                <Button size="sm" variant="outline" disabled={!canControl}>
                  <CircleStop className="h-3.5 w-3.5" />
                  停止
                </Button>
              </div>
            </CardContent>
          </Card>
          <Card>
            <CardHeader>
              <CardTitle>急停</CardTitle>
            </CardHeader>
            <CardContent>
              <Button variant="danger" className="w-full" onClick={() => setEstopOpen(true)}>
                <Siren className="h-4 w-4" />
                {status.estopped ? "急停已生效" : "触发急停"}
              </Button>
            </CardContent>
          </Card>
        </div>
      </div>

      <Dialog open={estopOpen} onOpenChange={setEstopOpen}>
        <DialogContent>
          <DialogHeader>
            <DialogTitle>确认触发急停？</DialogTitle>
            <DialogDescription>
              急停命令会经 ControlGate 直接放行到 RME，立即停止真机运动；需要手动复位后才能恢复控制。
            </DialogDescription>
          </DialogHeader>
          <DialogFooter>
            <Button variant="outline" onClick={() => setEstopOpen(false)}>取消</Button>
            <Button variant="danger" onClick={() => setEstopOpen(false)}>确认急停</Button>
          </DialogFooter>
        </DialogContent>
      </Dialog>
    </div>
  );
}
