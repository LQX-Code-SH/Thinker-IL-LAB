import { useState } from "react";
import { Rocket, ShieldAlert } from "lucide-react";
import { Button } from "@/components/ui/button";
import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";
import { Tabs, TabsContent, TabsList, TabsTrigger } from "@/components/ui/tabs";
import { useRobotStatus } from "@/hooks/useRobotStatus";

const policies = [
  "tienkung_dex_real_pick_apple_brainco_13d_act/checkpoints/020000/pretrained_model",
  "tienkung_dex_real_pick_apple_brainco_13d_act/checkpoints/015000/pretrained_model",
];

export default function Deployment() {
  const { status, lease } = useRobotStatus();
  const [policy, setPolicy] = useState(policies[0]);
  const canDeploy = lease?.can_control ?? false;

  return (
    <div className="flex flex-col gap-4">
      <div>
        <h1 className="text-[28px] font-semibold text-white">部署推理</h1>
        <p className="mt-1 text-sm text-muted">
          所有真机 I/O 经 ControlGate 与 RME，策略进程不直接访问串口、相机或 UDP。
        </p>
      </div>
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-[minmax(0,1fr)_320px]">
        <Card>
          <CardHeader><CardTitle>策略与运行模式</CardTitle></CardHeader>
          <CardContent>
            <Tabs defaultValue="rollout">
              <TabsList>
                <TabsTrigger value="rollout">一次性 rollout</TabsTrigger>
                <TabsTrigger value="server">常驻推理</TabsTrigger>
              </TabsList>
              <TabsContent value="rollout" className="flex flex-col gap-3">
                <p className="text-xs text-muted">选择本地 checkpoint 或 Hub policy_ref，启动后由 RmeRobotDevice 读写真机。</p>
                <div className="flex flex-col gap-1">
                  {policies.map((item) => (
                    <button
                      key={item}
                      type="button"
                      onClick={() => setPolicy(item)}
                      className={`truncate rounded-md border px-3 py-2 text-left font-mono text-[11px] transition-colors ${
                        policy === item
                          ? "border-accent/50 bg-accent/10 text-cyan-200"
                          : "border-white/10 bg-white/[0.02] text-muted hover:bg-white/5"
                      }`}
                    >
                      {item}
                    </button>
                  ))}
                </div>
                <Button disabled={!canDeploy} title={canDeploy ? "启动 rollout" : "需要先获得部署租约"}>
                  <Rocket className="h-4 w-4" />
                  启动 rollout
                </Button>
              </TabsContent>
              <TabsContent value="server">
                <p className="text-xs leading-relaxed text-muted">
                  常驻推理服务复用 inference_server.sh，启动前执行 rme_preflight.sh 检查 ControlGate、lease、estop、相机与 profile。
                </p>
                <Button className="mt-3" disabled={!canDeploy}>启动常驻推理</Button>
              </TabsContent>
            </Tabs>
          </CardContent>
        </Card>
        <div className="flex flex-col gap-4">
          <Card>
            <CardHeader><CardTitle>运行状态</CardTitle></CardHeader>
            <CardContent className="flex flex-col gap-2 text-xs">
              <div className="flex items-center justify-between">
                <span className="text-muted">运行实例</span>
                <Badge variant="muted">0 个</Badge>
              </div>
              <div className="flex items-center justify-between">
                <span className="text-muted">目标机器人</span>
                <span className="font-mono text-cyan-300">{status.robot_id}</span>
              </div>
              <div className="flex items-center justify-between">
                <span className="text-muted">租约</span>
                <Badge variant={canDeploy ? "success" : "danger"}>{canDeploy ? "可占用" : "不可用"}</Badge>
              </div>
            </CardContent>
          </Card>
          <Card>
            <CardHeader><CardTitle>安全提示</CardTitle></CardHeader>
            <CardContent className="flex gap-2 text-xs leading-relaxed text-amber-300">
              <ShieldAlert className="h-4 w-4 shrink-0" />
              {status.connected
                ? "部署期间 RME 遥操作控制消息将被 ControlGate 过滤，estop 始终放行。"
                : "RME station 未连接，部署脚本无法获得真机状态回读。"}
            </CardContent>
          </Card>
        </div>
      </div>
    </div>
  );
}
