import { Activity, CircleDot, Clock, ShieldCheck } from "lucide-react";
import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";
import { formatCount } from "@/lib/format";
import type { RobotStatus } from "@/lib/types";

interface RobotStatusPanelProps {
  status: RobotStatus;
}

export function RobotStatusPanel({ status }: RobotStatusPanelProps) {
  const rows = [
    {
      label: "机型",
      value: status.robot_id,
      icon: Activity,
      badge: null,
    },
    {
      label: "连接",
      value: status.connected ? "RME station 已连接" : "RME station 未连接",
      icon: CircleDot,
      badge: <Badge variant={status.connected ? "success" : "muted"}>{status.connected ? "在线" : "离线"}</Badge>,
    },
    {
      label: "急停",
      value: status.estopped ? "急停生效，控制命令被阻断" : "急停未触发",
      icon: ShieldCheck,
      badge: <Badge variant={status.estopped ? "danger" : "success"}>{status.estopped ? "ESTOP" : "正常"}</Badge>,
    },
    {
      label: "心跳",
      value: status.heartbeat_age_ms === null ? "无 RME 状态帧" : `${status.heartbeat_age_ms} ms 前更新`,
      icon: Clock,
      badge: null,
    },
  ];

  return (
    <Card>
      <CardHeader>
        <CardTitle>机器人状态</CardTitle>
      </CardHeader>
      <CardContent className="space-y-2">
        {rows.map(({ label, value, icon: Icon, badge }) => (
          <div key={label} className="flex items-center gap-3 rounded-md bg-white/[0.03] px-3 py-2">
            <Icon className="h-4 w-4 text-accent" />
            <div className="flex min-w-0 flex-1 flex-col">
              <span className="meta-label">{label}</span>
              <span className="truncate text-xs text-gray-200">{value}</span>
            </div>
            {badge}
          </div>
        ))}
        <div className="rounded-md bg-white/[0.03] px-3 py-2">
          <p className="meta-label">关节位置（{formatCount(status.joint_positions.length)} 维）</p>
          <div className="mt-1 flex flex-wrap gap-1 font-mono text-[10px] text-cyan-300">
            {status.joint_positions.length === 0 ? (
              <span>{status.note}</span>
            ) : (
              status.joint_positions.slice(0, 13).map((value, index) => (
                <span key={index} className="rounded bg-black/30 px-1.5 py-0.5">
                  {value.toFixed(3)}
                </span>
              ))
            )}
          </div>
        </div>
      </CardContent>
    </Card>
  );
}
