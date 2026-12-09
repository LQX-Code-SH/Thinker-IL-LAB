import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";
import { Input } from "@/components/ui/input";

const profiles = [
  { id: "walker_s2", name: "Walker S2", dim: "31d / 19d / 10d", hand: "V4 7-DOF / PGC", maturity: "validated" as const },
  { id: "tienkung_dex", name: "TienKung Dex", dim: "13d / 20d", hand: "BrainCo 6 / Inspire 13", maturity: "dry_run" as const },
  { id: "walker_c1", name: "Walker C1", dim: "26d / 13d", hand: "C1 6 通道灵巧手", maturity: "sdk_pending" as const },
  { id: "tienkung_pro", name: "TienKung Pro", dim: "26d / 13d", hand: "Inspire 6", maturity: "dry_run" as const },
];

const ports = [
  { name: "LabView API", port: 8000, exposure: "ingress 仅 443" },
  { name: "RME GUI", port: 3000, exposure: "/rme 反代" },
  { name: "RME station", port: 8090, exposure: "/rme-station 反代" },
  { name: "control / status / camera", port: 8081, exposure: "内部 WebSocket" },
  { name: "UDP beacon", port: 45678, exposure: "内部发现" },
];

export default function Settings() {
  return (
    <div className="flex flex-col gap-4">
      <div>
        <h1 className="text-[28px] font-semibold text-white">系统设置</h1>
        <p className="mt-1 text-sm text-muted">
          机型 profile、相机绑定、端口暴露边界与 Hub 登录状态。
        </p>
      </div>
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-2">
        <Card>
          <CardHeader><CardTitle>四机型 Profile</CardTitle></CardHeader>
          <CardContent className="flex flex-col gap-2">
            {profiles.map((item) => (
              <div key={item.id} className="flex items-center justify-between rounded-md bg-white/[0.03] px-3 py-2">
                <div className="flex flex-col">
                  <span className="text-xs font-medium text-white">{item.name}</span>
                  <span className="text-[10px] text-muted">{item.id} · {item.dim} · {item.hand}</span>
                </div>
                <Badge variant={item.maturity === "validated" ? "success" : item.maturity === "sdk_pending" ? "warning" : "accent"}>
                  {item.maturity === "validated" ? "真机已验证" : item.maturity === "sdk_pending" ? "SDK 待确认" : "Dry-run"}
                </Badge>
              </div>
            ))}
          </CardContent>
        </Card>
        <Card>
          <CardHeader><CardTitle>端口与安全边界</CardTitle></CardHeader>
          <CardContent className="flex flex-col gap-2">
            {ports.map((item) => (
              <div key={item.name} className="flex items-center justify-between rounded-md bg-white/[0.03] px-3 py-2 text-xs">
                <span className="text-gray-200">{item.name}</span>
                <span className="font-mono text-[10px] text-cyan-300">{item.port} · {item.exposure}</span>
              </div>
            ))}
            <p className="mt-1 text-[11px] leading-relaxed text-muted">
              公网只开放 443；8081/8082/8083/45678/22 不对外暴露，HTTPS 页面使用 WSS。
            </p>
          </CardContent>
        </Card>
        <Card>
          <CardHeader><CardTitle>Hub 登录</CardTitle></CardHeader>
          <CardContent className="flex flex-col gap-3">
            <label className="flex flex-col gap-1 text-xs text-muted">
              Hugging Face Token
              <Input type="password" aria-label="Hugging Face Token" />
            </label>
            <p className="text-[11px] leading-relaxed text-muted">
              Token 仅用于上传鉴权，不写入任务日志；401 提示重新登录，403 提示无仓库权限。
            </p>
          </CardContent>
        </Card>
        <Card>
          <CardHeader><CardTitle>关节映射</CardTitle></CardHeader>
          <CardContent className="text-xs leading-relaxed text-muted">
            TienKung Dex 13 维顺序：右臂 shoulder_pitch/roll/yaw、elbow_pitch/yaw、wrist_pitch/roll（0-6），
            BrainCo 手 thumb_proximal、thumb_metacarpal、index/middle/ring/pinky_proximal（7-12）。
          </CardContent>
        </Card>
      </div>
    </div>
  );
}
