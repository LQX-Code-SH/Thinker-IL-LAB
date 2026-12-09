import { useState } from "react";
import { Play, Square } from "lucide-react";
import { Button } from "@/components/ui/button";
import { Input } from "@/components/ui/input";
import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";
import { LineChart, Line, XAxis, YAxis, Tooltip, ResponsiveContainer } from "recharts";

const initialMetrics = [
  { step: 1000, loss: 0.482, lr: 0.0001 },
  { step: 5000, loss: 0.317, lr: 0.00008 },
  { step: 10000, loss: 0.241, lr: 0.00005 },
  { step: 15000, loss: 0.198, lr: 0.00003 },
  { step: 20000, loss: 0.173, lr: 0.00001 },
];

export default function Training() {
  const [dataset, setDataset] = useState("tienkung_dex_real_pick_apple_brainco_13d");
  const [steps, setSteps] = useState("20000");
  const [saveFreq, setSaveFreq] = useState("5000");

  return (
    <div className="flex flex-col gap-4">
      <div>
        <h1 className="text-[28px] font-semibold text-white">训练中心</h1>
        <p className="mt-1 text-sm text-muted">
          复用 LeRobot 训练环境，通过 ContainerJobRunner 在训练容器内执行。
        </p>
      </div>
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-[320px_minmax(0,1fr)]">
        <Card className="h-fit">
          <CardHeader>
            <CardTitle>训练配置</CardTitle>
          </CardHeader>
          <CardContent className="flex flex-col gap-3">
            <label className="flex flex-col gap-1 text-xs text-muted">
              数据集
              <Input value={dataset} onChange={(event) => setDataset(event.target.value)} />
            </label>
            <label className="flex flex-col gap-1 text-xs text-muted">
              总步数
              <Input type="number" value={steps} onChange={(event) => setSteps(event.target.value)} />
            </label>
            <label className="flex flex-col gap-1 text-xs text-muted">
              保存间隔
              <Input type="number" value={saveFreq} onChange={(event) => setSaveFreq(event.target.value)} />
            </label>
            <Button size="sm" disabled title="训练接口接入后启用">
              <Play className="h-3.5 w-3.5" />
              启动训练
            </Button>
            <p className="text-[11px] leading-relaxed text-muted">
              默认配置：train_config_tienkung_dex_real_pick_apple_brainco_13d.json，输出 /ubt_IL/model/tienkung_dex_real_pick_apple_brainco_13d_act。
            </p>
          </CardContent>
        </Card>

        <div className="flex flex-col gap-4">
          <Card>
            <CardHeader>
              <CardTitle className="flex items-center gap-2">
                任务状态
                <Badge variant="muted">当前无运行任务</Badge>
              </CardTitle>
            </CardHeader>
            <CardContent className="text-xs leading-relaxed text-muted">
              最近一次训练产物位于 /ubt_IL/model/tienkung_dex_real_pick_apple_brainco_13d_act/checkpoints，包含 005000 至 020000 四个 checkpoint。
            </CardContent>
          </Card>
          <Card>
            <CardHeader>
              <CardTitle>指标曲线</CardTitle>
            </CardHeader>
            <CardContent>
              <div className="h-[240px] w-full">
                <ResponsiveContainer width="100%" height="100%">
                  <LineChart data={initialMetrics}>
                    <XAxis dataKey="step" stroke="#6B7280" fontSize={10} />
                    <YAxis stroke="#6B7280" fontSize={10} domain={[0, 0.6]} />
                    <Tooltip contentStyle={{ background: "#111827", border: "1px solid #334155" }} />
                    <Line type="monotone" dataKey="loss" stroke="#06B6D4" strokeWidth={2} dot={false} />
                  </LineChart>
                </ResponsiveContainer>
              </div>
            </CardContent>
          </Card>
          <div className="grid grid-cols-1 gap-4 lg:grid-cols-2">
            <Card>
              <CardHeader><CardTitle>实时日志</CardTitle></CardHeader>
              <CardContent className="min-h-[120px] rounded-md bg-black/30 p-3 font-mono text-[10px] leading-relaxed text-green-300">
                [job registry] 等待训练任务启动；日志通过有界队列推送，上限 1000 条。
              </CardContent>
            </Card>
            <Card>
              <CardHeader><CardTitle>Checkpoint</CardTitle></CardHeader>
              <CardContent className="flex flex-col gap-1 text-xs text-gray-300">
                {["005000", "010000", "015000", "020000"].map((step) => (
                  <div key={step} className="flex items-center justify-between rounded bg-white/[0.03] px-2 py-1">
                    <span className="font-mono text-cyan-300">checkpoints/{step}</span>
                    <Badge variant="success">可用</Badge>
                  </div>
                ))}
                <Button variant="ghost" size="sm" disabled className="mt-2">
                  <Square className="h-3 w-3" />
                  停止任务
                </Button>
              </CardContent>
            </Card>
          </div>
        </div>
      </div>
    </div>
  );
}
