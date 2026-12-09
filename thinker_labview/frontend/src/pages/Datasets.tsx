import { Film, Image as ImageIcon, Info, Activity } from "lucide-react";
import { Badge } from "@/components/ui/badge";
import { Card, CardContent, CardHeader, CardTitle } from "@/components/ui/card";

const dataset = {
  name: "tienkung_dex_real_pick_apple_brainco_13d",
  path: "/ubt_IL/dataset/tienkung_dex_real_pick_apple_brainco_13d",
  fps: 30,
  episodes: 32,
  frames: 16956,
  actionDim: 13,
  camera: "observation.images.head · 640×360 · h264/yuv420p",
  version: "v3.0",
};

export default function Datasets() {
  return (
    <div className="flex flex-col gap-4">
      <div>
        <h1 className="text-[28px] font-semibold text-white">数据集浏览</h1>
        <p className="mt-1 text-sm text-muted">
          直接读取 LeRobot v3 meta/info.json，不导入 torch、不构建 robot config。
        </p>
      </div>
      <div className="grid grid-cols-1 gap-4 xl:grid-cols-[280px_minmax(0,1fr)]">
        <Card className="h-fit">
          <CardHeader>
            <CardTitle>数据集</CardTitle>
          </CardHeader>
          <CardContent className="space-y-2">
            <button
              type="button"
              className="w-full rounded-md border border-accent/40 bg-accent/10 p-3 text-left transition-colors hover:bg-accent/20"
            >
              <p className="truncate text-xs font-medium text-cyan-200">{dataset.name}</p>
              <p className="mt-1 text-[10px] text-muted">{dataset.version} · {dataset.fps}fps</p>
            </button>
            <div className="rounded-md bg-black/20 p-3 text-xs text-muted">
              <p>episode {dataset.episodes} 条</p>
              <p className="mt-1">frame {dataset.frames.toLocaleString("zh-CN")} 帧</p>
              <p className="mt-1">action {dataset.actionDim} 维</p>
              <p className="mt-1 break-all">路径 {dataset.path}</p>
            </div>
          </CardContent>
        </Card>

        <div className="flex flex-col gap-4">
          <Card>
            <CardHeader>
              <CardTitle>Episode 时间轴</CardTitle>
            </CardHeader>
            <CardContent>
              <div className="grid grid-cols-8 gap-1.5 sm:grid-cols-12 lg:grid-cols-16">
                {Array.from({ length: dataset.episodes }, (_, index) => (
                  <button
                    key={index}
                    type="button"
                    title={`Episode ${index.toString().padStart(3, "0")}`}
                    className="aspect-square rounded-sm border border-white/10 bg-gradient-to-br from-primary/40 to-accent/20 text-[9px] text-white/80 transition-transform hover:scale-110 hover:border-accent"
                  >
                    {index.toString().padStart(2, "0")}
                  </button>
                ))}
              </div>
            </CardContent>
          </Card>
          <div className="grid grid-cols-1 gap-4 lg:grid-cols-3">
            <Card>
              <CardHeader>
                <CardTitle className="flex items-center gap-2"><Film className="h-4 w-4" />视频</CardTitle>
              </CardHeader>
              <CardContent>
                <div className="flex aspect-video items-center justify-center rounded-md border border-white/10 bg-black/30">
                  <Badge variant="muted">按 Range 请求定位视频帧</Badge>
                </div>
                <p className="mt-2 text-[11px] leading-relaxed text-muted">{dataset.camera}</p>
              </CardContent>
            </Card>
            <Card>
              <CardHeader>
                <CardTitle className="flex items-center gap-2"><ImageIcon className="h-4 w-4" />缩略图</CardTitle>
              </CardHeader>
              <CardContent>
                <div className="flex aspect-video items-center justify-center rounded-md border border-white/10 bg-black/30">
                  <Badge variant="muted">PyAV seek + 局部解码</Badge>
                </div>
                <p className="mt-2 text-[11px] leading-relaxed text-muted">缩略图与索引使用 LRU 缓存。</p>
              </CardContent>
            </Card>
            <Card>
              <CardHeader>
                <CardTitle className="flex items-center gap-2"><Activity className="h-4 w-4" />关节轨迹</CardTitle>
              </CardHeader>
              <CardContent>
                <div className="flex aspect-video items-center justify-center rounded-md border border-white/10 bg-black/30">
                  <Badge variant="muted">右臂 7 + BrainCo 手 6</Badge>
                </div>
                <p className="mt-2 text-[11px] leading-relaxed text-muted">observation.state 与 action 均为 13 维 float32。</p>
              </CardContent>
            </Card>
          </div>
          <Card>
            <CardHeader>
              <CardTitle className="flex items-center gap-2"><Info className="h-4 w-4" />数据信息</CardTitle>
            </CardHeader>
            <CardContent className="grid grid-cols-2 gap-2 text-xs text-gray-300 sm:grid-cols-4">
              <p>codebase_version: {dataset.version}</p>
              <p>fps: {dataset.fps}</p>
              <p>robot_type: tienkung_dex</p>
              <p>splits.train: 0:{dataset.episodes}</p>
            </CardContent>
          </Card>
        </div>
      </div>
    </div>
  );
}
