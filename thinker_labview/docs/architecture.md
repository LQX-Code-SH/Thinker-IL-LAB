# 架构与数据流

## 三容器划分

- `thinker-lab`（常驻）：nginx(443) + FastAPI(8000) + RME station(8090) + RME GUI 静态文件。三进程由 supervisor 管理，内部只绑定 127.0.0.1，对外只暴露 443。
- `thinker-train`（按需）：LeRobot 训练与数据转换，只挂 dataset/output/model，无 GPU 以外的硬件访问。
- `thinker-sim`（按需）：Isaac Sim 仿真 + `rme_sim_bridge`，对外模拟 RME 真机接口（UDP beacon + WS 8081/8082/8083）。

真机 dex_bridge 不在容器中，原生运行于工控机（RME deb/systemd），LabView 经 station 代理连接。

## 状态流

RME station `GET /api/devices` 与 `WS /ws?device=&channel=status|camera` → LabView `rme_client` 解析 `jointStates` 与 `camera_frame.data` → `/api/v1/rme/status` 与 WebSocket → 前端状态卡片。`postMessage` 只用于 RME 的 USD iframe，与机器人连接无关。

## 控制流

前端或 iframe 的控制消息 → 应用层 `ControlGate` → `RobotLease.gate_allowed` 校验 → action 捕获 → RME station → 真机原生 dex_bridge。`estop` 始终放行。真机场景下桥接层补丁需刷入工控机 RME，或仅依赖 station 网关 + 物理急停。

## 录制流

RME status 提供 `observation.state`，camera channel 提供图像，GUI 下发的 `joint_targets` 由 `ActionCapture` 捕获为 action；失败降级 `state_delta` 并写 warning。`RmeRecorder` 按 LeRobot v3 单文件布局落盘。

## 接口版本

WebGUI 内部接口统一 `/api/v1`，与 Step0 ROS2 interfaces 契约无关。

## 镜像

- `thinker-lab:latest` ~2GB（多阶段构建，Python + Node + nginx）
- `thinker-train:latest` ~20GB（lerobot-gpu 基础镜像）
- `thinker-sim:latest` ~30GB（Isaac Lab 基础镜像）

Docker Hub 不可达时，可从 `docker.aityp.com` 检索华为云 SWR 同步源拉取基础镜像并 tag。
