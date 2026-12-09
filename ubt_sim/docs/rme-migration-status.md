# 仿真迁移到 RME 的状态

## 当前状态

- **legacy_ros2（默认）**：仿真仍使用原有 ROS2-ZMQ bridge，入口 `ubt_sim/scripts/start_sim.sh`。
- **rme（TienKung Dex 已接入）**：`ubt_sim/teleoperation/bridges/rme/rme_sim_bridge.py` 对外提供与真机 dex_bridge 一致的 UDP beacon 45678 + WS 8081/8082/8083，内部复用 ZMQ cmd/status/jpeg 端口，不改 Isaac Sim 侧。

```bash
UBT_SIM_TRANSPORT=rme UBT_SIM_TASK=UBTSim-TienkungDex-Brainco-Parlor-v0 \
  bash scripts/start_sim.sh
```

RME GUI / LabView 可像发现真机一样发现 `sim-tienkung-dex`。

## 安全

`rme_sim_bridge` 内置 `SimGate`：控制消息必须持有 LabView `RobotLease`，`estop` 始终放行；非 dry-run 模式禁止 `--no-gate`。服务绑定 `127.0.0.1`，只经 ingress 443 暴露。

## 仍待迁移

- Walker S2、Walker C1、TienKung Pro 的 RME sim bridge（需各自 joint map 与手型映射）。
- `play_trajectory` 在仿真桥接中返回不支持，仅 `joint_targets`/`hand_targets` 可用。
- 真机链路依赖的 station 8090、ControlGate、nginx 443 单入口在仿真下只能验证协议连通与 GUI 发现，不能验证真实部署的隔离与鉴权边界。

## 仿真替代不了的部分

- 力控/接触、真实 estop 与故障态、时序抖动。
- 真实相机光学、深度、曝光；C1 仿真只有 RGB。
- SDK 全语义（开发者模式、下肢控制、真实手型量纲）。
- S2/C1 端口相同，同一时刻只能运行一个机型。
