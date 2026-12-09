# robot_bridge_rme

LeRobot 与 RobotMotion-Editor 之间的薄 shim。真机控制不再走原 ROS2 DDS Bridge2，而是保留 LeRobot 侧 ZMQ 接口，把 action 转换为 RME 控制消息，经 ControlGate 与 RME station 下发。

## 支持的机器人在

| 机型 | action 维度 | 说明 |
| --- | --- | --- |
| Walker S2 | 31 / 19 / 10 | 首个端到端验证机型 |
| TienKung Dex | 13 | 右臂 7 + BrainCo 手 6，主线数据集 |
| Walker C1 | 26 / 13 | sdk_guard 门禁仍由部署脚本检查 |
| TienKung Pro | 26 / 13 | Inspire 手 6 通道 |

## 干跑校验

```bash
python3 /ubt_IL/robot_bridge_rme/rme_bridge.py \
  --config /ubt_IL/walker_s2/config.json --dry-run
```

干跑只检查 action 维度、关节顺序和 RME station 地址，不连接真机。

## 环境变量

- `ROBOT_TRANSPORT=rme`：默认；`legacy_ros2` 保留原 Bridge2 回滚。
- `RME_STATION_URL`：RME station 地址，默认 `http://127.0.0.1:8090`。
- `ExecutionTarget`：运行时选择，由 LabView 配置管理。

## 边界

shim 不下发未经 ControlGate 校验的控制命令；estop 始终放行。RME 内部对 ROS2 topic 的依赖属于 RME 自身实现，不代表恢复旧 Bridge2 链路。
