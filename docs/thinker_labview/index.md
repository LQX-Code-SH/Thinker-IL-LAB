# Thinker-IL-LabView 文档

面向四款 Thinker 机器人与模仿学习全流程的一站式网页控制台。

## 文档索引

- [快速开始](quickstart.md)：Compose 启动、profiles、设备映射与常见问题。
- [四机型支持矩阵](robot-matrix.md)：profile、joint_map、手型、成熟度与已知限制。
- [架构与 RME 集成边界](../../thinker_labview/docs/architecture.md)：数据流、RME 边界与接口版本。
- [RME 接入说明](../../thinker_labview/docs/rme-integration.md)：ControlGate、station、dex bridge、端口与容器网络。
- [用户指南](../../thinker_labview/docs/user-guide.md)：五大页面操作与真机安全流程。

## 一句话边界

真机遥操作复用 RobotMotion-Editor 的 GUI 与控制逻辑，LabView 只做状态同步、租约互斥、录制接入与训练部署闭环；仿真短期保留 legacy ROS2-ZMQ。
