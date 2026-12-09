# 用户指南

## 工作台

RME GUI 是主操作区。左侧状态卡片显示连接、急停、心跳与关节位置。当机器人被部署或推理占用时，ControlGate 会过滤控制消息，界面显示租约提示；急停按钮需要二次确认。

## 数据集

选择数据集后查看 episode 网格、视频、缩略图和 13 维关节轨迹。视频按 Range 请求定位，缩略图与索引使用 LRU 缓存。

## 训练中心

配置数据集、步数与保存间隔后启动训练。任务列表显示阶段、进度和 checkpoint；日志与 loss/lr/grad-norm 曲线通过 WebSocket 实时更新。

## 部署推理

选择本地 checkpoint 或 Hub policy_ref，启动 rollout 或常驻推理。启动前执行 `rme_preflight.sh` 检查 ControlGate、租约、急停、相机与 profile。运行中可停止并回读日志。

## 设置

管理四机型 profile、相机绑定、关节映射、端口暴露边界与 Hub 登录。Token 不写入日志。

## 真机安全流程

1. 确认急停未触发、RME station 已连接。
2. 在 LabView 获取遥操作租约后再操作 RME GUI。
3. 部署前停止遥操作，让 RME 释放租约。
4. 急停生效时除 estop 外所有控制命令被阻断，需手动复位后重新申请租约。
