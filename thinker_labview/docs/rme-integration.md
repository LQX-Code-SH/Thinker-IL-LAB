# RME 接入说明

协议已按 `third_party/RobotMotion-Editor` 真实源码对账，不再使用早期 envelope 假设。

## 真实协议

- station 默认 `127.0.0.1:8090`，`GET /api/devices` 返回 `{ok:true, devices:[...]}`；`WS /ws?device=<id>` 默认转发控制通道，状态与相机需 `&channel=status|camera`。
- 消息是顶层扁平 JSON，没有 `version`、`owner`、`payload` 包裹；`joint_targets` 的键是 `targets`，状态关节键是 `jointStates`（`{name:{position,...}}`），相机帧是 `camera_frame.data` 的 base64 JPEG。
- 真实控制类型：`set_mode`、`enable`、`disable`、`joint_targets`、`play_trajectory`、`stop`、`hand_targets`、`set_home` 等；没有 `set_model`。`estop` 独立类型。
- UDP beacon 45678 提供 `wsPort/statusPort/cameraPort`，端口不是硬编码。

## 反代与网络隔离

- 所有内部服务（app 8000、RME GUI 3000、station 8090、桥接 8081/8082/8083）绑定 `127.0.0.1`。
- ingress 使用 host 网络，对外只开 443；nginx 代理 `/`、`/api/`、`/rme/`、`/rme-station/`、`/ws`。
- station 返回的 `proxyUrl` 是同源 `/ws?device=...`，因此 nginx 必须代理 `/ws`；`directUrl` 指向浏览器本机 127.0.0.1，会连接失败并回退到 proxyUrl，从机制上阻断直连绕过。

## 双层 ControlGate

1. **应用层**：`POST /api/v1/rme/control` 校验同源、可选 version/requestId、租约；`estop` 始终放行。owner 由请求上下文注入，不从消息读取。
2. **桥接层**：`docker/rme-bridge/gate_patch.py` 在容器启动时向 `dex_bridge.py` 的 `handle()` 注入租约校验，覆盖直接连接和 station 代理两条链路。签名变化立即启动失败，不静默降级。

Node 兼容桥接 `robot-server.js` 无网关且无相机，默认不启动；只有显式 `ENABLE_NODE_BRIDGE=1` 且确认网络隔离时才启用。

## 已知限制

- RME 前端没有把 WS 地址强制指向外部代理的配置项；HTTPS 页面下前端构造的 `ws://` 需要 wss 升级改造，RME 官方将其列为未完成项。当前通过同机回环绑定 + nginx 443 单入口约束。
- station 自身无鉴权，绝不应对 443 以外的端口暴露。
