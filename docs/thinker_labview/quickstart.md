# 快速开始

## 架构（三容器）

| 容器 | 镜像 | 作用 | 启动方式 |
|---|---|---|---|
| `thinker-lab` | `thinker-lab:latest` | 常驻：nginx 443 + FastAPI + RME station + RME GUI | `docker compose up -d lab` |
| `thinker-train` | `thinker-train:latest` | 按需：LeRobot 训练，只挂数据/模型 | `docker compose --profile train up -d train` |
| `thinker-sim` | `thinker-sim:latest` | 按需：Isaac Sim 仿真，内置 rme_sim_bridge | `docker compose --profile sim up -d sim` |

真机 RME（dex_bridge + ROS2 + SDK）原生运行在工控机，不是容器；LabView 经 `thinker-lab` 内的 station 连接它。

## 宿主机最小依赖

Docker 29.x + Compose v2、NVIDIA Container Toolkit、udev 规则（串口/相机）、证书目录、数据/模型挂载目录。宿主机不安装 Node、pnpm、Python 包、ROS2、LeRobot。

## 初始化

```bash
cp .env.example .env
# 按实际路径修改 DATA/OUTPUT/MODEL/CERT_DIR
mkdir -p certs
# 放置 fullchain.pem 和 privkey.pem（或用自签名证书验证）
```

## 启动

```bash
# 常驻（LabView 控制台）
docker compose up -d lab

# 训练（按需）
docker compose --profile train up -d train

# 仿真（按需，需 GPU/显示环境）
docker compose --profile sim up -d sim
```

## 验证

```bash
curl -sk https://127.0.0.1/api/v1/health
curl -sk https://127.0.0.1/rme-station/api/devices
curl -sk -o /dev/null -w "%{http_code}\n" https://127.0.0.1/
```

## 镜像来源

如 Docker Hub 不可达，四个基础镜像可通过镜像站拉取后 tag：

```bash
docker pull swr.cn-north-4.myhuaweicloud.com/ddn-k8s/docker.io/library/python:3.11-slim
docker tag  swr.cn-north-4.myhuaweicloud.com/ddn-k8s/docker.io/library/python:3.11-slim python:3.11-slim
# node:20-alpine、nginx:1.27-alpine、osrf/ros:humble-desktop 同理
```
