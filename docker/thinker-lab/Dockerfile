# thinker-lab：LabView 应用层单容器
# 包含 nginx(443) + FastAPI(8000) + RME station(8090) + RME GUI(3000)
# 内部服务仅绑定 127.0.0.1，外部只暴露 443。

# ---------- 阶段1：构建 RME GUI ----------
FROM node:20-alpine AS rme-ui

ARG RME_REPO_URL=https://github.com/LQX-Code-SH/RobotMotion-Editor.git
RUN apk add --no-cache git bash
WORKDIR /rme
COPY third_party/RobotMotion-Editor /rme
RUN npm install -g pnpm@9.0.0 \
    && pnpm install --no-frozen-lockfile \
    && pnpm build

# ---------- 阶段2：安装 Python 依赖 ----------
FROM python:3.11-slim AS py-deps

ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /app
COPY thinker_labview/pyproject.toml thinker_labview/README.md ./
COPY thinker_labview/thinker_labview ./thinker_labview
RUN pip install --no-cache-dir -i https://pypi.tuna.tsinghua.edu.cn/simple -e .

# ---------- 阶段3：运行镜像 ----------
FROM python:3.11-slim

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    LABVIEW_DATA_DIR=/ubt_IL/dataset \
    LABVIEW_OUTPUT_DIR=/ubt_IL/output \
    LABVIEW_MODEL_DIR=/ubt_IL/model \
    LABVIEW_CONFIG_DIR=/ubt_IL/config \
    LABVIEW_FRONTEND_DIR=/app/frontend/dist

RUN apt-get update && apt-get install -y --no-install-recommends \
    nginx supervisor nodejs npm git libgl1 libglib2.0-0 curl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY --from=py-deps /usr/local/lib/python3.11/site-packages /usr/local/lib/python3.11/site-packages
COPY --from=py-deps /app/thinker_labview ./thinker_labview
COPY thinker_labview/frontend/dist ./frontend/dist

# RME：station.js 运行时 + 前端构建产物（nginx 直接 serve dist）
WORKDIR /rme
COPY --from=rme-ui /rme/bridge ./bridge
COPY --from=rme-ui /rme/dist ./dist
COPY --from=rme-ui /rme/node_modules ./node_modules
COPY --from=rme-ui /rme/package.json ./package.json

# nginx 配置
COPY docker/thinker-lab/nginx.conf /etc/nginx/nginx.conf
COPY docker/thinker-lab/supervisord.conf /etc/supervisor/conf.d/thinker-lab.conf

EXPOSE 443

CMD ["supervisord", "-c", "/etc/supervisor/conf.d/thinker-lab.conf", "-n"]
