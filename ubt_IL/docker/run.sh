#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"

# 真机默认走 RME shim；需要旧 Bridge2 时显式设置 legacy_ros2。
ROBOT_TRANSPORT="${ROBOT_TRANSPORT:-rme}"
export ROBOT_TRANSPORT

# 捕获 DISPLAY（sudo 默认不传递），用于容器 X11 转发
_HOST_DISPLAY="${DISPLAY:-}"

WALKER_WS="/ubt_IL/walker_s2/walker_sdk_ros2"
# Walker C1 复用同一套 mc_* 消息工作空间；需要独立工作空间时覆盖此变量。
WALKER_C1_ROS_WS="${WALKER_C1_ROS_WS:-$WALKER_WS}"

case "${1:-}" in
    build)
        echo "[INFO] Building image: $IMAGE"
        echo "[INFO] Architecture: $ARCH"
        echo "[INFO] Dockerfile: $DOCKERFILE"
        echo "[INFO] Base image: $BASE_IMAGE"
        echo "[INFO] GPU args: $DOCKER_GPU_ARGS"
        echo "[INFO] This may take a few minutes on first build..."
        BUILD_ARGS=(--build-arg BASE_IMAGE="$BASE_IMAGE")
        if [ -n "${TORCH_SRC_IMAGE:-}" ]; then
            echo "[INFO] Torch source image: $TORCH_SRC_IMAGE"
            BUILD_ARGS+=(--build-arg TORCH_SRC_IMAGE="$TORCH_SRC_IMAGE")
        fi
        sudo docker build \
            "${BUILD_ARGS[@]}" \
            -t "$IMAGE" \
            -f "$DOCKERFILE" \
            "$PROJECT_ROOT"
        echo "[INFO] Image built: $IMAGE"
        ;;
    start)
        # 幂等启动：已运行→提示，存在但停止→start，不存在→run
        if sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[WARN] Container '$CONTAINER_NAME' is already running."
            exit 0
        fi

        if sudo docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[INFO] Starting existing container '$CONTAINER_NAME'..."
            sudo docker start "$CONTAINER_NAME"
        else
            echo "[INFO] Creating container '$CONTAINER_NAME'..."
            mkdir -p "${PROJECT_ROOT}/.cache/huggingface"

            # 容器级 .Xauthority 挂载源必须是稳定存在的普通文件。
            # 宿主 $XAUTHORITY 常是 SSH/X11 每会话生成的临时文件 /tmp/xauth_XXXXXX，
            # 会话结束被清理后，docker 在下次 `docker start` 时发现源不存在会自动建目录，
            # 导致 "mount a directory onto a file" 启动失败。故复制到 $HOME 下稳定路径再挂载。
            # 交互式 X11 鉴权仍由 `bash` 子命令经 xauth_live_cookie.py 实时探测 live cookie
            # 写入容器内 /tmp/.xauth-docker，此处挂载仅为容器提供默认 .Xauthority。
            _DOCKER_XAUTH="$HOME/.docker-xauth.lerobot"
            if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
                cp -f "$XAUTHORITY" "$_DOCKER_XAUTH"
            elif [ -f "$HOME/.Xauthority" ]; then
                cp -f "$HOME/.Xauthority" "$_DOCKER_XAUTH"
            else
                : > "$_DOCKER_XAUTH"   # 无 X11 时建空文件，保证挂载源是普通文件
            fi

            # Jetson（Orin/Thor）用 --runtime nvidia：必须显式给 NVIDIA_VISIBLE_DEVICES /
            # NVIDIA_DRIVER_CAPABILITIES，否则只注入 /dev/nvidia* 节点、不挂 libcuda.so，
            # 容器内 torch.cuda.is_available() 为 False（下面 run 段已带这两个 -e）。
            GPU_ARGS=()
            if [ -n "$DOCKER_GPU_ARGS" ]; then
                read -r -a GPU_ARGS <<< "$DOCKER_GPU_ARGS"
            fi

            # ubt_sim 只读挂载：仿真采集的 HDF5 落在 <repo>/ubt_sim/dataset/<机型>/，
            # 数据转换在容器内跑（容器 venv 里就是 lerobot 0.5.2，宿主机 conda 是 0.5.1
            # 且没有 lerobot.configs.video，还得另搭一套环境）。
            # 只读挂载，避免容器侧误改仿真数据；源码目录不存在时不挂，免得 docker
            # 在宿主机上自动建一个 root 属主的空目录。
            SIM_MOUNT_ARGS=()
            if [ -d "$PROJECT_ROOT/../ubt_sim" ]; then
                SIM_MOUNT_ARGS=(-v "$(cd "$PROJECT_ROOT/.." && pwd)/ubt_sim":/ubt_sim:ro)
            fi

            sudo docker run -d --init --name "$CONTAINER_NAME" \
                "${GPU_ARGS[@]}" \
                --network=host \
                --shm-size=16g \
                --privileged \
                --group-add video \
                -v /dev:/dev \
                -e DOMAIN_ID="$DOMAIN_ID" \
                -e WALKER_C1_ROS_WS="$WALKER_C1_ROS_WS" \
                -e HF_HOME="$HF_HOME" \
                -e TORCH_HOME="$TORCH_HOME" \
                -e UV_INDEX_URL="$UV_INDEX_URL" \
                -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fastdds_no_shm.xml \
                -e NVIDIA_VISIBLE_DEVICES=all \
                -e NVIDIA_DRIVER_CAPABILITIES=all \
                "${DDS_ENV_ARGS[@]}" \
                "${DDS_MOUNT_ARGS[@]}" \
                -v "$PROJECT_ROOT":/ubt_IL \
                "${SIM_MOUNT_ARGS[@]}" \
                -e DISPLAY="${_HOST_DISPLAY}" \
                -v /tmp/.X11-unix:/tmp/.X11-unix \
                -v "$_DOCKER_XAUTH":/home/user_lerobot/.Xauthority:ro \
                -w /ubt_IL \
                "$IMAGE" \
                tail -f /dev/null

            echo "[INFO] Container created."
        fi

        # 等待容器完全启动
        sleep 2

        if ! sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[ERROR] Container failed to start!"
            echo "[INFO] Check logs: sudo docker logs $CONTAINER_NAME"
            exit 1
        fi

        # 等待 entrypoint 安装完成，同时实时显示安装日志。
        # 不使用 `docker logs -f &`（孤儿进程会污染终端），转而用轮询 `docker logs --tail`
        # 配合 `docker logs --since` 增量输出，并在退出前确认 entrypoint 进程已结束。
        # STARTUP_TIMEOUT=0 表示不超时；如果设置了超时，超时后也不会跳过，
        # 而是直接失败，避免在 lerobot/plugins 仍未安装完时继续使用容器。
        echo "[INFO] Waiting for entrypoint to finish installing lerobot, plugins and messages..."
        STARTUP_TIMEOUT="${STARTUP_TIMEOUT:-0}"
        ELAPSED=0
        IDLE_ELAPSED=0
        # 记录本轮循环开始时间，用作 `docker logs --since` 的起点（增量输出，不重复刷屏）
        LOG_SINCE=$(date -u +%Y-%m-%dT%H:%M:%SZ 2>/dev/null || date -u +%FT%TZ)

        is_env_ready() {
            sudo docker exec "$CONTAINER_NAME" bash -lc '/lerobot/.venv/bin/python - <<'"'"'PY'"'"'
import lerobot
from lerobot_robot_tienkung import TienKungRobotConfig
from lerobot_robot_walker import WalkerRobotConfig, WalkerCameraConfig
from lerobot_robot_walker_c1 import WalkerC1RobotConfig, WalkerC1CameraConfig
from lerobot_robot_tienkung_dex import TienKungDexRobotConfig, DexCameraConfig
PY' >/dev/null 2>&1
        }

        is_entrypoint_install_done() {
            # entrypoint 最后 exec tail -f /dev/null，所以只要没有
            # pip/colcon 进程，就认为 entrypoint 安装阶段已结束。
            if sudo docker exec "$CONTAINER_NAME" pgrep -af "uv pip install|colcon build|pip install|apt-get install" >/dev/null 2>&1; then
                return 1  # 安装进程还在跑
            else
                return 0  # 安装已完成
            fi
        }

        show_new_logs() {
            # 增量输出容器日志（自上次检查以来的新行）
            sudo docker logs --since "$LOG_SINCE" "$CONTAINER_NAME" 2>&1 || true
            LOG_SINCE=$(date -u +%Y-%m-%dT%H:%M:%SZ 2>/dev/null || date -u +%FT%TZ)
        }

        is_install_running() {
            sudo docker exec "$CONTAINER_NAME" pgrep -af "uv pip install|colcon build|pip install" >/dev/null 2>&1
        }

        while true; do
            show_new_logs

            # 只有当环境就绪 AND 安装进程结束，才真正退出循环。
            # 避免在 entrypoint 仍在执行 opencv 替换等收尾步骤时过早判定完成。
            if is_env_ready && is_entrypoint_install_done; then
                break
            fi

            if ! sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
                echo "[ERROR] Container stopped before environment setup completed."
                echo "[INFO] Check logs: sudo docker logs $CONTAINER_NAME"
                exit 1
            fi

            if is_install_running; then
                IDLE_ELAPSED=0
            else
                IDLE_ELAPSED=$((IDLE_ELAPSED + 3))
                if [ $IDLE_ELAPSED -ge 30 ]; then
                    echo "[ERROR] Entrypoint setup appears finished, but lerobot/plugins are not importable."
                    echo "[INFO] Check logs: sudo docker logs $CONTAINER_NAME"
                    exit 1
                fi
            fi

            sleep 3
            ELAPSED=$((ELAPSED + 3))
            if [ "$STARTUP_TIMEOUT" != "0" ] && [ $ELAPSED -ge "$STARTUP_TIMEOUT" ]; then
                echo "[ERROR] Environment setup did not complete within ${STARTUP_TIMEOUT}s."
                echo "[INFO] Install may still be running; not proceeding with incomplete setup."
                echo "[INFO] Check logs: sudo docker logs $CONTAINER_NAME"
                exit 1
            fi
        done

        # 输出最后一段日志，确保用户看到完整的安装结果
        show_new_logs
        echo "[INFO] Environment setup completed (${ELAPSED}s)"

        # 自动启动 RealSense 腕部相机服务（驱动+插件已在 arm64 镜像构建期预装）。
        # arm64 真机默认启动；x86 工作站无相机默认跳过（见 env.sh DEFAULT_ENABLE_WRIST_CAMERA）。
        # 设 ENABLE_WRIST_CAMERA=1/0 可强制覆盖。
        # start.sh 自身后台化（nohup+PID 文件）；无相机时 --discover 退出非 0，用 || warn 兜底，
        # 避免 set -e 中断 start。相机进程 reparent 到 PID 1（tail -f /dev/null）存活。
        ENABLE_WRIST_CAMERA="${ENABLE_WRIST_CAMERA:-$DEFAULT_ENABLE_WRIST_CAMERA}"
        if [ "$ENABLE_WRIST_CAMERA" = "1" ]; then
            echo "[INFO] Starting RealSense wrist camera service..."
            sudo docker exec "$CONTAINER_NAME" \
                bash /ubt_IL/walker_s2/realsense_wrist_camera/scripts/start.sh \
                || echo "[WARN] wrist camera did not start (相机未连接？进容器执行 'bash /ubt_IL/walker_s2/realsense_wrist_camera/scripts/start.sh --fg' 排查)"
        else
            echo "[INFO] Wrist camera auto-start skipped (ENABLE_WRIST_CAMERA=${ENABLE_WRIST_CAMERA})."
        fi

        echo ""
        echo "Next steps:"
        echo "  Enter container:  bash run.sh bash"
        echo "  Check env:        bash run.sh check"
        echo "  Stop container:   bash run.sh stop"
        ;;
    stop)
        if sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[INFO] Stopping container '$CONTAINER_NAME'..."
            sudo docker stop "$CONTAINER_NAME"
            echo "[INFO] Container stopped."
        else
            echo "[WARN] Container '$CONTAINER_NAME' is not running."
        fi
        ;;
    restart)
        if ! sudo docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[ERROR] Container '$CONTAINER_NAME' does not exist!"
            echo "[INFO] Create it first: bash run.sh start"
            exit 1
        fi
        bash "$SCRIPT_DIR/run.sh" stop
        bash "$SCRIPT_DIR/run.sh" start
        ;;
    bash)
        if ! sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[ERROR] Container '$CONTAINER_NAME' is not running!"
            echo "[INFO] Start it first: bash run.sh start"
            exit 1
        fi
        # Pass current SSH X11 auth cookie into the container.
        # xauth extract writes a binary Xauthority file — pipe via docker exec -i
        # to avoid shell null-byte issues inside $().
        # 本机曾更名 (tegra-ubuntu -> vision) 且 SSH 会话反复开关，~/.Xauthority
        # 同一 display 号会同时残留多条不同 cookie (vision/unix:N 与
        # tegra-ubuntu:N)，sshd 的 X 代理 (TCP 601x，无 unix socket) 只接受其一，
        # 且哪条 live 会随会话翻转。按名字 `xauth extract` 会随机抽到 live/过期
        # 那条 -> 容器内 "X11 connection rejected because of wrong authentication"
        # 或 cv2/libX11 连不上。故改用 xauth_live_cookie.py：逐条握手探测取 live
        # cookie，写成 FamilyLocal+FamilyWild+FamilyInternet 多条条目 -- 既命中
        # preview_camera._is_headless 的精确 _read_xauth (其 TCP 分支用 FamilyLocal
        # 码查 host)，又命中 cv2/libX11 的 (family,address) 查找，无需关心 TCP/unix
        # 或 127.0.0.1/127.0.1.1。
        _X11_DISPLAY="${DISPLAY:-}"
        if [ -n "$_X11_DISPLAY" ] && command -v xauth &>/dev/null && command -v python3 &>/dev/null; then
            _XAUTH_TMP="$(mktemp)"
            if python3 "$SCRIPT_DIR/xauth_live_cookie.py" "$_X11_DISPLAY" > "$_XAUTH_TMP" 2>/dev/null && [ -s "$_XAUTH_TMP" ]; then
                sudo docker exec -i "$CONTAINER_NAME" sh -c "cat > /tmp/.xauth-docker" < "$_XAUTH_TMP" 2>/dev/null || true
            else
                # 探测失败 -> 退回按名字抽取
                xauth extract - "$_X11_DISPLAY" 2>/dev/null | \
                    sudo docker exec -i "$CONTAINER_NAME" sh -c "cat > /tmp/.xauth-docker" 2>/dev/null || true
            fi
            rm -f "$_XAUTH_TMP"
        elif [ -n "$_X11_DISPLAY" ] && command -v xauth &>/dev/null; then
            # 无 python3 -> 退回按名字抽取
            xauth extract - "$_X11_DISPLAY" 2>/dev/null | \
                sudo docker exec -i "$CONTAINER_NAME" sh -c "cat > /tmp/.xauth-docker" 2>/dev/null || true
        fi
        sudo docker exec -it -e DISPLAY="${_X11_DISPLAY}" "$CONTAINER_NAME" bash -c "\
            export XAUTHORITY=/tmp/.xauth-docker; \
            source /opt/ros/humble/setup.bash 2>/dev/null || true; \
            source /opt/bodyctrl_msgs_ws/install/setup.bash 2>/dev/null || true; \
            source /opt/tienkung_dex_msgs_ws/install/setup.bash 2>/dev/null || true; \
            source $WALKER_WS/install/setup.bash 2>/dev/null || true; \
            export ROS_DOMAIN_ID=$DOMAIN_ID; \
            export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fastdds_no_shm.xml; \
            bash"
        ;;
    rm)
        # 停止并删除容器
        if sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[INFO] Stopping running container..."
            sudo docker stop "$CONTAINER_NAME" >/dev/null
        fi
        if sudo docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            sudo docker rm -f "$CONTAINER_NAME" 2>/dev/null || true
            echo "[INFO] Container '$CONTAINER_NAME' removed."
        else
            echo "[WARN] Container '$CONTAINER_NAME' does not exist."
        fi
        ;;
    check)
        if ! sudo docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "[ERROR] Container '$CONTAINER_NAME' is not running!"
            exit 1
        fi
        echo "=========================================="
        echo "  LeRobot TienKung Environment Check"
        echo "=========================================="
        echo ""
        echo "Host arch:      $ARCH"
        CONTAINER_ARCH=$(sudo docker exec "$CONTAINER_NAME" uname -m 2>/dev/null || echo "unknown")
        echo "Container arch: $CONTAINER_ARCH"
        echo "Image:          $IMAGE"
        echo ""

        ERRORS=0
        WARNINGS=0

        # RME shim（真机默认控制链）
        if sudo docker exec "$CONTAINER_NAME" test -f /ubt_IL/robot_bridge_rme/rme_bridge.py; then
            echo "[OK] RME bridge shim: available (ROBOT_TRANSPORT=$ROBOT_TRANSPORT)"
        else
            echo "[WARN] RME bridge shim: /ubt_IL/robot_bridge_rme/rme_bridge.py not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # 项目挂载
        if sudo docker exec "$CONTAINER_NAME" test -d /ubt_IL; then
            echo "[OK] Project mounted: /ubt_IL"
        else
            echo "[FAIL] Project NOT mounted!"
            ERRORS=$((ERRORS + 1))
        fi

        # ubt_sim 只读挂载：容器内做数据转换时读仿真采集产物用。缺失不致命（数据集已转好
        # 或走宿主机转换时用不到），只提示。
        if sudo docker exec "$CONTAINER_NAME" test -d /ubt_sim/dataset 2>/dev/null; then
            echo "[OK] ubt_sim mounted: /ubt_sim (read-only)"
        elif sudo docker exec "$CONTAINER_NAME" test -d /ubt_sim 2>/dev/null; then
            echo "[WARN] ubt_sim mounted but empty: /ubt_sim/dataset 不存在（还没采集数据）"
            WARNINGS=$((WARNINGS + 1))
        else
            echo "[WARN] ubt_sim NOT mounted: /ubt_sim 不存在，容器内转换需先手工拷贝数据"
            WARNINGS=$((WARNINGS + 1))
        fi

        # lerobot 导入
        if sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "import lerobot" 2>/dev/null; then
            echo "[OK] lerobot package: installed"
        else
            echo "[FAIL] lerobot package: NOT installed"
            ERRORS=$((ERRORS + 1))
        fi

        # tienkung 插件导入
        if sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "from lerobot_robot_tienkung import TienKungRobotConfig" 2>/dev/null; then
            echo "[OK] tienkung plugin: installed"
        else
            echo "[FAIL] tienkung plugin: NOT installed"
            ERRORS=$((ERRORS + 1))
        fi

        # Walker 插件导入（如果已迁移 walker_s2/ 目录）
        if sudo docker exec "$CONTAINER_NAME" test -d /ubt_IL/walker_s2/lerobot_robot_walker; then
            if sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "from lerobot_robot_walker import WalkerRobotConfig, WalkerCameraConfig" 2>/dev/null; then
                echo "[OK] walker plugin: installed"
            else
                echo "[FAIL] walker plugin: NOT installed"
                ERRORS=$((ERRORS + 1))
            fi
        else
            echo "[WARN] walker plugin: /ubt_IL/walker_s2/lerobot_robot_walker not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Walker C1 插件导入
        if sudo docker exec "$CONTAINER_NAME" test -d /ubt_IL/walker_c1/lerobot_robot_walker_c1; then
            if sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "from lerobot_robot_walker_c1 import WalkerC1RobotConfig, WalkerC1CameraConfig" 2>/dev/null; then
                echo "[OK] walker_c1 plugin: installed"
            else
                echo "[FAIL] walker_c1 plugin: NOT installed"
                ERRORS=$((ERRORS + 1))
            fi
        else
            echo "[WARN] walker_c1 plugin: /ubt_IL/walker_c1/lerobot_robot_walker_c1 not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Dex 插件导入（如果已迁移 tienkung_dex/ 目录）
        if sudo docker exec "$CONTAINER_NAME" test -d /ubt_IL/tienkung_dex/lerobot_robot_tienkung_dex; then
            if sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "from lerobot_robot_tienkung_dex import TienKungDexRobotConfig, DexCameraConfig" 2>/dev/null; then
                echo "[OK] tienkung_dex plugin: installed"
            else
                echo "[FAIL] tienkung_dex plugin: NOT installed"
                ERRORS=$((ERRORS + 1))
            fi
        else
            echo "[WARN] tienkung_dex plugin: /ubt_IL/tienkung_dex/lerobot_robot_tienkung_dex not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Dex Bridge2 脚本
        if sudo docker exec "$CONTAINER_NAME" test -f /ubt_IL/tienkung_dex/ros2_deploy_bridge.py; then
            echo "[OK] tienkung_dex bridge: available"
        else
            echo "[WARN] tienkung_dex bridge: /ubt_IL/tienkung_dex/ros2_deploy_bridge.py not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Dex ROS2 messages（/opt/tienkung_dex_msgs_ws，x86/arm64 均由源码编译）
        if sudo docker exec "$CONTAINER_NAME" bash -lc \
          "source /opt/ros/humble/setup.bash 2>/dev/null; source /opt/tienkung_dex_msgs_ws/install/setup.bash 2>/dev/null; /usr/bin/python3 - <<'PY'
from ros2_bridge_msgs.msg import ArmCtrl, HeadCtrl, RobotState
from inspire_hand_msgs.msg import SetAngle, GetAngleAct
from brainco_hand_msgs.msg import SetMotorMulti, MotorStatus
PY" 2>/dev/null; then
            echo "[OK] tienkung_dex ROS2 msgs: installed"
        else
            echo "[WARN] tienkung_dex ROS2 msgs: NOT installed"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Walker Bridge2 脚本
        if sudo docker exec "$CONTAINER_NAME" test -f /ubt_IL/walker_s2/ros2_walker_bridge.py; then
            echo "[OK] walker bridge: available"
        else
            echo "[WARN] walker bridge: /ubt_IL/walker_s2/ros2_walker_bridge.py not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Walker C1 Bridge2 脚本
        if sudo docker exec "$CONTAINER_NAME" test -f /ubt_IL/walker_c1/ros2_walker_c1_bridge.py; then
            echo "[OK] walker_c1 bridge: available"
        else
            echo "[WARN] walker_c1 bridge: /ubt_IL/walker_c1/ros2_walker_c1_bridge.py not found"
            WARNINGS=$((WARNINGS + 1))
        fi

        # Walker ROS2 messages
        if sudo docker exec "$CONTAINER_NAME" bash -lc "source /opt/ros/humble/setup.bash 2>/dev/null || true; source $WALKER_WS/install/setup.bash 2>/dev/null || true; /usr/bin/python3 - <<'PY'
from mc_state_msgs.msg import RobotState
from mc_task_msgs.msg import JointCmd, JointCommand, RobotCommand
from shm_msgs.msg import Image2m
PY" 2>/dev/null; then
            echo "[OK] walker ROS2 msgs: installed"
        else
            echo "[WARN] walker ROS2 msgs: NOT installed"
            WARNINGS=$((WARNINGS + 1))
        fi

        # ROS2 Humble
        if sudo docker exec "$CONTAINER_NAME" test -f /opt/ros/humble/setup.bash 2>/dev/null; then
            echo "[OK] ROS2 Humble: installed"
        else
            echo "[FAIL] ROS2 Humble: NOT installed"
            ERRORS=$((ERRORS + 1))
        fi

        # bodyctrl_msgs: x86 由 deb 装入 /opt/ros/humble，arm64 由源码编译到 /opt/bodyctrl_msgs_ws
        if sudo docker exec "$CONTAINER_NAME" bash -lc \
          "source /opt/ros/humble/setup.bash 2>/dev/null; source /opt/bodyctrl_msgs_ws/install/setup.bash 2>/dev/null; /usr/bin/python3 -c 'from bodyctrl_msgs.msg import MotorCtrl'" 2>/dev/null; then
            echo "[OK] bodyctrl_msgs: available"
        else
            echo "[WARN] bodyctrl_msgs: NOT available"
            WARNINGS=$((WARNINGS + 1))
        fi

        # GPU: 先以默认用户检测（x86），失败后以 root 重试（Jetson ARM64 上
        # /dev/nvmap 仅 root:video 可访问，默认非 root 用户无法初始化 NVRM）
        GPU=""
        if sudo docker exec "$CONTAINER_NAME" nvidia-smi >/dev/null 2>&1; then
            GPU=$(sudo docker exec "$CONTAINER_NAME" nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1)
        elif sudo docker exec -u 0 "$CONTAINER_NAME" nvidia-smi >/dev/null 2>&1; then
            GPU=$(sudo docker exec -u 0 "$CONTAINER_NAME" nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1)
        fi
        if [ -n "$GPU" ]; then
            echo "[OK] GPU: $GPU"
        else
            echo "[FAIL] GPU: not detected"
            ERRORS=$((ERRORS + 1))
        fi

        # torch 可用性（尤其 Thor sm_110 / Orin sm_87 的 kernel 是否匹配）
        TORCH_INFO=$(sudo docker exec "$CONTAINER_NAME" /lerobot/.venv/bin/python -c "
import torch
ok = torch.cuda.is_available() and torch.zeros(8, device='cuda').sum().item() >= 0
print(torch.__version__, '| arch:', ','.join(torch.cuda.get_arch_list()), '| kernel:', 'ok' if ok else 'FAIL')
" 2>/dev/null)
        if echo "$TORCH_INFO" | grep -q "kernel: ok"; then
            echo "[OK] torch: $TORCH_INFO"
        else
            echo "[FAIL] torch: ${TORCH_INFO:-not importable / CUDA kernel cannot run}"
            ERRORS=$((ERRORS + 1))
        fi

        # DDS：Thor 与机器人主控栈共用 CycloneDDS，网卡需存在
        RMW=$(sudo docker exec "$CONTAINER_NAME" printenv RMW_IMPLEMENTATION 2>/dev/null || true)
        CDDS=$(sudo docker exec "$CONTAINER_NAME" printenv CYCLONEDDS_URI 2>/dev/null || true)
        if [ -n "$RMW" ]; then
            echo "[INFO] RMW: $RMW${CDDS:+ | CYCLONEDDS_URI=$CDDS}"
        fi

        # 网络
        NET=$(sudo docker inspect --format='{{.HostConfig.NetworkMode}}' "$CONTAINER_NAME" 2>/dev/null || echo "unknown")
        if [ "$NET" == "host" ]; then
            echo "[OK] Network: host mode"
        else
            echo "[FAIL] Network: $NET (expected host mode)"
            ERRORS=$((ERRORS + 1))
        fi

        echo ""
        echo "=========================================="
        if [ $ERRORS -eq 0 ] && [ $WARNINGS -eq 0 ]; then
            echo "  All checks passed!"
        elif [ $ERRORS -eq 0 ]; then
            echo "  Checks passed with $WARNINGS warning(s)"
        else
            echo "  $ERRORS error(s), $WARNINGS warning(s)"
            exit 1
        fi
        echo "=========================================="
        ;;
    *)
        echo "Usage: $0 {build|start|stop|restart|bash|rm|check}"
        echo ""
        echo "Commands:"
        echo "  build         Build the Docker image"
        echo "  start         Create and/or start the container (idempotent)"
        echo "  stop          Stop the container"
        echo "  restart       Restart the container"
        echo "  bash          Enter the container shell (with ROS2 env)"
        echo "  rm            Remove the container"
        echo "  check         Verify container environment"
        exit 1
        ;;
esac
