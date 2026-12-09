#!/bin/bash
set -e

# RME 模式不再强制构建旧 Bridge2 依赖的 ROS2 msgs。
ROBOT_TRANSPORT="${ROBOT_TRANSPORT:-rme}"
export ROBOT_TRANSPORT

# Source ROS2 Humble environment
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi

# 天工 bodyctrl_msgs（arm64 构建时源码编译产物；x86 由 deb 装入 /opt/ros/humble）
if [ -f /opt/bodyctrl_msgs_ws/install/setup.bash ]; then
    source /opt/bodyctrl_msgs_ws/install/setup.bash
fi

# 天工行者 Dex 的消息包（ros2_bridge_msgs + inspire_hand_msgs + brainco_hand_msgs）
# 镜像构建期编译，见 Dockerfile；镜像里没有时由 build_tienkung_dex_ros2_msgs 兜底。
if [ -f /opt/tienkung_dex_msgs_ws/install/setup.bash ]; then
    source /opt/tienkung_dex_msgs_ws/install/setup.bash
fi

# Fast-DDS: disable shared memory transport (required for Docker, even with --network=host)
# Without this, ros2 topic list works but ros2 topic echo / subscribe fails
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fastdds_no_shm.xml

build_walker_ros2_msgs() {
    if [ "$ROBOT_TRANSPORT" = "rme" ]; then
        echo "[entrypoint] RME 模式：跳过 Walker Bridge2 ROS2 msgs 编译"
        return 0
    fi
    local walker_ws="/ubt_IL/walker_s2/walker_sdk_ros2"
    local walker_msgs="shm_msgs mc_state_msgs mc_task_msgs emb_task_msgs sys_task_msgs rosa_msgs ecat_task_msgs"

    if [ ! -d "$walker_ws" ]; then
        return 0
    fi

    if [ -f /opt/ros/humble/setup.bash ]; then
        source /opt/ros/humble/setup.bash
    fi
    local ros_pythonpath="$PYTHONPATH"
    if [ -f "$walker_ws/install/setup.bash" ]; then
        source "$walker_ws/install/setup.bash"
    fi

    if /usr/bin/python3 - <<'PY' >/dev/null 2>&1
from mc_state_msgs.msg import RobotState
from mc_task_msgs.msg import JointCmd, JointCommand, RobotCommand
from shm_msgs.msg import Image2m
for msg_type in (RobotState, JointCmd, JointCommand, RobotCommand, Image2m):
    msg_type.__class__.__import_type_support__()
PY
    then
        echo "[entrypoint] Walker ROS2 messages already available."
        return 0
    fi

    echo "[entrypoint] Building Walker ROS2 message packages..."
    (
        cd "$walker_ws"
        # A failed/stale CMake cache can keep /lerobot/.venv/bin/python3 as the
        # rosidl generator even after PATH is fixed, so rebuild messages cleanly.
        rm -rf build install log
        unset VIRTUAL_ENV PYTHONHOME
        export PYTHONPATH="$ros_pythonpath"
        export AMENT_PYTHON_EXECUTABLE=/usr/bin/python3
        export Python3_EXECUTABLE=/usr/bin/python3
        export PYTHON_EXECUTABLE=/usr/bin/python3
        export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
        local python_multiarch
        python_multiarch="$(dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null || true)"
        if [ -z "$python_multiarch" ]; then
            python_multiarch="$(uname -m | sed 's/aarch64/aarch64-linux-gnu/;s/x86_64/x86_64-linux-gnu/')"
        fi
        local python_soabi
        python_soabi="$(/usr/bin/python3 - <<'PY'
import sysconfig
print(sysconfig.get_config_var('SOABI'))
PY
)"
        /usr/bin/colcon build --packages-select $walker_msgs \
            --cmake-args \
                -DPython3_EXECUTABLE=/usr/bin/python3 \
                -DPYTHON_EXECUTABLE=/usr/bin/python3 \
                -DPYTHON_LIBRARY=/usr/lib/${python_multiarch}/libpython3.10.so \
                -DPYTHON_INCLUDE_DIR=/usr/include/python3.10 \
                -DPYTHON_SOABI=${python_soabi}
    ) || {
        echo "[entrypoint] WARNING: Walker ROS2 message build failed"
        return 0
    }

    if [ -f "$walker_ws/install/setup.bash" ]; then
        source "$walker_ws/install/setup.bash"
    fi
}

build_tienkung_dex_ros2_msgs() {
    if [ "$ROBOT_TRANSPORT" = "rme" ]; then
        echo "[entrypoint] RME 模式：跳过 Dex Bridge2 ROS2 msgs 编译"
        return 0
    fi
    local dex_msgs_ws="/opt/tienkung_dex_msgs_ws"
    local dex_build_script="/ubt_IL/tienkung_dex/ros2_dex_msgs/build.sh"

    [ -f "$dex_build_script" ] || return 0

    # 先用系统 python3 验一遍（INSTALL/setup.bash 可能已 source 过）。
    # 注意必须清掉 venv，否则 rosidl 生成器会拿 /lerobot/.venv 的 python3，
    # 编出来的 demo 在 /usr/bin/python3 下 import 不了。
    if (
        unset VIRTUAL_ENV PYTHONHOME
        export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
        source /opt/ros/humble/setup.bash 2>/dev/null || true
        source "$dex_msgs_ws/install/setup.bash" 2>/dev/null || true
        /usr/bin/python3 - <<'PY'
from ros2_bridge_msgs.msg import ArmCtrl, HeadCtrl, RobotState
from inspire_hand_msgs.msg import SetAngle, GetAngleAct
from brainco_hand_msgs.msg import SetMotorMulti, MotorStatus
PY
    ) >/dev/null 2>&1
    then
        echo "[entrypoint] TienKung Dex ROS2 messages already available."
        return 0
    fi

    # 映像构建期已 mkdir + chown 好；老镜像里没有时需要可写目录才能兜底编译。
    if ! mkdir -p "$dex_msgs_ws" 2>/dev/null || [ ! -w "$dex_msgs_ws" ]; then
        echo "[entrypoint] WARNING: $dex_msgs_ws 不可写，跳过 Dex 消息包编译。"
        echo "[entrypoint]          请重建镜像，或在容器内以 root 执行："
        echo "[entrypoint]          bash $dex_build_script"
        return 0
    fi

    echo "[entrypoint] Building TienKung Dex ROS2 message packages..."
    (
        unset VIRTUAL_ENV PYTHONHOME
        export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
        export AMENT_PYTHON_EXECUTABLE=/usr/bin/python3
        export Python3_EXECUTABLE=/usr/bin/python3
        export PYTHON_EXECUTABLE=/usr/bin/python3
        bash "$dex_build_script"
    ) || {
        echo "[entrypoint] WARNING: TienKung Dex ROS2 message build failed"
        return 0
    }

    if [ -f "$dex_msgs_ws/install/setup.bash" ]; then
        source "$dex_msgs_ws/install/setup.bash"
    fi
}

# 防御性安全网：确保 LeRobot venv 用的是与本机 GPU 架构匹配的 Jetson torch。
# uv pip install -e .（lerobot/plugins）不升级已满足约束的依赖，理论上不会覆盖；
# 但若解析意外把通用 cu128 wheel（无 sm_87/sm_110）装进来，此处用镜像层 wheel 强制装回。
#
# 两种镜像形态：
#   * Orin（Dockerfile.arm64）：/opt/jetson-wheels 里是本机源码编译的 sm_87 wheel；
#   * Thor（Dockerfile.thor）：torch 已随镜像层移植（2.9.0+cu130，含 sm_110），
#     无 /opt/jetson-wheels，此处只做架构打印校验，不重装（也没有可重装的轮子）。
_torch_arch_ok() {
    python - "$@" <<'PY' 2>/dev/null
import sys
import torch
arch_list = [str(a) for a in torch.cuda.get_arch_list()]
if not torch.cuda.is_available():
    # 无 GPU 时不阻塞启动（例如 x86 无卡调试）；只要求 arch 列表非空
    print("no-cuda", ",".join(arch_list))
    sys.exit(0 if arch_list else 1)
major, minor = torch.cuda.get_device_capability(0)
cc = f"{major}.{minor}"
# torch 的 arch_list 用 "sm_110" 形式（Thor CC 11.0），不是 "11.0"
want = f"sm_{major}{minor}"
print(f"cc={cc} want={want}", ",".join(arch_list))
sys.exit(0 if want in arch_list else 1)
PY
}

reinstall_jetson_torch() {
    if [ -d /opt/jetson-wheels ]; then
        if _torch_arch_ok; then
            echo "[entrypoint] Jetson torch active: $(python -c 'import torch;print(torch.__version__)' 2>/dev/null) ($(_torch_arch_ok 2>/dev/null))"
            return 0
        fi
        echo "[entrypoint] Reinstalling source-built Jetson torch/torchvision (sm_87)..."
        uv pip install --no-deps --force-reinstall \
            /opt/jetson-wheels/torch-*.whl /opt/jetson-wheels/torchvision-*.whl \
            || echo "[entrypoint] WARNING: Jetson torch reinstall failed"
        return 0
    fi

    # Thor / 通用镜像：仅校验，不重装
    if _torch_arch_ok >/tmp/.torch_arch 2>&1; then
        echo "[entrypoint] torch ready: $(python -c 'import torch;print(torch.__version__)' 2>/dev/null) ($(cat /tmp/.torch_arch))"
    else
        echo "[entrypoint] WARNING: torch 与当前 GPU 架构不匹配（$(cat /tmp/.torch_arch 2>/dev/null)）。"
        echo "[entrypoint]          检查镜像是否移植了对应 sm 的 wheel（Thor 需 sm_110）。"
    fi
}

# ROS_DOMAIN_ID: 默认 0 (真机)，可通过 DOMAIN_ID 环境变量覆盖
if [ -n "$DOMAIN_ID" ]; then
    export ROS_DOMAIN_ID="$DOMAIN_ID"
else
    export ROS_DOMAIN_ID=0
fi

# Ensure HuggingFace cache directory exists (inside /ubt_IL mount, always writable)
if [ -n "$HF_HOME" ]; then
    mkdir -p "$HF_HOME" 2>/dev/null || true
fi

# Ensure torch hub cache directory exists (TORCH_HOME points into /ubt_IL mount)
if [ -n "$TORCH_HOME" ]; then
    mkdir -p "$TORCH_HOME" 2>/dev/null || true
fi

# 运行时安装（如果挂载了项目目录）
# 挂载路径为 /ubt_IL，避免覆盖基础镜像的 /lerobot/.venv/
if [ -d "/ubt_IL" ]; then
    # Activate base image venv for subsequent uv commands
    export VIRTUAL_ENV=/lerobot/.venv
    export PATH="/lerobot/.venv/bin:$PATH"

    # Install lerobot from source (editable) if not already
    if ! python -c "import lerobot; assert '/ubt_IL/lerobot/' in lerobot.__file__" 2>/dev/null; then
        echo "[entrypoint] Installing lerobot from /ubt_IL/lerobot (editable)..."
        uv pip install "numpy<2" || true
        cd /ubt_IL/lerobot && uv pip install -e . || echo "[entrypoint] WARNING: lerobot install failed"
    fi

    # Build/source Walker ROS2 messages before installing the Python plugin.
    build_walker_ros2_msgs

    # Build/source TienKung Dex ROS2 messages (needed by ros2_deploy_bridge.py)
    build_tienkung_dex_ros2_msgs

    # Install TienKung plugin (editable)
    if [ -d "/ubt_IL/tienkung_pro/lerobot_robot_tienkung" ]; then
        echo "[entrypoint] Installing lerobot-robot-tienkung plugin..."
        uv pip install -e /ubt_IL/tienkung_pro/lerobot_robot_tienkung || echo "[entrypoint] WARNING: tienkung plugin install failed"
    fi

    # Install Walker plugin (editable)
    if [ -d "/ubt_IL/walker_s2/lerobot_robot_walker" ]; then
        echo "[entrypoint] Installing lerobot-robot-walker plugin..."
        uv pip install -e /ubt_IL/walker_s2/lerobot_robot_walker || echo "[entrypoint] WARNING: walker plugin install failed"
    fi

    # Install Walker C1 plugin (editable)。复用 walker_s2 的 msgs 工作空间
    # （mc_task_msgs/mc_state_msgs 字段与 ubt_sim C1 完全一致），不重复编译。
    if [ -d "/ubt_IL/walker_c1/lerobot_robot_walker_c1" ]; then
        echo "[entrypoint] Installing lerobot-robot-walker-c1 plugin..."
        uv pip install -e /ubt_IL/walker_c1/lerobot_robot_walker_c1 || echo "[entrypoint] WARNING: walker_c1 plugin install failed"
    fi

    # Install TienKung Dex plugin (editable)
    if [ -d "/ubt_IL/tienkung_dex/lerobot_robot_tienkung_dex" ]; then
        echo "[entrypoint] Installing lerobot-robot-tienkung-dex plugin..."
        uv pip install -e /ubt_IL/tienkung_dex/lerobot_robot_tienkung_dex || echo "[entrypoint] WARNING: tienkung_dex plugin install failed"
    fi

    # RealSense D405 wrist camera service (optional, on-demand install + start).
    # arm64 镜像构建期已预装驱动+插件,此块仅作 x86/手动 fallback。
    # Set INSTALL_REALSENSE_WRIST_CAMERA=1 to auto-install at container startup.
    # Set REALSENSE_WRIST_CAMERA_CONFIG=/path/to/config.json to auto-start the service.
    if [ "${INSTALL_REALSENSE_WRIST_CAMERA:-0}" = "1" ]; then
        if [ -f "/ubt_IL/walker_s2/realsense_wrist_camera/scripts/install.sh" ]; then
            echo "[entrypoint] Installing realsense_wrist_camera..."
            bash /ubt_IL/walker_s2/realsense_wrist_camera/scripts/install.sh || \
                echo "[entrypoint] WARNING: realsense_wrist_camera install failed"
        fi
        export PATH="$HOME/.local/bin:$PATH"
        if [ -n "${REALSENSE_WRIST_CAMERA_CONFIG:-}" ]; then
            echo "[entrypoint] Starting realsense-wrist-camera with config: ${REALSENSE_WRIST_CAMERA_CONFIG}"
            /usr/bin/python3 -m realsense_wrist_camera \
                --config "$REALSENSE_WRIST_CAMERA_CONFIG" &
        else
            echo "[entrypoint] Starting realsense-wrist-camera with auto-discover..."
            /usr/bin/python3 -m realsense_wrist_camera \
                --discover &
        fi
    fi

    # 安全网：editable 安装后确认/恢复 sm_87 torch（见函数注释）。
    reinstall_jetson_torch

    # Replace headless OpenCV with GUI version (MUST be after lerobot install)
    # lerobot's dependencies pull in opencv-python-headless + numpy>=2, so we fix it last.
    # Check via pip list (not import) because numpy mismatch may crash cv2 import.
    #
    # Orin 的 jammy/py3.10 环境需要把 numpy 钉回 <2；Thor 的 torch 2.9 支持 numpy 2，
    # 而 LeRobot 0.5.2 明确要求 numpy>=2,<2.3，钉 <2 反而会让 lerobot 依赖不满足，
    # 故 Thor 镜像设 LEROBOT_ALLOW_NUMPY2=1 跳过这一段（opencv-headless 在 numpy2 下可用）。
    if [ "${LEROBOT_ALLOW_NUMPY2:-0}" = "1" ]; then
        echo "[entrypoint] numpy>=2 环境（Thor）：保留 opencv-python-headless 与 numpy 2.x"
    elif uv pip list 2>/dev/null | grep -q "opencv-python-headless"; then
        echo "[entrypoint] Replacing opencv-python-headless with opencv-python (GUI support)..."
        uv pip uninstall opencv-python-headless opencv-python -y 2>/dev/null || true
        uv pip install "opencv-python<4.10" "numpy<2" || echo "[entrypoint] WARNING: opencv upgrade failed"
    fi
fi

exec "$@"
