ARG BASE_IMAGE=nvcr.nju.edu.cn/nvidia/isaac-lab:2.2.0
FROM ${BASE_IMAGE}

# ---- ROS2 Humble (清华大学镜像源) ----
RUN set -eux; \
    . /etc/os-release; \
    printf '%s\n' \
      "deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ ${UBUNTU_CODENAME} main restricted universe multiverse" \
      "deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ ${UBUNTU_CODENAME}-updates main restricted universe multiverse" \
      "deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ ${UBUNTU_CODENAME}-backports main restricted universe multiverse" \
      "deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ ${UBUNTU_CODENAME}-security main restricted universe multiverse" \
      > /etc/apt/sources.list; \
    apt-get update; \
    apt-get install -y --no-install-recommends ca-certificates curl gnupg; \
    curl -sSL https://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg; \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu ${UBUNTU_CODENAME} main" \
      > /etc/apt/sources.list.d/ros2.list; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      ros-humble-ros-base \
      ros-humble-image-transport \
      ros-humble-image-transport-plugins \
      ros-humble-cv-bridge \
      ros-humble-message-filters \
      ros-humble-rqt-image-view \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-ament-cmake \
      ros-humble-rosidl-default-generators \
      ros-humble-rosidl-default-runtime \
      ros-humble-std-msgs \
      ros-humble-geometry-msgs \
      ros-humble-sensor-msgs \
      python3-colcon-common-extensions; \
    rm -rf /var/lib/apt/lists/*

# ---- ROS2 子进程所需 Python 3.10 包 ----
# python3-opencv 用 apt 安装（带 GTK GUI 支持，pip 的 manylinux wheel 不带 GUI）
# 基础镜像预装了 sury/php PPA 的新版 libbrotli1(1.1.0)，与 Jammy 的 libbrotli-dev(依赖 1.0.9) 冲突
# 需清掉冲突源 + 强制降级已安装的 libbrotli1 回 Jammy 版本
RUN rm -rf /etc/apt/sources.list.d/* && \
    apt-get update && \
    apt-get install -y --allow-downgrades --no-install-recommends \
    libbrotli1/jammy \
    libfreetype6-dev python3-pip python3-opencv libgtk-3-dev && \
    rm -rf /var/lib/apt/lists/* && \
    /usr/bin/python3 -m pip install --no-cache-dir -i https://pypi.tuna.tsinghua.edu.cn/simple \
    "numpy<2" pyzmq h5py ikpy "pin<3" pyyaml empy lark protobuf "rerun-sdk==0.23.0" \
    "websockets>=12,<16"
# rerun-sdk 供 dataset 回放预览（teleoperation/tools/playback）使用。
# 锁 0.23.0 的原因：0.24+ 元数据要求 numpy>=2，与本容器 numpy<2（cv_bridge 兼容）冲突；
# 只影响控制 Python（/usr/bin/python3），与 Isaac Sim 环境无关。

# ---- C++ 图像桥接编译依赖 ----
RUN apt-get update && apt-get install -y --no-install-recommends g++ make libzmq3-dev && \
    rm -rf /var/lib/apt/lists/*

# ---- Walker S2 ROS2 SDK message packages ----
# 与容器内 run.sh init 共用同一份编译脚本，产物仍在 /opt/ubt_sim/walker_sdk_ros2_msgs
COPY teleoperation/msgs/walker_s2 /opt/ubt_sim/msgs/walker_s2
RUN bash /opt/ubt_sim/msgs/walker_s2/build.sh

# ---- TienKung Dex ROS2 message packages（brainco/inspire/ros2_bridge）----
# 固化到镜像，避免容器运行时因缺少消息包导致桥接退出。
COPY teleoperation/msgs/tienkung_dex /opt/ubt_sim/msgs/tienkung_dex
RUN bash /opt/ubt_sim/msgs/tienkung_dex/build.sh

# ---- 安装 ubt_sim 到 Isaac Sim Python 3.11 ----
# run.sh init 的第一步，固化到镜像避免运行时 ModuleNotFoundError。
COPY . /ubt_sim
RUN /isaac-sim/python.sh -m pip install --no-cache-dir -e /ubt_sim/source \
    -i https://pypi.tuna.tsinghua.edu.cn/simple \
    && /isaac-sim/python.sh -m pip install --no-cache-dir "pyzmq>=25" \
    -i https://pypi.tuna.tsinghua.edu.cn/simple
