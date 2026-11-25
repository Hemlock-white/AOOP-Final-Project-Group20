# =============================================================================
# Dockerfile — ShellBot ROS Noetic 開發容器
#
# 包含：ROS Noetic + Gazebo 11 + Python 3.8 + Miniconda
#
# 建置：
#   docker build -t shellbot:noetic .
#
# 執行（含 GUI，需要 X server，WSL2 見下方說明）：
#   docker run -it --rm \
#     -e DISPLAY=$DISPLAY \
#     -v /tmp/.X11-unix:/tmp/.X11-unix \
#     -v $(pwd):/workspace \
#     --name shellbot_dev \
#     shellbot:noetic
#
# Windows (WSL2) + X410 / VcXsrv / WSLg：
#   在 WSL2 終端執行以上指令，GUI 將透過 WSLg 顯示
# =============================================================================

FROM ros:noetic-robot

LABEL maintainer="shellbot-team"
LABEL description="ShellBot Spherical-Hexapod ROS Noetic development environment"

# ── 系統套件 ─────────────────────────────────────────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
    # ROS Noetic 完整桌面（含 Gazebo 11、RViz、MoveIt）
    ros-noetic-desktop-full \
    # ROS 控制
    ros-noetic-ros-control \
    ros-noetic-ros-controllers \
    ros-noetic-controller-manager \
    ros-noetic-joint-state-controller \
    ros-noetic-position-controllers \
    # 導航
    ros-noetic-navigation \
    ros-noetic-move-base \
    ros-noetic-map-server \
    ros-noetic-amcl \
    # TF / 感測器
    ros-noetic-tf2-ros \
    ros-noetic-tf-conversions \
    # catkin 工具
    python3-catkin-tools \
    python3-rosdep \
    python3-pip \
    # 開發工具
    git \
    wget \
    curl \
    vim \
    tmux \
    build-essential \
    && rm -rf /var/lib/apt/lists/*

# ── Miniconda（用於 RL / 數值分析，與 ROS Python 隔離）──────────────────────
RUN wget -q https://repo.anaconda.com/miniconda/Miniconda3-py38_23.3.1-0-Linux-x86_64.sh \
        -O /tmp/miniconda.sh && \
    bash /tmp/miniconda.sh -b -p /opt/miniconda && \
    rm /tmp/miniconda.sh

ENV PATH="/opt/miniconda/bin:${PATH}"

# ── Mamba（記憶體高效的 conda solver，替代原本的 conda solver）──────────────
# conda 的 SAT solver 在解析 pinocchio 等大型依賴樹時會耗盡記憶體；
# mamba 使用 C++ libsolv，速度更快且記憶體佔用低十倍以上。
RUN conda install -n base -c conda-forge mamba --quiet --yes

# ── Conda shellbot 環境 ───────────────────────────────────────────────────────
COPY environment.yml /tmp/environment.yml
RUN mamba env create -f /tmp/environment.yml && \
    mamba clean -afy && \
    conda clean -afy

# ── 工作目錄 & catkin workspace 初始化 ──────────────────────────────────────
ENV CATKIN_WS=/catkin_ws
RUN mkdir -p ${CATKIN_WS}/src

# 複製 ROS packages（在實際掛載情況下，此步驟可略過，以 volume mount 取代）
WORKDIR ${CATKIN_WS}/src

# ── Python 套件（ROS 系統 Python 3.8）───────────────────────────────────────
# ROS nodes and catkin use Ubuntu's Python. Keep conda available for training.
ENV PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:/opt/miniconda/bin"
RUN /usr/bin/python3 -m pip install --no-cache-dir \
    numpy==1.24.4 \
    scipy==1.10.1 \
    transforms3d \
    rospkg \
    catkin-pkg

# ── 環境設定 ─────────────────────────────────────────────────────────────────
RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "# 自動 source catkin workspace（若已建置）" >> /root/.bashrc && \
    echo '[[ -f /catkin_ws/devel/setup.bash ]] && source /catkin_ws/devel/setup.bash' >> /root/.bashrc && \
    echo "# conda shellbot 環境捷徑" >> /root/.bashrc && \
    echo "alias shellbot-env='conda activate shellbot'" >> /root/.bashrc && \
    echo "# workspace 捷徑" >> /root/.bashrc && \
    echo "alias cdws='cd /catkin_ws/src'" >> /root/.bashrc

# ── rosdep 初始化 ────────────────────────────────────────────────────────────
RUN rosdep update

# ── entrypoint ───────────────────────────────────────────────────────────────
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /catkin_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
