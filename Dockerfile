# ============================================================
# ROSpug RL — Full Development Image
# Base: ROS Melodic (Ubuntu 18.04)
# Adds: Python 3.10 venv with MuJoCo, PyTorch, Gymnasium, SB3
# ============================================================
FROM osrf/ros:melodic-desktop-full

# Avoid interactive prompts during apt installs
ENV DEBIAN_FRONTEND=noninteractive

# ── System packages ──────────────────────────────────────────
RUN apt-get update && apt-get install -y \
    software-properties-common \
    curl wget git nano \
    ros-melodic-effort-controllers \
    ros-melodic-joint-state-publisher \
    ros-melodic-robot-state-publisher \
    ros-melodic-xacro \
    ros-melodic-gazebo-ros-control \
    libosmesa6-dev \
    libgl1-mesa-glx \
    libglfw3 \
    patchelf \
    && rm -rf /var/lib/apt/lists/*

# ── Python 3.10 (from deadsnakes PPA) ───────────────────────
# ROS keeps Python 2.7 / 3.6. We install 3.8 in a venv so they don't conflict.
# Python 3.8 is fully supported on Ubuntu 18.04 via deadsnakes.
RUN add-apt-repository ppa:deadsnakes/ppa -y && \
    apt-get update && \
    apt-get install -y python3.8 python3.8-dev python3.8-venv python3.8-distutils && \
    rm -rf /var/lib/apt/lists/*

# Bootstrap pip for Python 3.8
RUN python3.8 -m ensurepip || curl -sS https://bootstrap.pypa.io/pip/3.8/get-pip.py | python3.8

# ── RL Virtual Environment ────────────────────────────────────
# All RL libraries go here. Activate with: source /opt/rl_venv/bin/activate
# Or call directly: /opt/rl_venv/bin/python
RUN python3.8 -m venv /opt/rl_venv

# Pin pip to 24.3.1 — pip 25.x has a hash verification bug with transitive deps
RUN /opt/rl_venv/bin/pip install "pip==24.3.1"

# Install packages one per RUN so Docker caches each layer individually
# (a rebuild after a failure resumes from the last successful layer)
RUN /opt/rl_venv/bin/pip install numpy
RUN /opt/rl_venv/bin/pip install scipy
RUN /opt/rl_venv/bin/pip install matplotlib
RUN /opt/rl_venv/bin/pip install imageio
RUN /opt/rl_venv/bin/pip install pyyaml
RUN /opt/rl_venv/bin/pip install rospkg catkin_pkg
RUN /opt/rl_venv/bin/pip install mujoco
RUN /opt/rl_venv/bin/pip install "gymnasium==0.29.1"
RUN /opt/rl_venv/bin/pip install tensorboard
RUN /opt/rl_venv/bin/pip install stable-baselines3

# PyTorch CUDA 12.6 — compatible with GTX 1650 Ti and RTX 3060 (driver 580 / CUDA 13.0)
RUN /opt/rl_venv/bin/pip install torch \
    --index-url https://download.pytorch.org/whl/cu126

# Convenience aliases
RUN echo 'alias rl-python="/opt/rl_venv/bin/python"' >> /root/.bashrc && \
    echo 'alias rl-pip="/opt/rl_venv/bin/pip"' >> /root/.bashrc && \
    echo 'alias tb="/opt/rl_venv/bin/tensorboard --logdir /root/pug_ws/pug_rl/logs --host 0.0.0.0"' >> /root/.bashrc

# ── ROS Workspace Build ───────────────────────────────────────
# The workspace is volume-mounted at runtime, not baked into the image.
# This RUN block runs at image build time as a convenience check.
RUN echo "source /opt/ros/melodic/setup.bash" >> /root/.bashrc

# ── Entrypoint ────────────────────────────────────────────────
COPY docker-entrypoint.sh /docker-entrypoint.sh
RUN chmod +x /docker-entrypoint.sh
ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["bash"]
