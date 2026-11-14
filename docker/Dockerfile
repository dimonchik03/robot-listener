FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive

# ros-jazzy-ros-gz pulls Gazebo Harmonic (the official Jazzy pairing).
# libegl*/mesa enable --headless-rendering for the gpu_lidar sensor without a GPU.
# yasmin provides the courier mission FSM plus the live state-graph viewer.
# rapidfuzz backs the >=85 fuzzy match on taught location names.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-robot-localization \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-xacro \
    ros-jazzy-yasmin \
    ros-jazzy-yasmin-ros \
    ros-jazzy-yasmin-viewer \
    ros-jazzy-rosbag2-storage-mcap \
    python3-rapidfuzz \
    python3-pytest \
    python3-pip \
    libegl1 \
    libegl-mesa0 \
    libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Tier-2 intent parsing only; the frozen demo phrases never leave the regex tier.
# PEP 668 marks the system env as externally managed, hence --break-system-packages.
RUN python3 -m pip install --no-cache-dir --break-system-packages openai==1.59.6
RUN python3 -m pip install --no-cache-dir --break-system-packages \
    fastapi==0.115.12 'uvicorn[standard]==0.34.3' piper-tts==1.3.0

# Optional GUI (`make gui`): Gazebo's Qt client rendered by Xvfb/llvmpipe and
# streamed to the host browser through x11vnc + noVNC, because macOS ships no X
# server. scrot captures that virtual screen for `make screenshot`.
# Separate layer on purpose: it must not invalidate the ROS/Gazebo layer above.
RUN apt-get update && apt-get install -y --no-install-recommends \
    xvfb \
    x11vnc \
    novnc \
    websockify \
    scrot \
    && rm -rf /var/lib/apt/lists/*

ENV LIBGL_ALWAYS_SOFTWARE=1

WORKDIR /ws

COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/gui.sh /gui.sh
RUN chmod +x /entrypoint.sh /gui.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
