FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      python3-pip \
      ros-humble-robot-state-publisher \
      ros-humble-rviz2 \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir \
      pytest "numpy<2" scipy casadi

WORKDIR /ws
COPY ros2/autotunempc_sample /ws/src/autotunempc_sample
COPY ros2/sim /ws/sim

RUN source /opt/ros/humble/setup.bash \
    && colcon build --packages-select autotunempc_sample

RUN printf '%s\n' \
  '#!/usr/bin/env bash' \
  'set -e' \
  'source /opt/ros/humble/setup.bash' \
  'source /ws/install/setup.bash' \
  'exec "$@"' > /ros_entrypoint_ws.sh \
  && chmod +x /ros_entrypoint_ws.sh

ENTRYPOINT ["/ros_entrypoint_ws.sh"]
CMD ["bash"]
