# syntax=docker/dockerfile:1
#
# Simulation + lab UI image for the Exodus arm (ROS 2 Humble). Built from THIS repository.
#
#   docker compose build          (or: docker build -f docker/Dockerfile .)
#
# Layers, slowest-changing first so rebuilds are cheap:
#   1. Official ROS 2 Humble desktop image (Ubuntu 22.04 + ROS + RViz). amd64 only for now.
#   2. rosdep installs every system dependency declared in the package.xml files of src/.
#   3. colcon builds every package in src/ (motor driver, gripper driver, URDF, MoveIt config,
#      controllers, lab UI).
#
# Excluded on purpose: arm_vision (ZED SDK + YOLO need a GPU and the camera; handled separately).

ARG ROS_DISTRO=humble
FROM osrf/ros:${ROS_DISTRO}-desktop AS base

ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO} \
    DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    WS=/ws

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip mesa-utils libgl1-mesa-dri curl \
    && rm -rf /var/lib/apt/lists/*

# Python deps of the lab UI backend (not packaged in Ubuntu 22.04 at usable versions).
COPY docker/requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

# ---------------------------------------------------------------------------
# Only the package.xml files first, so the slow rosdep layer stays cached until
# a dependency actually changes.
# ---------------------------------------------------------------------------
FROM base AS manifests
COPY src /tmp/src
RUN mkdir -p /tmp/manifests \
    && cd /tmp/src \
    && find . -name package.xml -not -path "./arm_vision/*" -exec cp --parents {} /tmp/manifests \;

FROM base AS deps
COPY --from=manifests /tmp/manifests ${WS}/src
# `dynamixel_sdk` resolves to the apt package ros-humble-dynamixel-sdk (the in-repo
# src/DynamixelSDK folder is an empty git submodule entry).
RUN apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths ${WS}/src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# Build the workspace
# ---------------------------------------------------------------------------
FROM deps AS app
COPY src ${WS}/src
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd ${WS} \
    && colcon build --symlink-install --event-handlers console_direct- \
         --packages-skip arm_vision \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo "source ${WS}/install/setup.bash" >> /root/.bashrc

# Recorded in every experiment run's meta.json (CI passes the commit SHA).
ARG GIT_SHA=unknown
ARG IMAGE_NAME=local
ENV LAB_UI_GIT_SHA=${GIT_SHA} \
    LAB_UI_IMAGE=${IMAGE_NAME}

WORKDIR ${WS}
EXPOSE 5871
ENTRYPOINT ["/entrypoint.sh"]
# The lab UI is the entry point; it starts the arm (moveit.launch.py) from its System tab.
CMD ["python3", "-m", "arm_lab_ui.main"]
