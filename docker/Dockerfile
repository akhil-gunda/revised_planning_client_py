# syntax=docker/dockerfile:1
# Build context: the repository root (see compose.yaml).
# The Python clients and the web UI only need ROS 2 and the message packages of the planning server,
# so the image is based on ros-base instead of the Tesseract image.

ARG ROS_DISTRO=jazzy
ARG BASE_IMAGE=ros:${ROS_DISTRO}-ros-base

FROM ${BASE_IMAGE}

ARG ROS_DISTRO
ARG CURRENT_UID=1000:1000

USER root

# octomap-msgs and ros-industrial-cmake-boilerplate: to build tesseract_msgs.
# controller-manager-msgs and ur-dashboard-msgs: the status checks of the trajectory executor.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git \
        python3-colcon-common-extensions \
        python3-pip \
        python3-vcstool \
        ros-${ROS_DISTRO}-control-msgs \
        ros-${ROS_DISTRO}-controller-manager-msgs \
        ros-${ROS_DISTRO}-interactive-markers \
        ros-${ROS_DISTRO}-octomap-msgs \
        ros-${ROS_DISTRO}-ros-industrial-cmake-boilerplate \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-ur-dashboard-msgs \
    && rm -rf /var/lib/apt/lists/*

# The web UI: browser 3D view and the robot's mesh files.
RUN pip install --no-cache-dir --break-system-packages \
        viser==1.1.1 trimesh==5.2.2 pycollada==0.9.3

RUN user_id="${CURRENT_UID%%:*}" \
    && group_id="${CURRENT_UID##*:}" \
    && existing_user="$(getent passwd "${user_id}" | cut -d: -f1)" \
    && existing_group="$(getent group "${group_id}" | cut -d: -f1)" \
    && if [ -z "${existing_group}" ]; then \
         groupadd --gid "${group_id}" tesseract; \
         existing_group=tesseract; \
       fi \
    && if [ -n "${existing_user}" ]; then \
         usermod --login tesseract \
                 --home /home/tesseract \
                 --gid "${group_id}" \
                 "${existing_user}"; \
       else \
         useradd --uid "${user_id}" \
                 --gid "${group_id}" \
                 --home-dir /home/tesseract \
                 --shell /bin/bash \
                 tesseract; \
       fi \
    && install -d -o "${user_id}" -g "${group_id}" /home/tesseract

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# The message packages the clients use. Only these are built from the cloned repositories.
COPY docker/dependencies.repos /opt/planning_dependencies/dependencies.repos
# Where the planning interfaces come from, e.g. a fork.
ARG PLANNING_INTERFACES_URL=https://github.com/ROS-Industrial-Session-C/tesseract_planning_interfaces.git
RUN sed -i "s#url: .*/tesseract_planning_interfaces.git#url: ${PLANNING_INTERFACES_URL}#" \
        /opt/planning_dependencies/dependencies.repos

RUN \
    cd /opt/planning_dependencies \
    && mkdir -p src \
    && GIT_TERMINAL_PROMPT=0 \
       vcs import --shallow --input dependencies.repos src \
    && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build \
        --packages-select \
          tesseract_msgs \
          tesseract_planning_profile_msgs \
          tesseract_planning_instruction_msgs \
          tesseract_planning_kinematics_msgs \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log src

# The clients, from this repository. Symlink install, and src and build are kept: compose.yaml mounts
# the repository over src, so edited config, profiles, scenes and programs are used without a rebuild.
COPY . /opt/revised_planning_client/src/revised_planning_client_py

RUN cd /opt/revised_planning_client \
    && source /opt/planning_dependencies/install/setup.bash \
    && colcon build --symlink-install --packages-select revised_planning_client_py \
    && rm -rf log

COPY --chmod=755 docker/entrypoint.sh /usr/local/bin/entrypoint.sh

USER tesseract
WORKDIR /home/tesseract
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
