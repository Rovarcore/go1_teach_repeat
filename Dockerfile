# =============================================================================
#  NAVIGATION container for the Go1 Air "fixed route" demo
#  Runs on the LAPTOP (Ubuntu 22.04) next to the zenoh_client container.
#  Same setup as rosnav2_cyclone: admin user, passwords from a secret,
#  CycloneDDS, host network.
# =============================================================================
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

USER root

RUN useradd -ms /bin/bash admin && usermod -aG sudo admin

# Only the Nav2 packages actually needed (no planner, bt_navigator, route_server):
# fewer nodes = fewer things that can fail to activate.
RUN apt-get update && apt-get install -y --no-install-recommends \
      sudo nano \
      python3-colcon-common-extensions python3-numpy python3-yaml \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-nav2-map-server \
      ros-humble-nav2-amcl \
      ros-humble-nav2-controller \
      ros-humble-nav2-regulated-pure-pursuit-controller \
      ros-humble-nav2-lifecycle-manager \
      ros-humble-nav2-msgs \
      ros-humble-nav2-rviz-plugins \
      ros-humble-slam-toolbox \
      ros-humble-rviz2 \
      ros-humble-teleop-twist-keyboard \
      ros-humble-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

# root and admin passwords from passwd.txt (line 1 = root, line 2 = admin),
# as in rosnav2_cyclone. See build.sh.
RUN --mount=type=secret,id=pusrs \
    echo "root:$(sed -n '1s/\s*#.*$//p' /run/secrets/pusrs)" | chpasswd
RUN --mount=type=secret,id=pusrs \
    echo "admin:$(sed -n '2s/\s*#.*$//p' /run/secrets/pusrs)" | chpasswd

COPY cyclonedds_config.xml /cyclonedds_config.xml
COPY entrypoint.sh /entrypoint.sh
COPY bash_aliases.sh /home/admin/.go1_nav_aliases
RUN chmod +x /entrypoint.sh

# go1_route_nav package built inside the image
COPY --chown=admin:admin ros_ws/src /home/admin/ros_ws/src
RUN mkdir -p /home/admin/config /home/admin/maps /home/admin/routes \
    && chown -R admin:admin /home/admin

USER admin
WORKDIR /home/admin/ros_ws
RUN . /opt/ros/humble/setup.sh && colcon build && rm -rf build log

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV CYCLONEDDS_URI=/cyclonedds_config.xml
# The launch files read the parameters from here (config/ folder mounted from the host)
ENV GO1_NAV_CONFIG_DIR=/home/admin/config

WORKDIR /home/admin
ENTRYPOINT ["/entrypoint.sh"]
