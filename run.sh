#!/bin/bash
# Starts the navigation container (interactive terminal).
# To open more terminals in the same container: ./attach.sh
cd "$(dirname "$0")"
set -a; . ./.env; set +a

xhost +local:docker > /dev/null 2>&1 || echo "(xhost not available: RViz may not open)"

docker run --rm -it \
  --name go1_route_nav_container \
  --network=host \
  --ipc=host \
  -e DISPLAY="$DISPLAY" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
  -e ROS_LOCALHOST_ONLY="$ROS_LOCALHOST_ONLY" \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=/cyclonedds_config.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD/cyclonedds_config.xml":/cyclonedds_config.xml:ro \
  -v "$PWD/bash_aliases.sh":/home/admin/.go1_nav_aliases:ro \
  -v "$PWD/config":/home/admin/config \
  -v "$PWD/maps":/home/admin/maps \
  -v "$PWD/routes":/home/admin/routes \
  go1_route_nav:latest "$@"
