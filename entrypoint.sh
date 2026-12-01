#!/bin/bash
# Prepares the container shell and opens bash.
# The shortcuts (nav_demo, demo_start, ...) are in ~/.go1_nav_aliases.

if ! grep -q "go1_nav_aliases" ~/.bashrc; then
  {
    echo "source /opt/ros/humble/setup.bash"
    echo "source /home/admin/ros_ws/install/setup.bash"
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
    echo "export CYCLONEDDS_URI=/cyclonedds_config.xml"
    echo "source ~/.go1_nav_aliases"
  } >> ~/.bashrc
fi

if [ $# -gt 0 ]; then
  # e.g. docker compose run nav <command>
  exec bash -ic "$*"
fi

echo ""
echo "  go1_route_nav container ready. Type  nav_help  for the list of commands."
echo ""
exec /bin/bash
