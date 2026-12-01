# =============================================================================
#  Demo shortcuts (loaded in every container shell)
#  Maps live in /home/admin/maps/<name>/map.yaml
#  Routes live in /home/admin/routes/<name>.yaml
# =============================================================================
NAV_MAPS=/home/admin/maps
NAV_ROUTES=/home/admin/routes

nav_help() {
  cat <<'EOF'

  --- CHECK THE LINK WITH THE DOG ---
  nav_check                      topics arriving from the dog and their rate

  --- 1) MAP ---
  nav_mapping                    SLAM Toolbox + RViz (drive the dog with 'teleop')
  nav_save_map <name>            save the map to maps/<name>/

  --- 2) ROUTE ---
  nav_record <map> <route>       record by driving the dog (then route_start / route_save):
                                 also saves speeds, stations and in-place rotations
  nav_record <map> <route> source:=clicks       route clicked in RViz ("Publish Point")
  route_start | route_save | route_undo

  --- 3) DEMO ---
  nav_demo <map> <route>         localization + Nav2 + route_follower + RViz
  nav_demo <map> <route> laps:=0         infinite laps (closed routes)
  demo_start | demo_pause | demo_resume | demo_stop | demo_state

  --- MISC ---
  teleop                         keyboard -> /cmd_vel (reduced speeds)
  nav_tf                         save the TF tree diagram to ~/frames.pdf

EOF
}

nav_check() {
  echo "== Topics expected from the dog (all must be present) =="
  local t
  # --no-daemon: the ros2 daemon is shared with the PC (host network) and may
  # list stale topics or topics seen by other processes
  local topics; topics=$(ros2 topic list --no-daemon 2>/dev/null)
  for t in /scan /tf /tf_static /kiss/odometry /cmd_vel; do
    if echo "$topics" | grep -qx "$t"; then echo "  OK      $t"; else echo "  MISSING $t"; fi
  done
  echo "== /scan rate (expected ~10 Hz) =="
  timeout 6 ros2 topic hz /scan 2>/dev/null | tail -2
  echo "== /kiss/odometry rate (expected ~10 Hz) =="
  timeout 6 ros2 topic hz /kiss/odometry 2>/dev/null | tail -2
  echo "== Dog TF (must print a Translation) =="
  timeout 6 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -m1 -A0 "Translation" \
    || echo "  NO TF odom->base_link: topics visible but no data? see README"
}

nav_mapping() { ros2 launch go1_route_nav mapping.launch.py "$@"; }

nav_save_map() {
  if [ -z "$1" ]; then echo "usage: nav_save_map <name>"; return 1; fi
  mkdir -p "$NAV_MAPS/$1"
  ros2 run nav2_map_server map_saver_cli -f "$NAV_MAPS/$1/map" --ros-args -p save_map_timeout:=10.0
}

nav_record() {
  if [ $# -lt 2 ]; then echo "usage: nav_record <map> <route> [source:=clicks]"; return 1; fi
  local m=$1 r=$2; shift 2
  ros2 launch go1_route_nav record_route.launch.py \
    map:="$NAV_MAPS/$m/map.yaml" route:="$NAV_ROUTES/$r.yaml" "$@"
}
route_start() { ros2 service call /route_recorder/start std_srvs/srv/Trigger; }
route_save()  { ros2 service call /route_recorder/save std_srvs/srv/Trigger; }
route_undo()  { ros2 service call /route_recorder/undo std_srvs/srv/Trigger; }

nav_demo() {
  if [ $# -lt 2 ]; then echo "usage: nav_demo <map> <route> [laps:=N] [autostart:=true]"; return 1; fi
  local m=$1 r=$2; shift 2
  ros2 launch go1_route_nav demo.launch.py \
    map:="$NAV_MAPS/$m/map.yaml" route:="$NAV_ROUTES/$r.yaml" "$@"
}
demo_start()  { ros2 service call /route_follower/start  std_srvs/srv/Trigger; }
demo_pause()  { ros2 service call /route_follower/pause  std_srvs/srv/Trigger; }
demo_resume() { ros2 service call /route_follower/resume std_srvs/srv/Trigger; }
demo_stop()   { ros2 service call /route_follower/stop   std_srvs/srv/Trigger; }
demo_state()  { ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /route_follower/state; }

teleop() {
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.5
}

nav_tf() { cd ~ && ros2 run tf2_tools view_frames -o frames && echo "created ~/frames.pdf"; }
