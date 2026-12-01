# Workspace for out-of-the-box Go1 Teach & Repeat Navigation

This project aims to let a Go1 Unitree robot dog follow a recorded route through Navigation 2, on ROS 2 Humble.

§


---


# Content

This project borns as an applicative oriented project, here you will find a ready for building container workspace that runs on the **laptop**.
The dog runs the helios16p wrapper unchanged; the two sides talk through the zenoh containers (zenoh_go1 router on the dog, zenoh_client on the laptop).

What it does:

- Builds the map with SLAM Toolbox.

- Records a route: by driving the dog (teach), by clicking points in Rviz, or by writing a yaml by hand.

- Localizes the dog in the map at demo time without clicking in Rviz, and makes it follow the route faithfully (repeat): open or looped routes, multiple laps, out-and-back A-B-A.

- If something gets on the route or near the dog it **stops, waits** for it to clear and **resumes**. It never goes around.

The container workspace contains:

- The ros2 humble go1_route_nav package

- A passwd.txt for configuring your users passwords (create it from passwd.txt.example)

- A build.sh script for building your container

- A run.sh script for running the container after having built it, and an attach.sh to open other terminals in the same container

- An entrypoint.sh to let you tune the container's boot, and a bash_aliases.sh with all the shortcuts (type nav_help inside the container)

- An xml config file for Eclipse Cyclone DDS rmw, the same used by zenoh_client

- A .env file holding ROS_DOMAIN_ID (must match zenoh_client, actually 7) and ROS_LOCALHOST_ONLY=0

- The dockerfile needed for the build and a docker-compose.yaml file to spin the container using compose plugin

- A config folder and the maps and routes folders, mounted into the container: edit and relaunch, without rebuilding.

  **NOTE:* ROS_LOCALHOST_ONLY must stay 0 and zenoh_client must **not** be started with --ros-localhost-only:
           with localhost only, Cyclone disables multicast and the container stops receiving data as soon as more ROS processes are open on the PC.


---

# § Architecture 

```
 DOG (unchanged)                                   LAPTOP (this container)
 rslidar_sdk -> /rslidar_points                     map_server ── /map
 pointcloud_to_laserscan -> /scan ──┐               amcl ──────── TF map->odom
 kiss_icp -> /kiss/odometry, TF ────┤  zenoh  ───►  controller_server (Regulated Pure Pursuit)
            odom->base_link         │                    │ cmd_vel_nav
 cmd_processor <- /cmd_vel  ◄───────┘  zenoh  ◄───  route_follower ── /cmd_vel gate
 (-> HighCmd -> udp_high)                              (route, obstacle stop, safety)
```

Navigation 2 uses only map_server, amcl, controller_server and lifecycle_manager.
No planner, bt_navigator or collision_monitor: with a fixed route they are not needed, and fewer nodes means fewer things that can fail to activate.

---

## § Workspace structure 

In the ros_ws workspace there is the following package:

go1_route_nav (custom package, python)

```
route_nav_cyclone_teach_repeat/
├── Dockerfile, build.sh, run.sh, attach.sh, docker-compose.yaml, .env
├── entrypoint.sh, bash_aliases.sh
├── cyclonedds_config.xml
├── config/        nav2_params, route_follower, route_recorder, slam_toolbox, demo.rviz
├── maps/  routes/
└── ros_ws/src/go1_route_nav/
    ├── go1_route_nav/  route_follower.py, route_recorder.py, route_utils.py, ros_utils.py, launch_common.py
    ├── launch/         mapping, record_route, demo
    └── test/           test_route_utils.py
```

---


## § Package functions 

route_utils: Route geometry and I/O without ROS dependencies (load/save, resampling, smoothing, pivot detection, clearance checks), covered by unit tests.

ros_utils: TF lookup, path and marker helpers shared by recorder and follower.

route_recorder: Teach phase, records points, speeds, stops and in-place rotations from the dog pose in the map (or points clicked in Rviz).

route_follower: Repeat phase, sends the route to controller_server, gates /cmd_vel, stops on obstacles and resumes, replays recorded speeds and stations.

launch_common: Shared localization, lifecycle manager and Rviz pieces used by the launch files.

---


## § Launch file parameters 

mapping.launch.py has no mandatory parameters.

record_route.launch.py:

- map:='<map yaml>' -> the map saved with map_saver.

- route:='<route yaml>' -> where to save the route, by default its /home/admin/routes/route.yaml.

- source:=tf/clicks -> tf records by driving the dog, clicks records the points clicked in Rviz, by default its tf.

- initial_x, initial_y, initial_yaw -> optional initial pose for AMCL.

demo.launch.py:

- map:='<map yaml>' -> the map saved with map_saver.

- route:='<route yaml>' -> the route to follow.

- laps:=<int> -> laps to do, closed routes only (0 = infinite), by default its 1.

- autostart:=True/False -> starts by itself as soon as localized, by default its False.

Common to all of them:

- config_dir:='<path>' -> the config folder, by default the one mounted into the container.

- use_rviz:=True/False -> opens Rviz, by default its True.

The aliases in bash_aliases.sh already pass map and route for you (e.g. nav_demo stand loop laps:=0).

---


## § Configuration files 

The config folder holds the parameters, the ones you'll probably want to change are:

file | parameter | default | what it does
-----|-----------|---------|-------------
nav2_params.yaml | FollowPath.desired_linear_vel | 0.25 m/s | cruise speed (routes without recorded speeds)
nav2_params.yaml | FollowPath.lookahead_dist | 0.5 m | shorter = more faithful route, longer = smoother
nav2_params.yaml | FollowPath.rotate_to_heading_angular_vel | 0.6 rad/s | in-place rotation speed at pivot points (max_angular_accel must stay 12, KISS-ICP does not publish velocity)
nav2_params.yaml | general_goal_checker.xy_goal_tolerance | 0.10 m | arrival accuracy at pivot points and route end
route_follower.yaml | max_linear_speed / max_angular_speed | 0.30 m/s / 0.80 rad/s | absolute limits, also for recorded speeds and rotations
route_follower.yaml | use_recorded_speed / use_stations | true | teach & repeat: recorded speeds / recorded stops and rotations
route_follower.yaml | stop_distance | 0.30 m | distance from the nose at which to stop
route_follower.yaml | corridor_half_width | 0.19 m | half width of the checked corridor
route_follower.yaml | safety_front / rear / left / right | 0.10 / 0.10 / 0.23 / 0.23 m | box safety zone, distance from each body edge
route_follower.yaml | safety_zone_shape | box | box = distance per side, radial = circle (safety_radius 0.45 m, safety_center_x -0.025 m)
route_follower.yaml | lidar_min_range | 0.35 m | LiDAR blind range, a warning is printed if a zone edge falls inside it
route_follower.yaml | clear_hold_time | 2.0 s | how long it must stay clear before resuming
route_follower.yaml | front_offset | 0.30 m | LiDAR -> nose distance
route_follower.yaml | pivot_angle_deg | 80° | sharper turns: precise arrival + in-place rotation (180 = never)
route_recorder.yaml | rotation_center_x, stop_speed, move_speed, still_window | - | tune them if in-place rotations or stops are misdetected while recording
route_recorder.yaml | record_timing | true | false records the points only

Keep in mind that the safety zone sizes are the smallest still visible by the LiDAR: every box edge is at least 0.40 m from it, beyond the 0.35 m blind range.
The route corridor only counts points outside the safety zone, so the same obstacle is never counted twice.

---

## § Launch description 

**NODE** | map_server: Loads the map saved with map_saver.

**NODE** | amcl: Localizes the dog and provides the map -> odom tf,
	# the initial pose is sent by route_follower from the route start_pose, no need to click in Rviz.

**NODE** | controller_server: Regulated Pure Pursuit, follows the route window sent by route_follower and outputs cmd_vel_nav.

**NODE** | lifecycle_manager: Brings up the navigation nodes.

**NODE** | route_recorder: (record_route.launch.py) records the route.

**NODE** | route_follower: (demo.launch.py) the only path from controller_server to the dog's /cmd_vel.

**NODE** | slam_toolbox: (mapping.launch.py) builds the map.

**NODE** | rviz2: Starts a preconfigured rviz2 session with route, corridor, safety zone and stations.

---

## § Behaviour 

# Clocks* 
The LiDAR driver uses use_lidar_clock true, so scan, odometry and tf are stamped with the LiDAR clock, unrelated to the laptop one.
The package never compares the dog timestamps with the laptop time: paths are sent with a zero stamp (latest tf) and data freshness is measured with the arrival time on the laptop.

**NOTE:* the Helios clock restarts from 1 January 2017 at every power-on: after restarting the dog, restart nav_mapping / nav_record / nav_demo too.

# Loop routes and pivot points* 
Navigation 2 never receives the whole loop, but a 3 m window ahead of the dog updated every meter, so the dog does not slow down between segments.
Turns sharper than pivot_angle_deg are reached exactly and done in place, gentle curves stay curves.
A route that ends where it starts (e.g. A-B-A) is automatically treated as a loop.

# Teach & repeat* 
While recording by driving the dog, besides the points also speeds, stops and in-place rotations are saved, and the demo replays them:

- Same speed point by point, never above max_linear_speed.

- Same stops, same duration.

- Same in-place rotations, same direction (even beyond 180°), same duration, never above max_angular_speed.

- Rotations done before setting off are repeated at the start (start_actions) if the dog starts from the start mark.

Stops shorter than 0.8 s without rotation are ignored, and the waits before setting off and before route_save are not saved.
During a wait the dog does not stop for obstacles (its already still), a rotation does not start, or stops, if something is on the route or in the safety zone.
Stations are printed in the log and shown in Rviz as blue spheres, and can be corrected by hand in the route yaml.

# States* 
INIT -> LOCALIZING -> READY -> FOLLOWING <-> STATION <-> BLOCKED (obstacle) / WAITING (stale data or uncertain localization) / PAUSED -> DONE

# Safety* 

- Controller commands reach the dog only through route_follower, which blocks them on obstacles, stale scan or odometry (0.5 s), uncertain localization, or any state other than FOLLOWING. Speeds are capped whatever the controller asks.

- After demo_start the dog moves only after having seen route and safety zone clear for clear_hold_time.

- The reaction distance grows with speed: max(reaction_margin, speed x reaction_time).

- During in-place rotations the safety zone also includes the circle swept by the body around the LiDAR.

- If the laptop stops transmitting, cmd_processor on the dog zeroes the speed after 250 ms.

**NOTE:* the LiDAR does not see below 0.35 m, look at the dog before demo_start, and keep the Unitree remote in your hand during the demo.

---

## § Building 

Create passwd.txt from passwd.txt.example (or copy the one of rosnav2_cyclone), check .env, then:

```bash
./build.sh
```

The code is copied into the image, so after any change to the package run ./build.sh again; config, maps and routes are mounted and need no rebuild.

---

## § Usage 

On the dog start the wrapper and the zenoh router as usual, on the laptop:

```bash
cd zenoh_client && ./run.sh                          # terminal 1: zenoh bridge
cd route_nav_cyclone_teach_repeat && ./run.sh        # terminal 2: this container
./attach.sh                                          # other terminals in the same container
nav_check                                            # /scan, /tf, /tf_static, /kiss/odometry, /cmd_vel must be OK
```

*Map* (if the environment is new):

```bash
nav_mapping                  # terminal A: SLAM Toolbox + Rviz
teleop                       # terminal B: drive the dog slowly around the whole environment
nav_save_map stand           # terminal B: saves to maps/stand/
```

*Route*:

```bash
nav_record stand loop        # map + AMCL + recorder + Rviz
```

Set the pose with 2D Pose Estimate until the scan matches the map, put the dog on the start point and mark it on the floor,
then route_start, drive the path with teleop and route_save (routes/loop.yaml). Come back within 60 cm of the start for a loop.
With source:=clicks use the Publish Point tool instead (route_undo removes the last point). For hand written routes see routes/example.yaml.

Keep the route at least 50 cm from walls and tables: at startup a WARNING lists the segments that are too close.

*Demo*:

```bash
nav_demo stand loop           # 1 lap
nav_demo stand loop laps:=0   # infinite laps (loop routes only)
```

Wait for [READY], then from another terminal:

- demo_start -> starts from the route point closest to the dog (max 1 m).

- demo_pause / demo_resume -> manual pause and resume.

- demo_stop -> stops the mission, demo_start restarts from there.

- demo_state -> current state.

---

## § Troubleshooting 

- nav_check says MISSING -> zenoh bridge not connected, or different ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY between the containers.

- Topics visible but no data -> check ROS_LOCALHOST_ONLY=0 and that zenoh_client is not started with --ros-localhost-only, then restart bridge and container.

- ros2 topic list shows topics that no longer exist -> the ros2 daemon is shared with the host: ros2 daemon stop.

- Nothing arrives after powering the dog back on -> the LiDAR clock restarted, restart the nav command.

- Stays in LOCALIZING -> /scan or /tf are not arriving from the dog.

- WAITING: uncertain localization -> 2D Pose Estimate in Rviz, it resumes by itself.

- Always stops at the same point -> the route passes too close to a wall.

- Slow rotations at corners, then Failed to make progress -> max_angular_accel too low in nav2_params.yaml.

- Rviz does not open -> on the host xhost +local:docker.

- Permission errors on maps or routes -> sudo chown -R $USER maps routes on the host.

---

## § Next steps 

Soon there will be:

- Low obstacles detection, lowering min_height of pointcloud_to_laserscan on the dog side (actually only obstacles from the LiDAR height upwards are seen).

- Reduced Wi-Fi bandwidth, removing the point clouds not needed for navigation from the zenoh_client subscribers.

---

## § Infos on the project 

This project is currently a cooperational project led by Links Foundation and ITS Meccatronica e Aerospazio Piemonte (MAP).
