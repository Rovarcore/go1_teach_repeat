"""route_follower: makes the Go1 walk a recorded route, using Nav2.

What it does, in short:
  1. Loads the route (YAML) and resamples it with a fixed step.
  2. Initializes AMCL with the start pose saved in the route
     (so there is no need to click "2D Pose Estimate" in RViz at every demo).
  3. Sends Nav2's controller_server (FollowPath action, Regulated Pure Pursuit
     controller) one route segment at a time (sliding window of a few meters):
     no planner, the dog follows the route closely.
  4. On every LiDAR scan it checks a "corridor" along the route ahead of the
     dog plus a safety zone around the body (a box with a separate distance
     for each side, or a circle): if anything is there it
     stops, waits until it stays clear for a few seconds, then resumes. It
     never goes around obstacles.
  5. Acts as a "gate" for /cmd_vel: the controller commands (cmd_vel_nav) reach
     the dog only if the way is clear, the sensors are fresh and the
     localization is good. Otherwise the dog receives zero velocity.
  6. Teach & repeat (routes recorded with timing, or written by hand):
     - speed: the speed recorded at each point is sent to the controller
       (nav2_msgs/SpeedLimit on /speed_limit), never above max_linear_speed;
     - stations: where you stopped, the dog is brought exactly there, then
       it waits and turns in place as recorded (same angle, direction and
       duration, angular speed never above max_angular_speed), then goes on.
       Waits are never interrupted by obstacles (the dog is standing still);
       a turn is not started / is paused while an obstacle is detected
       (route corridor or safety zone), like walking.

Note on clocks: the dog stamps scans, odometry and TF with the LiDAR clock
(use_lidar_clock: true), which is not synchronized with the laptop.
For this reason this node:
  - NEVER compares a dog timestamp with the laptop clock;
  - measures data "freshness" with the ARRIVAL time on the laptop;
  - sends Nav2 paths with a zero timestamp (= "use the latest TF").

Services (std_srvs/Trigger): ~/start  ~/pause  ~/resume  ~/stop
  (shortcuts in the container: demo_start, demo_pause, demo_resume, demo_stop)
State topic: ~/state (std_msgs/String)
"""

import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from go1_route_nav import route_utils as ru
from go1_route_nav import ros_utils as rosu


# State machine states
INIT = 'INIT'                  # waiting for AMCL and the controller to be active
LOCALIZING = 'LOCALIZING'      # initial pose sent, waiting for the map->base_link TF
READY = 'READY'                # ready, waiting for ~/start
FOLLOWING = 'FOLLOWING'        # walking the route
BLOCKED = 'BLOCKED'            # obstacle detected: stopped, waiting
WAITING = 'WAITING'            # stale sensors or uncertain localization: stopped
PAUSED = 'PAUSED'              # paused by hand
STATION = 'STATION'            # recorded stop: waiting / turning in place
DONE = 'DONE'                  # route completed

ACTIVE_STATES = (FOLLOWING, BLOCKED, WAITING, PAUSED, STATION)


class RouteFollower(Node):

    def __init__(self):
        super().__init__('route_follower')

        # ------------------------------------------------------------ params
        p = self.declare_parameter
        self.route_file = p('route_file', '').value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.path_resolution = p('path_resolution', 0.05).value
        self.smoothing_window = p('smoothing_window', 5).value
        self.pivot_angle_deg = p('pivot_angle_deg', 80.0).value
        self.laps = p('laps', 1).value
        self.autostart = p('autostart', False).value

        self.set_initial_pose = p('set_initial_pose', True).value
        self.initial_pose_std_xy = p('initial_pose_std_xy', 0.15).value
        self.initial_pose_std_yaw = p('initial_pose_std_yaw', 0.10).value
        self.max_start_offset = p('max_start_offset', 1.0).value

        self.chunk_length = p('chunk_length', 3.0).value
        self.resend_distance = p('resend_distance', 1.0).value
        self.progress_window = p('progress_window', 1.5).value
        self.controller_id = p('controller_id', 'FollowPath').value
        self.goal_checker_id = p('goal_checker_id', 'general_goal_checker').value
        self.retry_delay = p('retry_delay', 1.0).value

        self.stop_distance = p('stop_distance', 0.30).value
        self.front_offset = p('front_offset', 0.30).value
        self.reaction_margin = p('reaction_margin', 0.15).value
        # the reaction distance grows with the speed: speed * reaction_time
        self.reaction_time = p('reaction_time', 0.8).value
        self.corridor_half_width = p('corridor_half_width', 0.19).value
        self.resume_extra_distance = p('resume_extra_distance', 0.05).value
        self.min_obstacle_points = p('min_obstacle_points', 3).value
        self.block_confirm_scans = p('block_confirm_scans', 2).value
        self.clear_hold_time = p('clear_hold_time', 2.0).value
        # safety zone around the dog (all directions)
        self.safety_zone_enabled = p('safety_zone_enabled', True).value
        self.safety_zone_shape = str(p('safety_zone_shape', 'box').value).lower()
        self.safety_hysteresis = p('safety_hysteresis', 0.05).value
        # 'radial': circle around the body center
        self.safety_radius = p('safety_radius', 0.45).value
        self.safety_center_x = p('safety_center_x', -0.025).value
        # 'box': linear distance from each side of the body (front/rear/left/right)
        self.body_rear = p('body_rear', 0.35).value          # LiDAR -> rear end of the body
        self.body_half_width = p('body_half_width', 0.17).value
        self.safety_front = p('safety_front', 0.10).value
        self.safety_rear = p('safety_rear', 0.10).value
        self.safety_left = p('safety_left', 0.23).value
        self.safety_right = p('safety_right', 0.23).value
        # the LiDAR sees nothing closer than this: a zone edge inside it is blind
        self.lidar_min_range = p('lidar_min_range', 0.35).value
        if self.safety_zone_shape not in ('box', 'radial'):
            self.get_logger().warn(f"safety_zone_shape '{self.safety_zone_shape}' is not valid: using 'box'")
            self.safety_zone_shape = 'box'
        if self.safety_zone_enabled:
            if self.safety_zone_shape == 'box':
                x0, x1, y0, y1 = self.safety_box()
                edge = min(-x0, x1, -y0, y1)
            else:
                edge = self.safety_radius - abs(self.safety_center_x)
            if edge <= self.lidar_min_range:
                self.get_logger().warn(
                    f'Safety zone edge at {edge:.2f} m from the LiDAR, within its blind '
                    f'range ({self.lidar_min_range:.2f} m): that side cannot see obstacles')

        self.scan_timeout = p('scan_timeout', 0.5).value
        self.odom_timeout = p('odom_timeout', 0.5).value
        self.resume_hold_time = p('resume_hold_time', 1.0).value
        self.max_localization_std = p('max_localization_std', 0.5).value
        self.max_linear_speed = p('max_linear_speed', 0.30).value
        self.max_angular_speed = p('max_angular_speed', 0.80).value

        # teach & repeat
        self.use_recorded_speed = p('use_recorded_speed', True).value
        self.use_stations = p('use_stations', True).value
        self.min_profile_speed = p('min_profile_speed', 0.08).value
        self.speed_lookahead = p('speed_lookahead', 0.10).value
        self.disable_curvature_slowdown = p('disable_curvature_slowdown', True).value
        self.disable_approach_slowdown = p('disable_approach_slowdown', True).value
        # recorded routes: RPP turns in place only above this misalignment (0 = keep nav2_params)
        self.teach_rotate_min_angle = math.radians(p('teach_rotate_min_angle_deg', 0.0).value)
        self.odom_frame = p('odom_frame', 'odom').value
        self.turn_tolerance = math.radians(p('turn_tolerance_deg', 3.0).value)
        self.turn_min_speed = p('turn_min_speed', 0.15).value
        self.turn_default_speed = p('turn_default_speed', 0.5).value
        self.turn_gain = p('turn_gain', 3.0).value
        self.start_actions_radius = p('start_actions_radius', 0.30).value

        self.scan_topic = p('scan_topic', '/scan').value
        self.odom_topic = p('odom_topic', '/kiss/odometry').value
        self.cmd_in_topic = p('cmd_in_topic', 'cmd_vel_nav').value
        self.cmd_out_topic = p('cmd_out_topic', '/cmd_vel').value
        self.control_rate = p('control_rate', 20.0).value
        self.lifecycle_nodes = list(p('lifecycle_nodes', ['amcl', 'controller_server']).value)

        # ------------------------------------------------------------- route
        if not self.route_file:
            raise RuntimeError("Parameter 'route_file' is empty: set the route YAML file")
        data = ru.load_route(self.route_file)
        self.route_data = data
        self.route = ru.Route(
            data['waypoints'], data['closed'], self.path_resolution, self.smoothing_window,
            self.pivot_angle_deg,
            speeds=data['speeds'] if self.use_recorded_speed else None,
            stations=data['stations'] if self.use_stations else None,
            start_actions=data['start_actions'] if self.use_stations else None)
        if self.route.auto_closed:
            self.get_logger().info('The route ends where it starts: treating it as a loop')
        if self.laps == 0 and not self.route.closed:
            self.get_logger().warn('laps=0 (infinite) only applies to closed routes: using laps=1')
            self.laps = 1
        self.get_logger().info(
            f"Route '{self.route_file}': {'CLOSED' if self.route.closed else 'OPEN'}, "
            f"{self.route.lap_length:.1f} m, {self.route.N} points, laps={self.laps or 'infinite'}")
        for pv in self.route.pivots:
            x, y = self.route.pts[pv]
            self.get_logger().info(f'Pivot point (arrive, rotate in place, restart) '
                                   f'in ({x:.2f}, {y:.2f})')
        if self.route.speeds is not None:
            v = np.clip(self.route.speeds, self.min_profile_speed, self.max_linear_speed)
            capped = int((self.route.speeds > self.max_linear_speed).sum())
            self.get_logger().info(
                f'Recorded speed: from {v.min():.2f} to {v.max():.2f} m/s'
                + (f' ({capped} points capped to max_linear_speed={self.max_linear_speed:.2f})'
                   if capped else ''))
        if self.route.start_actions:
            self.get_logger().info(f'Start actions: {ru.describe_actions(self.route.start_actions)}')
        for k in sorted(self.route.stations):
            x, y = self.route.pts[k]
            acts = self.route.stations[k]
            self.get_logger().info(f'Station at ({x:.2f}, {y:.2f}): {ru.describe_actions(acts)}')

        # --------------------------------------------------------- internal state
        self.state = INIT
        self.state_reason = ''
        self.k = 0                    # absolute progress index on the route
        self.k_end = None             # absolute end index (None = endless)
        self.last_chunk_k = None      # index the last segment sent started from
        self.final_chunk_sent = False
        self.pivot_target = None      # index of the pivot point the segment ends at
        self.goal_seq = 0             # to ignore results of superseded goals
        self.goal_handle = None
        self.goal_pending = False
        self.retry_at = None
        self.zero_burst = 0
        self.last_cmd = (0.0, 0.0)    # last (v, w) sent to the dog
        self.start_check = False      # True = demo_start given, checking the way is clear

        self.last_scan_arrival = None
        self.last_odom_arrival = None
        self.loc_std = 0.0
        self.blocked_count = 0        # consecutive scans with an obstacle
        self.obstacle = False         # confirmed obstacle
        self.clear_since = None       # since when the way is clear (laptop time)
        self.ok_since = None          # since when the sensors are OK again
        self.lifecycle_ok = {n: False for n in self.lifecycle_nodes}
        self.lifecycle_futures = {}
        self.next_lifecycle_check = 0.0
        self.nomotion_calls_left = 0
        self.next_nomotion = 0.0
        self.next_loc_wait_nomotion = 0.0
        self.next_wait_log = 0.0
        self.station = None           # station being replayed (see begin_station)
        self.last_tick = None
        self.last_speed_limit = None
        self.last_speed_limit_time = 0.0
        self.rpp_param_future = None
        self.rpp_param_done = not (self.route.speeds is not None and (
            self.disable_curvature_slowdown or self.disable_approach_slowdown
            or self.teach_rotate_min_angle > 0.0))

        # --------------------------------------------------------------- ROS
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(Twist, self.cmd_out_topic, 10)
        self.pub_state = self.create_publisher(String, '~/state', latched)
        self.pub_route = self.create_publisher(Path, '~/route', latched)
        self.pub_corridor = self.create_publisher(Marker, '~/corridor', 10)
        self.pub_obstacles = self.create_publisher(Marker, '~/obstacles', 10)
        self.pub_safety = self.create_publisher(Marker, '~/safety_zone', 10)
        self.pub_stations = self.create_publisher(Marker, '~/stations', latched)
        self.pub_speed_limit = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.pub_initial_pose = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self.create_subscription(LaserScan, self.scan_topic, self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, self.cmd_in_topic, self.on_cmd_nav, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl_pose, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)

        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.nomotion_client = self.create_client(Empty, '/request_nomotion_update')
        self.lifecycle_clients = {
            n: self.create_client(GetState, f'/{n}/get_state') for n in self.lifecycle_nodes}
        self.param_client = self.create_client(SetParameters, '/controller_server/set_parameters')

        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/pause', self.srv_pause)
        self.create_service(Trigger, '~/resume', self.srv_resume)
        self.create_service(Trigger, '~/stop', self.srv_stop)

        self.publish_route()
        self.set_state(INIT, 'waiting for AMCL and controller_server to be active')
        self.create_timer(1.0 / self.control_rate, self.tick)

    # =================================================================== utils
    def now_s(self):
        """LAPTOP time in seconds (never compared with the dog timestamps)."""
        return time.monotonic()

    def set_state(self, state, reason=''):
        if state != self.state or reason != self.state_reason:
            text = f'[{state}] {reason}' if reason else f'[{state}]'
            # NOTE: in rclpy each log call site must keep a fixed severity
            if state in (BLOCKED, WAITING):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        self.state = state
        self.state_reason = reason
        self.pub_state.publish(String(data=f'{state}: {reason}' if reason else state))

    def robot_pose(self):
        """Dog pose in the map (x, y, yaw) from the latest TF."""
        t = rosu.lookup_2d(self.tf_buffer, self.map_frame, self.base_frame)
        return None if t is None else t[:3]

    def odom_yaw(self):
        """Dog yaw in the odom frame (smooth, no AMCL jumps): used for turns."""
        t = rosu.lookup_2d(self.tf_buffer, self.odom_frame, self.base_frame)
        return None if t is None else t[2]

    def scan_to_base(self, frame_id):
        """Static transform base_link <- scan frame (x, y, yaw)."""
        if frame_id == self.base_frame:
            return (0.0, 0.0, 0.0)
        t = rosu.lookup_2d(self.tf_buffer, self.base_frame, frame_id)
        return None if t is None else t[:3]

    def sensors_fresh(self):
        """(ok, kind, reason): kind is None, 'scan', 'odom' or 'loc'."""
        now = self.now_s()
        if self.last_scan_arrival is None or now - self.last_scan_arrival > self.scan_timeout:
            return False, 'scan', 'no recent /scan received (Wi-Fi or zenoh?)'
        if self.last_odom_arrival is None or now - self.last_odom_arrival > self.odom_timeout:
            return False, 'odom', f'no recent odometry on {self.odom_topic}'
        if self.max_localization_std > 0.0 and self.loc_std > self.max_localization_std:
            return False, 'loc', (f'uncertain localization (std dev {self.loc_std:.2f} m): '
                                  'if needed, correct it with "2D Pose Estimate" in RViz')
        return True, None, ''

    def send_zero(self, times=5):
        self.zero_burst = max(self.zero_burst, times)

    # ============================================================ callbacks
    def on_odom(self, _msg):
        self.last_odom_arrival = self.now_s()

    def on_amcl_pose(self, msg):
        c = msg.pose.covariance
        self.loc_std = math.sqrt(max(c[0], c[7], 0.0))

    def on_cmd_nav(self, msg):
        """Gate: forward the controller commands to the dog only if everything is OK."""
        if self.state != FOLLOWING or self.obstacle:
            return
        if not self.sensors_fresh()[0]:
            return
        out = Twist()
        out.linear.x = float(np.clip(msg.linear.x, -self.max_linear_speed, self.max_linear_speed))
        out.linear.y = 0.0
        out.angular.z = float(np.clip(msg.angular.z, -self.max_angular_speed,
                                      self.max_angular_speed))
        self.pub_cmd.publish(out)
        self.last_cmd = (out.linear.x, out.angular.z)

    def on_map(self, msg):
        """Warn if the route runs too close to static obstacles in the map:
        the dog would always stop there."""
        try:
            grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
            origin = (msg.info.origin.position.x, msg.info.origin.position.y)
            limit = self.check_width()
            clearance = ru.route_clearance(self.route.pts, grid, msg.info.resolution,
                                           origin, limit + 0.1)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Route/map check failed: {e}')
            return
        tight = clearance < limit
        stretches = ru.contiguous_stretches(tight)
        if not stretches:
            self.get_logger().info(
                f'Route/map check OK: no wall within {limit:.2f} m of the route')
            return
        for a, b in stretches:
            pa, pb = self.route.pts[a], self.route.pts[b]
            self.get_logger().warn(
                f'WARNING: the route passes {clearance[a:b + 1].min():.2f} m from a map obstacle '
                f'between ({pa[0]:.2f}, {pa[1]:.2f}) and ({pb[0]:.2f}, {pb[1]:.2f}). '
                'The dog would stop there: move the route away or reduce '
                'corridor_half_width / the safety zone (safety_*).')

    def check_width(self):
        """Lateral distance from the route within which a wall would stop the dog."""
        w = self.corridor_half_width
        if self.safety_zone_enabled:
            if self.safety_zone_shape == 'box':
                w = max(w, self.body_half_width + max(self.safety_left, self.safety_right))
            else:
                w = max(w, self.safety_radius - abs(self.safety_center_x))
        return w

    def safety_box(self, extra=0.0):
        """Safety box in the robot frame: (x_min, x_max, y_min, y_max)."""
        return (-(self.body_rear + self.safety_rear + extra),
                self.front_offset + self.safety_front + extra,
                -(self.body_half_width + self.safety_right + extra),
                self.body_half_width + self.safety_left + extra)

    def sweep_radius(self):
        """Circle swept by the body turning in place around the LiDAR, plus the
        smallest safety distance."""
        body = max(math.hypot(self.front_offset, self.body_half_width),
                   math.hypot(self.body_rear, self.body_half_width))
        if self.safety_zone_shape == 'box':
            return body + min(self.safety_front, self.safety_rear,
                              self.safety_left, self.safety_right)
        return self.safety_radius + abs(self.safety_center_x)

    def safety_outline(self):
        """Outline of the safety zone in the robot frame (for RViz)."""
        if self.safety_zone_shape == 'box':
            x0, x1, y0, y1 = self.safety_box()
            return np.array([[x1, y1], [x1, y0], [x0, y0], [x0, y1], [x1, y1]])
        a = np.linspace(0.0, 2.0 * math.pi, 49)
        return np.stack([self.safety_center_x + self.safety_radius * np.cos(a),
                         self.safety_radius * np.sin(a)], axis=1)

    def on_scan(self, msg):
        self.last_scan_arrival = self.now_s()
        if self.state not in ACTIVE_STATES:
            return
        pose = self.robot_pose()
        sensor = self.scan_to_base(msg.header.frame_id)
        if pose is None or sensor is None:
            return

        # Scan points in the map frame
        pts = ru.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                msg.range_min, msg.range_max)
        pts_base = ru.transform_points(pts, *sensor)      # robot frame
        pts = ru.transform_points(pts_base, *pose)          # map frame

        # Obstacle = a point ON the route ahead of the dog (inside the
        # corridor) and closer than stop_distance to the nose, as the crow
        # flies. The straight-line distance also works right after a turn,
        # where the distance measured along the route would be longer.
        # While stopped the distance is slightly extended (hysteresis) to
        # avoid stopping and starting over and over.
        # the faster the dog goes, the earlier it must react (Wi-Fi, braking)
        margin = max(self.reaction_margin, self.reaction_time * abs(self.last_cmd[0]))
        radius = self.front_offset + self.stop_distance + margin
        if self.obstacle:
            radius += self.resume_extra_distance
        k1 = self.k + self.route.points_for_distance(2.0 * radius)
        if self.k_end is not None:
            k1 = min(k1, self.k_end)
        poly, _ = self.route.points_between(self.k, max(k1, self.k + 1))
        robot_xy = np.array(pose[:2])
        near = np.linalg.norm(pts - robot_xy, axis=1) < radius
        on_corridor = near & ru.corridor_mask(pts, poly, self.corridor_half_width)
        # for RViz, only show the part of the corridor within the radius
        inside = np.linalg.norm(poly - robot_xy, axis=1) < radius
        cut = int(np.argmin(inside)) if not inside.all() else len(poly)
        poly = poly[:max(cut, 2)]
        # Safety zone around the body, in ALL directions (sides, rear, also
        # while turning in place): a box with a separate distance for each side,
        # or a circle around the body center. Checked in the robot frame.
        in_zone = np.zeros(len(pts), dtype=bool)
        if self.safety_zone_enabled:
            extra = self.safety_hysteresis if self.obstacle else 0.0
            if self.safety_zone_shape == 'box':
                in_zone = ru.box_mask(pts_base, *self.safety_box(extra))
            else:
                d = np.linalg.norm(pts_base - np.array([self.safety_center_x, 0.0]), axis=1)
                in_zone = d < self.safety_radius + extra
            # Turning in place, the ends of the body sweep a circle around the
            # LiDAR wider than the box sides: check that circle as well.
            v, w = self.last_cmd
            if abs(v) < 0.02 and abs(w) > 0.05:
                in_zone |= np.linalg.norm(pts_base, axis=1) < self.sweep_radius() + extra
        # Zones overlap near the nose: each point is counted once, in the
        # union, so the same hit never triggers two zones.
        on_route_only = on_corridor & ~in_zone
        n_route, n_zone = int(on_route_only.sum()), int(in_zone.sum())
        detected = n_route + n_zone >= self.min_obstacle_points
        on_route = n_route >= n_zone
        now = self.now_s()
        if detected:
            self.blocked_count += 1
            self.clear_since = None
            if not self.obstacle and self.blocked_count >= self.block_confirm_scans:
                self.obstacle = True
                if self.state == FOLLOWING or (self.state == STATION and self.station_turning()):
                    where = 'on the route' if on_route else 'near the dog (safety zone)'
                    self.enter_stop(BLOCKED, f'obstacle {where}: stopped, waiting for it to clear')
        else:
            self.blocked_count = 0
            if self.obstacle or self.start_check:
                if self.clear_since is None:
                    self.clear_since = now
                elif now - self.clear_since >= self.clear_hold_time:
                    self.obstacle = False
                    self.start_check = False
                    self.clear_since = None
                    if self.state == BLOCKED:
                        self.get_logger().info('Clear again: resuming')
                        self.resume_following()

        self.publish_corridor(poly, pts[on_route_only | in_zone])
        self.publish_safety(pose if self.safety_zone_enabled else None)

    # ============================================================== services
    def srv_start(self, _req, res):
        if self.state in ACTIVE_STATES:
            res.success = False
            res.message = f'Already running (state {self.state}). Use demo_stop first.'
            return res
        if self.state in (INIT, LOCALIZING):
            res.success = False
            res.message = f'Not ready yet (state {self.state}: {self.state_reason})'
            return res
        ok, msg = self.start_route()
        res.success = ok
        res.message = msg
        return res

    def srv_pause(self, _req, res):
        if self.state not in (FOLLOWING, BLOCKED, WAITING, STATION):
            res.success = False
            res.message = f'Nothing to pause (state {self.state})'
            return res
        self.enter_stop(PAUSED, 'pause requested (resume with: demo_resume)')
        res.success = True
        res.message = 'Paused'
        return res

    def srv_resume(self, _req, res):
        if self.state != PAUSED:
            res.success = False
            res.message = f'Not paused (state {self.state})'
            return res
        self.resume_following()
        res.success = True
        res.message = 'Resumed'
        return res

    def srv_stop(self, _req, res):
        if self.state not in ACTIVE_STATES and self.state != DONE:
            res.success = False
            res.message = f'Nothing to stop (state {self.state})'
            return res
        self.cancel_goal()
        self.send_zero()
        self.obstacle = False
        self.start_check = False
        self.station = None
        self.publish_speed_limit(None)
        self.set_state(READY, 'mission stopped manually. demo_start to restart '
                       'from the nearest route point')
        res.success = True
        res.message = 'Stopped'
        return res

    # ============================================================ route logic
    def start_route(self):
        pose = self.robot_pose()
        if pose is None:
            return False, 'Dog pose in the map not available (localization?)'
        k0, dist = self.route.closest_global(pose[:2], pose[2])
        if dist > self.max_start_offset:
            return False, (f'The dog is {dist:.2f} m from the route (max '
                           f'{self.max_start_offset:.2f} m): move it closer to the start')
        # on the start point of the route (as placed for the demo)?
        r0 = self.route.points_for_distance(self.start_actions_radius)
        at_start = k0 <= r0 or (self.route.closed and self.route.N - k0 <= r0)
        if at_start and self.route.closed:
            k0 = 0      # on a loop: start exactly at 0, not "arrive" there first
        if self.route.closed:
            self.k_end = None if self.laps == 0 else k0 + self.laps * self.route.N
        else:
            self.k_end = self.route.N - 1
            if self.k_end - k0 < self.route.points_for_distance(0.3):
                return False, 'The dog is already at the end of the route'
        self.k = k0
        self.station = None
        if at_start and self.route.start_actions:
            self.station = self.new_station(self.route.start_actions, 'chunk',
                                            'start actions')
        self.get_logger().info(f'Starting from route point {k0} (distance {dist:.2f} m)')
        # Never move before having SEEN that the way is clear: until now the
        # scans were not checked. Wait (normal zones, no hysteresis): on_scan
        # lets the dog go once nothing is detected for clear_hold_time.
        self.obstacle = False
        self.start_check = True
        self.blocked_count = 0
        self.clear_since = None
        self.send_zero()
        self.set_state(BLOCKED, 'checking that the area around the dog and the route are clear...')
        return True, 'Starting in a few seconds (obstacle check)'

    def resume_following(self):
        self.ok_since = None
        if self.start_check:
            # the start check (way clear before moving) is not finished yet:
            # on_scan resumes once it passes
            self.set_state(BLOCKED, 'checking that the area around the dog and the route are clear...')
            return
        if self.station is not None:
            if self.obstacle and self.station_turning():
                self.set_state(BLOCKED, 'obstacle still present: waiting for it to clear')
                return
            self.station['last'] = None
            self.set_state(STATION, self.station['label'])
            return
        if self.obstacle:
            self.set_state(BLOCKED, 'obstacle still on the route: waiting for it to clear')
            return
        self.set_state(FOLLOWING, 'following the route')
        self.send_chunk()

    def enter_stop(self, state, reason):
        self.cancel_goal()
        self.send_zero()
        self.ok_since = None
        self.set_state(state, reason)

    def update_progress(self, pose):
        # progress cannot go past the next stop point until the dog has
        # actually reached it (see on_result)
        limits = [v for v in (self.k_end, self.route.next_stop(self.k)) if v is not None]
        k_max = min(limits) if limits else None
        k_new, _ = self.route.closest_forward(pose[:2], self.k, self.progress_window, k_max)
        self.k = max(self.k, k_new)

    def send_chunk(self):
        """Send the controller the route segment from the current position to
        chunk_length meters ahead (or up to the end)."""
        if not self.follow_client.server_is_ready():
            self.get_logger().warn('follow_path server not ready, retrying')
            self.retry_at = self.now_s() + self.retry_delay
            return
        k0 = self.k
        k1 = k0 + self.route.points_for_distance(self.chunk_length)
        pivot = self.route.next_stop(k0)
        final = self.k_end is not None and k1 >= self.k_end
        if final:
            k1 = self.k_end
        # a segment ALWAYS ends at a stop point (pivot or station): the
        # controller brings the dog there precisely, then either the next
        # segment makes it turn in place (pivot) or the station is replayed
        at_pivot = pivot is not None and pivot <= k1 and not (
            self.k_end is not None and pivot >= self.k_end)
        if at_pivot:
            k1 = pivot
            final = False
        if k1 <= k0:
            k1 = k0 + 1
        pts, ks = self.route.points_between(k0, k1)

        path = rosu.make_path(self.map_frame, pts, self.route.yaws[ks])  # stamp 0: latest TF

        if self.route.speeds is not None:
            self.publish_speed_limit(self.profile_speed(), force=True)

        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id

        self.goal_seq += 1
        seq = self.goal_seq
        self.goal_pending = True
        self.retry_at = None
        self.last_chunk_k = k0
        self.final_chunk_sent = final
        self.pivot_target = k1 if at_pivot else None
        fut = self.follow_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, s=seq: self.on_goal_response(f, s))

    def on_goal_response(self, future, seq):
        if seq != self.goal_seq:
            return
        self.goal_pending = False
        try:
            handle = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Sending the segment failed: {e}')
            self.retry_at = self.now_s() + self.retry_delay
            return
        if not handle.accepted:
            self.get_logger().warn('The controller rejected the segment, retrying')
            self.retry_at = self.now_s() + self.retry_delay
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, s=seq: self.on_result(f, s))

    def on_result(self, future, seq):
        if seq != self.goal_seq:
            return  # goal replaced by a newer segment: expected
        self.goal_handle = None
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_ABORTED
        if self.state != FOLLOWING:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.final_chunk_sent:
                self.send_zero()
                acts = self.route.station_at(self.k_end)
                if acts:
                    self.k = max(self.k, self.k_end)
                    self.begin_station(acts, 'done', 'final station')
                else:
                    self.finish()
            elif self.pivot_target is not None:
                # stop point reached: recorded station, or a pivot (in-place
                # turn done by the controller with the next segment)
                self.k = max(self.k, self.pivot_target)
                self.pivot_target = None
                acts = self.route.station_at(self.k)
                if acts:
                    self.send_zero()
                    self.begin_station(acts, 'chunk', 'recorded station')
                else:
                    self.send_chunk()
            else:
                self.send_chunk()
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn(
                f'The controller aborted the segment: retrying in {self.retry_delay:.1f} s '
                '(check the controller_server logs)')
            self.retry_at = self.now_s() + self.retry_delay

    def finish(self):
        self.send_zero()
        self.station = None
        self.publish_speed_limit(None)
        self.set_state(DONE, 'route completed! (demo_start to run it again)')

    # ======================================================== teach & repeat
    def profile_speed(self):
        """Recorded speed for the stretch just ahead of the dog (None = the
        route has no speed profile: the controller uses its own speed)."""
        v = self.route.speed_ahead(self.k, self.speed_lookahead)
        if v is None:
            return None
        return float(np.clip(v, self.min_profile_speed, self.max_linear_speed))

    def publish_speed_limit(self, v, force=False):
        """Send the speed to the controller (absolute value; 0 = its default)."""
        now = self.now_s()
        if v is None:
            if self.last_speed_limit is None and not force:
                return
            msg = SpeedLimit()
            msg.percentage = False
            msg.speed_limit = 0.0          # nav2: 0 = no limit, back to desired_linear_vel
            self.pub_speed_limit.publish(msg)
            self.last_speed_limit = None
            return
        if (not force and self.last_speed_limit is not None
                and abs(v - self.last_speed_limit) < 0.005
                and now - self.last_speed_limit_time < 1.0):
            return
        msg = SpeedLimit()
        msg.header.frame_id = self.map_frame
        msg.percentage = False
        msg.speed_limit = float(v)
        self.pub_speed_limit.publish(msg)
        self.last_speed_limit = v
        self.last_speed_limit_time = now

    def request_rpp_param(self):
        """With a recorded speed profile RPP must not slow down on its own:
        the recorded speed already slows down in the curves and before the
        stops. Turns off its curvature slowdown and its slowdown at the end of
        each segment (min_approach_linear_velocity = max speed: that parameter
        can be changed at runtime in Humble, approach_velocity_scaling_dist
        cannot). Also raises the misalignment above which RPP turns in place,
        so that tight recorded curves are walked, not split in small turns."""
        if self.rpp_param_future is not None:
            if self.rpp_param_future.done():
                ok = False
                try:
                    ok = all(r.successful for r in self.rpp_param_future.result().results)
                except Exception:  # noqa: BLE001
                    pass
                if ok:
                    self.get_logger().info('RPP automatic slow-downs disabled: '
                                           'using the recorded speed')
                else:
                    self.get_logger().warn('Could not disable RPP slow-downs: '
                                           'curves and arrivals at stations may be slower')
                self.rpp_param_done = True
            return
        if not self.param_client.service_is_ready():
            return
        req = SetParameters.Request()
        if self.disable_curvature_slowdown:
            req.parameters.append(Parameter(
                name=f'{self.controller_id}.use_regulated_linear_velocity_scaling',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False)))
        if self.disable_approach_slowdown:
            req.parameters.append(Parameter(
                name=f'{self.controller_id}.min_approach_linear_velocity',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                     double_value=float(self.max_linear_speed))))
        if self.teach_rotate_min_angle > 0.0:
            # tight recorded curves (e.g. a U with 0.6 m radius) put the
            # lookahead point ~25 deg off the heading: with the default 20 deg
            # RPP would keep stopping to turn in place in the middle of the curve
            req.parameters.append(Parameter(
                name=f'{self.controller_id}.rotate_to_heading_min_angle',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                     double_value=float(self.teach_rotate_min_angle))))
        self.rpp_param_future = self.param_client.call_async(req)

    @staticmethod
    def new_station(acts, then, label):
        return {'acts': list(acts), 'i': 0, 'elapsed': 0.0, 'progress': 0.0,
                'prev_yaw': None, 'then': then, 'label': label, 'last': None}

    def begin_station(self, acts, then, label):
        """Stop and replay a list of actions; then = 'chunk' (go on) or 'done'."""
        self.station = self.new_station(acts, then, label)
        self.send_zero()
        self.get_logger().info(f'{label}: {ru.describe_actions(acts)}')
        self.set_state(STATION, label)

    def station_turning(self):
        st = self.station
        return st is not None and st['i'] < len(st['acts']) and st['acts'][st['i']][0] == 'turn'

    def next_action(self):
        st = self.station
        st['i'] += 1
        st['elapsed'] = 0.0
        st['progress'] = 0.0
        st['prev_yaw'] = None

    def station_tick(self, now):
        st = self.station
        dt = 0.0 if st['last'] is None else min(now - st['last'], 0.2)
        st['last'] = now
        acts = st['acts']
        while st['i'] < len(acts):
            a = acts[st['i']]
            if a[0] == 'wait':
                st['elapsed'] += dt
                dt = 0.0
                if st['elapsed'] + 1e-6 >= a[1]:
                    self.next_action()
                    continue
                return
            # in-place turn, closed loop on the odometry yaw
            yaw = self.odom_yaw()
            if yaw is None:
                return
            if st['prev_yaw'] is None:
                st['prev_yaw'] = yaw
            st['progress'] += ru.wrap_angle(yaw - st['prev_yaw'])
            st['prev_yaw'] = yaw
            err = a[1] - st['progress']
            if abs(err) <= self.turn_tolerance:
                self.send_zero(3)
                self.next_action()
                continue
            w_nom = abs(a[1]) / a[2] if a[2] > 0.05 else self.turn_default_speed
            w = min(w_nom, self.turn_gain * abs(err))
            w = min(max(w, self.turn_min_speed), self.max_angular_speed)
            self.zero_burst = 0
            cmd = Twist()
            cmd.angular.z = math.copysign(w, err)
            self.pub_cmd.publish(cmd)
            self.last_cmd = (0.0, cmd.angular.z)
            return
        # all actions done
        then = st['then']
        self.station = None
        self.send_zero()
        if then == 'done':
            self.finish()
        else:
            self.resume_following()

    def cancel_goal(self):
        self.goal_seq += 1  # invalidate callbacks of in-flight goals
        self.goal_pending = False
        self.retry_at = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # =============================================================== startup
    def check_lifecycle(self):
        """Ask the Nav2 nodes (via GetState) whether they are active."""
        now = self.now_s()
        for name, fut in list(self.lifecycle_futures.items()):
            if fut.done():
                try:
                    self.lifecycle_ok[name] = fut.result().current_state.id == 3  # ACTIVE
                except Exception:  # noqa: BLE001
                    self.lifecycle_ok[name] = False
                del self.lifecycle_futures[name]
        if now >= self.next_lifecycle_check:
            self.next_lifecycle_check = now + 1.0
            for name, cli in self.lifecycle_clients.items():
                if not self.lifecycle_ok[name] and name not in self.lifecycle_futures \
                        and cli.service_is_ready():
                    self.lifecycle_futures[name] = cli.call_async(GetState.Request())
        return all(self.lifecycle_ok.values())

    def publish_initial_pose(self):
        x, y, yaw = self.route_data['start_pose']
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qx, qy, qz, qw = ru.yaw_to_quaternion(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = cov[7] = self.initial_pose_std_xy ** 2
        cov[35] = self.initial_pose_std_yaw ** 2
        msg.pose.covariance = cov
        self.pub_initial_pose.publish(msg)
        self.loc_std = self.initial_pose_std_xy
        self.get_logger().info(
            f'Initial pose sent to AMCL: x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} deg '
            '(the dog must be at the route start point!)')

    def request_nomotion(self):
        if self.nomotion_client.service_is_ready():
            self.nomotion_client.call_async(Empty.Request())

    # ================================================================== loop
    def tick(self):
        now = self.now_s()

        # zero velocity after a stop
        if self.zero_burst > 0:
            self.pub_cmd.publish(Twist())
            self.last_cmd = (0.0, 0.0)
            self.zero_burst -= 1

        if self.state == INIT:
            if self.check_lifecycle():
                if self.set_initial_pose:
                    self.publish_initial_pose()
                    self.nomotion_calls_left = 5
                    self.next_nomotion = now + 0.5
                self.set_state(LOCALIZING, 'waiting for the dog pose in the map (TF map->base_link)')
            return

        if self.state == LOCALIZING:
            if self.nomotion_calls_left > 0 and now >= self.next_nomotion:
                self.request_nomotion()  # AMCL refines the pose while standing still
                self.nomotion_calls_left -= 1
                self.next_nomotion = now + 0.5
            have_pose = self.robot_pose() is not None
            if have_pose and self.nomotion_calls_left == 0:
                self.set_state(READY, 'ready. Check in RViz that the scan matches the '
                               'map, then in another terminal: demo_start')
                if self.autostart:
                    ok, msg = self.start_route()
                    if not ok:
                        self.get_logger().error(f'Autostart failed: {msg}')
            elif now >= self.next_wait_log:
                self.next_wait_log = now + 5.0
                if not have_pose:
                    self.get_logger().info(
                        'No TF map->base_link: are /scan and /tf arriving from the dog? '
                        'If needed, set the pose with "2D Pose Estimate" in RViz')
            return

        if not self.rpp_param_done:
            self.request_rpp_param()

        if self.state not in ACTIVE_STATES:
            return

        pose = self.robot_pose()
        fresh, why_kind, why = self.sensors_fresh()
        if pose is None:
            fresh, why_kind, why = False, 'tf', 'TF map->base_link not available'

        if self.state == FOLLOWING:
            if not fresh:
                self.enter_stop(WAITING, why)
                return
            if self.obstacle:
                self.enter_stop(BLOCKED, 'obstacle on the route: stopped, waiting for it to clear')
                return
            self.update_progress(pose)
            self.publish_speed_limit(self.profile_speed())
            if self.retry_at is not None and now >= self.retry_at:
                self.send_chunk()
            elif (not self.final_chunk_sent and self.pivot_target is None
                  and not self.goal_pending and self.last_chunk_k is not None
                  and self.k - self.last_chunk_k >= self.route.points_for_distance(self.resend_distance)):
                self.send_chunk()  # sliding window: the controller never slows down at a segment end
            return

        if self.state == WAITING:
            blocked = self.start_check or (
                self.obstacle and (self.station is None or self.station_turning()))
            if fresh and not blocked:
                if self.ok_since is None:
                    self.ok_since = now
                elif now - self.ok_since >= self.resume_hold_time:
                    self.get_logger().info('Sensors and localization OK again: resuming')
                    self.resume_following()
            else:
                self.ok_since = None
                if not fresh and why != self.state_reason:
                    self.set_state(WAITING, why)   # publishes the new reason too
                # if localization is uncertain, make AMCL update while standing still
                if why_kind == 'loc' and now >= self.next_loc_wait_nomotion:
                    self.next_loc_wait_nomotion = now + 1.0
                    self.request_nomotion()
            return

        if self.state == STATION:
            if not fresh:
                self.enter_stop(WAITING, why)
                return
            if self.obstacle and self.station_turning():
                self.enter_stop(BLOCKED, 'obstacle detected: not rotating until it clears')
                return
            self.station_tick(now)
            return

        if self.state == BLOCKED:
            if not fresh:
                # without scans there is no way to know whether the obstacle is gone
                self.enter_stop(WAITING, why)
            return

    # ========================================================== visualization
    def publish_route(self):
        pts = self.route.pts
        if self.route.closed:
            pts = np.vstack([pts, pts[:1]])
        self.pub_route.publish(rosu.make_path(self.map_frame, pts))

        m = rosu.make_marker(self.map_frame, 'stations', Marker.SPHERE_LIST,
                             ColorRGBA(r=0.2, g=0.4, b=1.0, a=0.9), (0.15, 0.15, 0.15))
        ks = sorted(self.route.stations)
        if not ks:
            m.action = Marker.DELETE
        else:
            m.points = [Point(x=float(self.route.pts[k][0]), y=float(self.route.pts[k][1]),
                              z=0.05) for k in ks]
        self.pub_stations.publish(m)

    def publish_corridor(self, poly, hits):
        color = (ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.35) if self.obstacle
                 else ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.25))
        m = rosu.make_marker(self.map_frame, 'corridor', Marker.LINE_STRIP, color,
                             (2.0 * self.corridor_half_width, 0.0, 0.0))
        m.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in poly]
        self.pub_corridor.publish(m)

        o = rosu.make_marker(self.map_frame, 'obstacles', Marker.POINTS,
                             ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0), (0.06, 0.06, 0.0))
        o.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in hits]
        self.pub_obstacles.publish(o)

    def publish_safety(self, pose):
        color = (ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.9) if self.obstacle
                 else ColorRGBA(r=1.0, g=0.8, b=0.0, a=0.8))
        m = rosu.make_marker(self.map_frame, 'safety_zone', Marker.LINE_STRIP, color,
                             (0.03, 0.0, 0.0))
        if pose is None:
            m.action = Marker.DELETE
            self.pub_safety.publish(m)
            return
        outline = ru.transform_points(self.safety_outline(), *pose)
        m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in outline]
        self.pub_safety.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RouteFollower()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            # on Ctrl+C send zero velocity to the dog
            try:
                for _ in range(3):
                    node.pub_cmd.publish(Twist())
                    time.sleep(0.05)
            except Exception:  # noqa: BLE001
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
