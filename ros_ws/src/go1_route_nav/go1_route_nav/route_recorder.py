"""route_recorder: records a route for the Go1 to walk.

Two modes (`source` parameter):
  - 'tf'     (default): you drive the dog along the track (teleop / remote) and
              the node stores a point every `min_spacing` meters, reading the
              dog pose in the map (TF map -> base_link provided by AMCL).
  - 'clicks': you click the points in RViz with the "Publish Point" tool
              (topic /clicked_point), without moving the dog.

Services (std_srvs/Trigger):
  ~/start  start (or restart from scratch) the recording
  ~/save   stop and save the YAML file (output_file)
  ~/undo   remove the last point (useful in 'clicks' mode)
  (shortcuts in the container: route_start, route_save, route_undo)

The starting point is saved as `start_pose`: for the demo the dog must be put
back there (mark it on the floor with tape!).

"Teach & repeat" ('tf' mode, record_timing: true): besides the points the
recorder also stores HOW you drove the dog, so the demo can replay it:
  - the walking speed at every point (from the odometry, odom -> base_link);
  - "stations": where the dog stood still, for how long, and the turns in
    place it made there (angle, direction and duration).
Speed and standing still are measured on the dog's rotation center
(rotation_center_x), so a turn in place is not mistaken for walking.
Times come from the dog's own timestamps (LiDAR clock): they are only
compared with each other, never with the laptop clock.
Waiting before the first move and after the last one is not stored (that is
just you starting and stopping the recording); turns there are kept.
"""

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from go1_route_nav import route_utils as ru
from go1_route_nav import ros_utils as rosu


class RouteRecorder(Node):

    def __init__(self):
        super().__init__('route_recorder')
        p = self.declare_parameter
        self.output_file = p('output_file', '/home/admin/routes/route.yaml').value
        self.source = p('source', 'tf').value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.min_spacing = p('min_spacing', 0.10).value
        self.sample_rate = p('sample_rate', 20.0).value
        self.closed_mode = str(p('closed', 'auto').value).lower()
        self.closed_threshold = p('closed_threshold', 0.6).value
        self.autostart = p('autostart', False).value
        # teach & repeat
        self.record_timing = p('record_timing', True).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.rotation_center_x = p('rotation_center_x', -0.05).value
        self.stop_speed = p('stop_speed', 0.04).value
        self.move_speed = p('move_speed', 0.07).value
        self.still_window = p('still_window', 1.0).value
        self.speed_window = p('speed_window', 0.5).value
        self.min_station_time = p('min_station_time', 0.8).value
        self.turn_rate = p('turn_rate', 0.10).value
        self.min_turn_deg = p('min_turn_deg', 5.0).value

        self.recording = False
        self.saved = True
        self.points = []
        self.speeds = []
        self.stations = []          # (waypoint index, actions)
        self.start_actions = []
        self.start_pose = None
        self.reset_timing()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_preview = self.create_publisher(Path, '~/route_preview', latched)

        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/save', self.srv_save)
        self.create_service(Trigger, '~/undo', self.srv_undo)

        if self.source == 'clicks':
            self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
            how = 'click the points in RViz with "Publish Point"'
        else:
            self.source = 'tf'
            self.create_timer(1.0 / self.sample_rate, self.on_timer)
            how = ('drive the dog along the path (teleop): speeds, stations and in-place '
                   'rotations are recorded and replayed in the demo')

        self.get_logger().info(
            f'Recorder ready (mode {self.source}). File: {self.output_file}\n'
            '  1) localize the dog (2D Pose Estimate in RViz, scan aligned with the map)\n'
            '  2) start:   ros2 service call /route_recorder/start std_srvs/srv/Trigger\n'
            f'  3) {how}\n'
            '  4) save:    ros2 service call /route_recorder/save std_srvs/srv/Trigger')
        if self.autostart:
            self.start()

    # ---------------------------------------------------------------- helpers
    def robot_pose(self):
        t = rosu.lookup_2d(self.tf_buffer, self.map_frame, self.base_frame)
        return None if t is None else t[:3]

    def reset_timing(self):
        self.hist = deque()         # odom samples (t_dog, x, y, yaw_unwrapped)
        self.last_stamp = None
        self.still = True           # the dog stands still when recording starts
        self.station = None         # station being recorded: {'wp', 't', 'yaw'}
        self.station_open(None)

    def station_open(self, wp_index):
        self.station = {'wp': wp_index, 't': [], 'yaw': []}

    def odom_sample(self):
        """Latest odom -> base_link sample with the DOG timestamp, appended to
        the history only when it is new. Returns False if not available."""
        t = rosu.lookup_2d(self.tf_buffer, self.odom_frame, self.base_frame)
        if t is None:
            return False
        x, y, yaw, stamp = t
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return True
        if self.last_stamp is not None and stamp - self.last_stamp > 2.0:
            self.hist.clear()        # data gap (Wi-Fi): restart the windows
        self.last_stamp = stamp
        if self.hist:
            yaw = self.hist[-1][3] + ru.wrap_angle(yaw - self.hist[-1][3])
        self.hist.append((stamp, x, y, yaw))
        while self.hist and stamp - self.hist[0][0] > 3.0:
            self.hist.popleft()
        return True

    def window_speed(self, window, center):
        """Mean speed [m/s] over the last `window` seconds of the base_link
        (center=False) or of the rotation center (center=True). None if the
        history is too short."""
        if len(self.hist) < 2:
            return None
        t1 = self.hist[-1][0]
        old = [h for h in self.hist if h[0] >= t1 - window]
        a, b = old[0], self.hist[-1]
        dt = b[0] - a[0]
        if dt < 0.7 * window:
            return None

        def pos(h):
            if not center:
                return np.array([h[1], h[2]])
            return np.array([h[1] + self.rotation_center_x * math.cos(h[3]),
                             h[2] + self.rotation_center_x * math.sin(h[3])])
        return float(np.linalg.norm(pos(b) - pos(a)) / dt)

    def station_close(self):
        """The dog moves again: turn what it did while standing into actions."""
        st = self.station
        self.station = None
        if st is None or len(st['t']) < 2:
            return
        acts = ru.segment_station(st['t'], st['yaw'], self.turn_rate,
                                  math.radians(self.min_turn_deg))
        total = st['t'][-1] - st['t'][0]
        has_turn = any(a[0] == 'turn' for a in acts)
        if st['wp'] is None:
            # before the first move: only the turns matter
            self.start_actions = ru.strip_waits(acts, leading=True, trailing=True)
            if self.start_actions:
                self.get_logger().info(f'Start actions: {ru.describe_actions(self.start_actions)}')
            return
        if total < self.min_station_time and not has_turn:
            return  # just a short slowdown
        self.stations.append((st['wp'], acts))
        x, y = self.points[st['wp']]
        self.get_logger().info(f'Station at ({x:.2f}, {y:.2f}): {ru.describe_actions(acts)}')

    def start(self):
        self.points = []
        self.speeds = []
        self.stations = []
        self.start_actions = []
        self.start_pose = None
        self.reset_timing()
        self.recording = True
        self.saved = False
        self.publish_preview()
        self.get_logger().info('Recording STARTED')

    def add_point(self, x, y, speed=float('nan'), spacing=None):
        spacing = self.min_spacing if spacing is None else spacing
        if self.points and math.hypot(x - self.points[-1][0], y - self.points[-1][1]) \
                < spacing:
            return False
        self.points.append((x, y))
        self.speeds.append(speed)
        return True

    def is_closed(self):
        forced = ru.parse_bool(self.closed_mode, None)   # None = 'auto'
        if forced is not None:
            return forced
        a, b = np.array(self.points[0]), np.array(self.points[-1])
        return bool(np.linalg.norm(a - b) < self.closed_threshold and len(self.points) > 3)

    def save(self):
        if len(self.points) < 2:
            return False, 'At least 2 points are needed to save a route'
        if self.station is not None:
            # stopped at the end: keep the turns, drop the waiting before "save"
            st = self.station
            self.station_close()
            if self.stations and self.stations[-1][0] == st['wp']:
                acts = ru.strip_waits(self.stations[-1][1], trailing=True)
                if acts:
                    self.stations[-1] = (st['wp'], acts)
                else:
                    self.stations.pop()
        closed = self.is_closed()
        pts = list(self.points)
        speeds = list(self.speeds)
        stations = list(self.stations)
        if closed and len(pts) > 2 and math.hypot(pts[0][0] - pts[-1][0],
                                                  pts[0][1] - pts[-1][1]) < self.min_spacing:
            pts = pts[:-1]  # the loop closes by itself
            speeds = speeds[:-1]
            # a stop on the dropped closing point happens on the start point
            stations = [(0 if i >= len(pts) else i, a) for i, a in stations]
        timing = self.source == 'tf' and self.record_timing
        if timing:
            # Stop points and the start point get NO speed (interpolated from
            # the neighbours): the 0 measured there would make the dog crawl
            # for the first/last 10 cm, while the real dog starts and stops in
            # a fraction of a second on its own.
            stops = {0} | {i for i, _ in stations}
            speeds = [float('nan') if (i in stops or v != v) else v
                      for i, v in enumerate(speeds)]
        start = self.start_pose
        if start is None:
            d = np.array(pts[1]) - np.array(pts[0])
            start = (pts[0][0], pts[0][1], math.atan2(d[1], d[0]))
        length = ru.save_route(self.output_file, pts, closed, start, self.map_frame, self.source,
                               speeds=speeds if timing else None,
                               stations=stations if timing else None,
                               start_actions=self.start_actions if timing else None)
        self.recording = False
        self.saved = True
        msg = (f'Route saved to {self.output_file}: {len(pts)} points, {length:.1f} m, '
               f"{'CLOSED (loop)' if closed else 'OPEN'}")
        if timing:
            moving = [v for v in speeds if v == v and v > 0.0]
            msg += (f', {len(stations)} stations, mean speed '
                    f'{(sum(moving) / len(moving)) if moving else 0.0:.2f} m/s')
        self.get_logger().info(msg)
        return True, msg

    def publish_preview(self):
        self.pub_preview.publish(rosu.make_path(self.map_frame, self.points))

    # -------------------------------------------------------------- callbacks
    def on_timer(self):
        if not self.recording:
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn('TF map->base_link not available: is the dog localized?',
                                   throttle_duration_sec=5.0)
            return
        if self.start_pose is None:
            self.start_pose = pose
            self.get_logger().info(
                f'Start: x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.0f} deg '
                '-> mark this point on the floor!')
        if not (self.record_timing and self.odom_sample()):
            if self.record_timing:
                self.get_logger().warn(f'TF {self.odom_frame}->{self.base_frame} not available: '
                                       'recording points only, without timing',
                                       throttle_duration_sec=5.0)
            if self.add_point(pose[0], pose[1]):
                self.publish_preview()
            return
        self.track_motion(pose)

    def track_motion(self, pose):
        """Teach & repeat: points with speed while walking, stations while
        standing still (with hysteresis between stop_speed and move_speed)."""
        if not self.points:
            self.add_point(pose[0], pose[1], 0.0)      # the start point
            self.publish_preview()
        v_center = self.window_speed(self.still_window, center=True)
        h = self.hist[-1]
        if self.still:
            if v_center is not None and v_center > self.move_speed:
                self.still = False
                self.station_close()
            elif self.station is not None:
                if not self.station['t'] or h[0] > self.station['t'][-1]:
                    self.station['t'].append(h[0])
                    self.station['yaw'].append(h[3])
                return                # standing: no new points
        else:
            if v_center is not None and v_center < self.stop_speed:
                self.still = True
                # the stop started about half a window ago: take those samples too
                t_from = h[0] - 0.5 * self.still_window
                if not self.add_point(pose[0], pose[1], 0.0, spacing=0.03):
                    self.speeds[-1] = 0.0          # stopped (almost) on the last point
                self.station_open(len(self.points) - 1)
                for s_ in self.hist:
                    if s_[0] >= t_from:
                        self.station['t'].append(s_[0])
                        self.station['yaw'].append(s_[3])
                self.publish_preview()
                return
        v = self.window_speed(self.speed_window, center=False)
        if self.add_point(pose[0], pose[1], v if v is not None else float('nan')):
            self.publish_preview()

    def on_click(self, msg):
        if not self.recording:
            self.get_logger().warn('Click ignored: call ~/start first')
            return
        if msg.header.frame_id and msg.header.frame_id.strip('/') != self.map_frame:
            self.get_logger().warn(f'Click in frame {msg.header.frame_id}: set in RViz '
                                   f'Fixed Frame = {self.map_frame}')
            return
        if self.add_point(msg.point.x, msg.point.y):
            self.get_logger().info(f'Point {len(self.points)}: ({msg.point.x:.2f}, '
                                   f'{msg.point.y:.2f})')
            self.publish_preview()

    # --------------------------------------------------------------- services
    def srv_start(self, _req, res):
        self.start()
        res.success = True
        res.message = 'Recording started'
        return res

    def srv_save(self, _req, res):
        ok, msg = self.save()
        res.success = ok
        res.message = msg
        return res

    def srv_undo(self, _req, res):
        if self.points:
            self.points.pop()
            del self.speeds[len(self.points):]
            # drop stations attached to the removed point
            n = len(self.points)
            self.stations = [s for s in self.stations if s[0] is None or s[0] < n]
            if self.station is not None and self.station['wp'] is not None \
                    and self.station['wp'] >= n:
                self.station_open(n - 1 if n else None)
            self.publish_preview()
        res.success = True
        res.message = f'{len(self.points)} points'
        return res


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RouteRecorder()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            # if closed with Ctrl+C without saving, save anyway
            if node.recording and not node.saved and len(node.points) >= 2:
                try:
                    node.save()
                except Exception as e:  # noqa: BLE001
                    print(f'Automatic save failed: {e}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
