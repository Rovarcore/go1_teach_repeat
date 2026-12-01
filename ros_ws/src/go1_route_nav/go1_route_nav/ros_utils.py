"""Small ROS helpers shared by route_follower and route_recorder."""

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.time import Time
from tf2_ros import TransformException
from visualization_msgs.msg import Marker

from go1_route_nav import route_utils as ru


def lookup_2d(buffer, target_frame, source_frame):
    """Latest transform target <- source as (x, y, yaw, stamp_s), or None.

    stamp_s is the transform's own timestamp (the dog's clock): compare it
    only with other dog timestamps, never with the laptop clock."""
    try:
        t = buffer.lookup_transform(target_frame, source_frame, Time())
    except TransformException:
        return None
    q = t.transform.rotation
    return (t.transform.translation.x, t.transform.translation.y,
            ru.quaternion_to_yaw(q.x, q.y, q.z, q.w),
            t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)


def make_path(frame_id, pts, yaws=None):
    """nav_msgs/Path from (N,2) points, with optional yaw per point.
    The stamp stays 0 (= "use the latest TF")."""
    path = Path()
    path.header.frame_id = frame_id
    for i, (x, y) in enumerate(pts):
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        if yaws is None:
            ps.pose.orientation.w = 1.0
        else:
            _, _, qz, qw = ru.yaw_to_quaternion(float(yaws[i]))
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
        path.poses.append(ps)
    return path


def make_marker(frame_id, ns, mtype, color=None, scale=None):
    """Marker with the boilerplate filled in (id 0, action ADD, identity pose)."""
    m = Marker()
    m.header.frame_id = frame_id
    m.ns = ns
    m.id = 0
    m.type = mtype
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    if color is not None:
        m.color = color
    if scale is not None:
        m.scale.x, m.scale.y, m.scale.z = scale
    return m
