#!/usr/bin/env python3
"""Map-stream relay for offline HA-Grid runs.
- /cloud_registered{i} (frame robot{i}) -> /hagrid/map_in (frame robot1) using /cslam/frame_align{i}
  (identity for i = 1). Header stamps are preserved.
- /cslam/robotOdometry{i} -> /hagrid/pose{i}; optional planar registration noise on the pose used by
  the veto (first-order Gauss-Markov offset, stationary std sigma_xy [m] / sigma_yaw [deg], correlation time tau [s]).
The alignment messages are standard geometry_msgs/TransformStamped messages giving the transform from
robot{i} to robot1. Publish them only after alignment has converged.
Clouds of vehicle i > 1 are forwarded only after an alignment has been received.
params: ~n (robots), ~sigma_xy, ~sigma_yaw, ~tau, ~seed"""
import rospy, numpy as np, math
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

rospy.init_node('map_relay')
N = rospy.get_param('~n', 3)
SXY = rospy.get_param('~sigma_xy', 0.0)
SYAW = math.radians(rospy.get_param('~sigma_yaw', 0.0))
TAU = rospy.get_param('~tau', 5.0)
rng = np.random.default_rng(rospy.get_param('~seed', 0))
pub_map = rospy.Publisher('/hagrid/map_in', PointCloud2, queue_size=20)
pubs_pose = [rospy.Publisher('/hagrid/pose%d' % i, Odometry, queue_size=20) for i in range(1, N + 1)]
align = {1: np.eye(4)}
noise = {i: [0.0, 0.0, 0.0, None] for i in range(1, N + 1)}  # dx, dy, dyaw, last_t


def q2m(p, q):
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [p.x, p.y, p.z]
    return T


class _P:
    def __init__(self, x, y, z, w=None):
        self.x, self.y, self.z, self.w = x, y, z, w


n_align = {i: 0 for i in range(1, N + 1)}
n_fwd = {i: 0 for i in range(1, N + 1)}
n_drop = {i: 0 for i in range(1, N + 1)}


def align_cb(i):
    def cb(m):
        tr, q = m.transform.translation, m.transform.rotation
        align[i] = q2m(tr, q)
        n_align[i] += 1
    return cb


def report():
    rospy.loginfo('map_relay stats: ' + ' '.join('r%d align=%d fwd=%d drop=%d' % (i, n_align[i], n_fwd[i], n_drop[i])
                                                 for i in range(1, N + 1)))


def cloud_cb(i):
    def cb(m):
        T = align.get(i)
        if T is None:
            n_drop[i] += 1
            return
        n_fwd[i] += 1
        if i == 1:
            pub_map.publish(m)
            return
        off = {f.name: f.offset for f in m.fields}
        n = m.width * m.height
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.empty((n, 3), np.float32)
        for k, c in enumerate('xyz'):
            xyz[:, k] = raw[:, off[c]:off[c] + 4].copy().view(np.float32)[:, 0]
        g = (xyz.astype(np.float64) @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        out = raw.copy()
        for k, c in enumerate('xyz'):
            out[:, off[c]:off[c] + 4] = g[:, k:k + 1].view(np.uint8)
        o = PointCloud2()
        o.header = m.header
        o.header.frame_id = 'robot1'
        o.height, o.width, o.fields, o.is_bigendian = m.height, m.width, m.fields, m.is_bigendian
        o.point_step, o.row_step, o.is_dense = m.point_step, m.row_step, m.is_dense
        o.data = out.tobytes()
        pub_map.publish(o)
    return cb


def pose_cb(i):
    def cb(m):
        if SXY > 0 or SYAW > 0:
            st = noise[i]
            t = m.header.stamp.to_sec()
            a = 0.0 if st[3] is None else math.exp(-max(t - st[3], 0.0) / TAU)
            b = math.sqrt(max(1 - a * a, 0.0))
            st[0] = a * st[0] + b * SXY * rng.standard_normal()
            st[1] = a * st[1] + b * SXY * rng.standard_normal()
            st[2] = a * st[2] + b * SYAW * rng.standard_normal()
            st[3] = t
            p, q = m.pose.pose.position, m.pose.pose.orientation
            p.x += st[0]
            p.y += st[1]
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) + st[2]
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            cr, sr, cp, sp, cy, sy = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
            q.w = cr * cp * cy + sr * sp * sy
            q.x = sr * cp * cy - cr * sp * sy
            q.y = cr * sp * cy + sr * cp * sy
            q.z = cr * cp * sy - sr * sp * cy
        pubs_pose[i - 1].publish(m)
    return cb


RESTAMP = rospy.get_param('~restamp_scans', 'none')  # scan topic template, e.g. /velodyne_points%d
RESTAMP = '' if RESTAMP == 'none' else RESTAMP
pubs_scan = {}


def scan_cb(i):
    def cb(m):
        # vehicle PCs with unsynchronized clocks: replace a stamp that is far from the bag clock by the bag clock
        now = rospy.Time.now()
        if abs((now - m.header.stamp).to_sec()) > 5.0:
            m.header.stamp = now
        pubs_scan[i].publish(m)
    return cb


subs = []
for i in range(1, N + 1):
    if RESTAMP:
        pubs_scan[i] = rospy.Publisher('/hagrid/scan%d' % i, PointCloud2, queue_size=5)
        subs.append(rospy.Subscriber(RESTAMP % i, PointCloud2, scan_cb(i), queue_size=5))
    subs.append(rospy.Subscriber('/cloud_registered%d' % i, PointCloud2, cloud_cb(i), queue_size=20))
    subs.append(rospy.Subscriber('/cslam/robotOdometry%d' % i, Odometry, pose_cb(i), queue_size=20))
    if i > 1:
        subs.append(rospy.Subscriber('/cslam/frame_align%d' % i, TransformStamped, align_cb(i), queue_size=20))
rospy.Timer(rospy.Duration(30.0), lambda e: report())
rospy.on_shutdown(report)
rospy.spin()
