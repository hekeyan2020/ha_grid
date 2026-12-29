"""Shared helpers for the offline HA-Grid evaluation."""
import math
import os
import numpy as np
import rosbag

W = os.path.expanduser(os.environ.get('HAGRID_EVAL_ROOT', '~/hagrid_eval'))
DS = {
    # bag, robots, scan topic template, h_s, map width, scan rate, teammate radius
    'carla_auto': dict(bag=os.path.expanduser(os.environ.get('HAGRID_BAGS', '~/rosbag_data')) + '/carla_6_auto.bag', n=6, scan='/carla/car%d/lidar', hs=0.80, mw=430.0, body=0.8),
    'carla_team': dict(bag=os.path.expanduser(os.environ.get('HAGRID_BAGS', '~/rosbag_data')) + '/carla_6teamshape_varifing.bag', n=6, scan='/carla/car%d/lidar', hs=0.80, mw=100.0, body=0.8),
    'indoor1': dict(bag=W + '/data/cslam_indoor1/cslam.bag', n=3, scan='/velodyne_points%d', hs=0.47, mw=100.0, body=0.9),
    'indoor2': dict(bag=W + '/data/cslam_indoor2/cslam.bag', n=3, scan='/velodyne_points%d', hs=0.47, mw=100.0, body=0.9),
    's3e_lab2': dict(bag=W + '/data/cslam_s3e_lab2/cslam.bag', n=3, scan='/velodyne_points%d', hs=0.80, mw=100.0, body=0.8),
    's3e_play2': dict(bag=W + '/data/cslam_s3e_play2/cslam.bag', n=3, scan='/velodyne_points%d', hs=0.83, mw=180.0, body=0.8),
}
TAU_O, TAU_MAX, RES = 0.25, 1.5, 0.1


def load_poses(bag, n):
    tops = ['/cslam/robotOdometry%d' % i for i in range(1, n + 1)]
    P = {i: [] for i in range(1, n + 1)}
    with rosbag.Bag(bag) as b:
        for t, m, ts in b.read_messages(topics=tops):
            i = int(t[-1])
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            P[i].append((m.header.stamp.to_sec(), p.x, p.y, p.z, yaw, q.x, q.y, q.z, q.w))
    out = {}
    for i in P:
        a = np.array(sorted(P[i]))
        if len(a):
            a[:, 4] = np.unwrap(a[:, 4])
        out[i] = a
    return out


def interp_pose(a, t, max_gap=1.0):
    """planar pose (x, y, yaw) at time t, or None outside the trajectory or across a large gap"""
    if a is None or len(a) < 2 or t < a[0, 0] or t > a[-1, 0]:
        return None
    k = np.searchsorted(a[:, 0], t)
    k = min(max(k, 1), len(a) - 1)
    t0, t1 = a[k - 1, 0], a[k, 0]
    if t1 - t0 > max_gap:
        return None
    w = (t - t0) / max(t1 - t0, 1e-9)
    v = (1 - w) * a[k - 1, 1:5] + w * a[k, 1:5]
    return v  # x, y, z, yaw


def positions_at(P, t):
    out = []
    for i in sorted(P):
        v = interp_pose(P[i], t)
        if v is not None:
            out.append((i, v[0], v[1]))
    return out


def cloud_xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
    xyz = np.empty((n, 3), np.float32)
    for k, c in enumerate('xyz'):
        xyz[:, k] = raw[:, off[c]:off[c] + 4].copy().view(np.float32)[:, 0]
    ok = np.isfinite(xyz).all(1)
    return xyz[ok]


class Geo:
    def __init__(self, mw, res=RES):
        self.res = res
        self.w = int(mw / res)
        self.ox = -mw / 2.0

    def idx(self, x, y):
        gx = ((x - self.ox) / self.res).astype(np.int64)
        gy = ((y - self.ox) / self.res).astype(np.int64)
        ok = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.w)
        return gy[ok] * self.w + gx[ok]

    def disk(self, x, y, r):
        rr = int(math.ceil(r / self.res))
        cx = int((x - self.ox) / self.res)
        cy = int((y - self.ox) / self.res)
        ys, xs = np.mgrid[-rr:rr + 1, -rr:rr + 1]
        m = (xs * xs + ys * ys) * self.res * self.res <= r * r
        gx, gy = cx + xs[m], cy + ys[m]
        ok = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.w)
        return gy[ok] * self.w + gx[ok]
