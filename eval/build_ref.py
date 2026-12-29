#!/usr/bin/env python3
"""Offline (non-causal) reference for one dataset.
Every scan of every vehicle (range <= RMAX) is classified with the height band in the body frame
(h = z + h_s; obstacle if tau_o <= h <= tau_max, ground if h < tau_o) and projected with the interpolated
C-SLAM global pose. Returns within `body` m of any teammate pose are attributed to teammates and excluded
from the static vote. Per cell: seen = #scans with any return, obs = #scans with an obstacle return.
Static obstacle S: seen >= 3 and obs/seen >= 0.5;  reference free G: seen >= 3 and obs/seen <= 0.1.
Per-scan sparse lists of obstacle cells (non-teammate) and ground cells within 5 m are stored for the
time-resolved occupancy O*(t) and the ground-support metric.
usage: build_ref.py <dataset>"""
import sys, os, numpy as np, rosbag
from common import *

RMAX = 15.0
ds = sys.argv[1]
C = DS[ds]
geo = Geo(C['mw'])
P = load_poses(C['bag'], C['n'])
ncell = geo.w * geo.w
seen = np.zeros(ncell, np.uint16)
obs = np.zeros(ncell, np.uint16)
team = np.zeros(ncell, np.uint16)
s_t, s_r, s_obs_off, s_gnd_off = [], [], [0], [0]
obs_cells, gnd_cells = [], []
tops = [C['scan'] % i for i in range(1, C['n'] + 1)]
topi = {t: i for i, t in enumerate(tops, 1)}
nscan = 0
offs = []
with rosbag.Bag(C['bag']) as b:
    for t, m, ts in b.read_messages(topics=tops):
        i = topi[t]
        st = m.header.stamp.to_sec()
        offs.append(ts.to_sec() - st)
        if abs(ts.to_sec() - st) > 5.0:  # sensor clock not synchronized with the bag clock (indoor UGV PC)
            st = ts.to_sec()
        v = interp_pose(P[i], st)
        if v is None:
            continue
        xyz = cloud_xyz(m)
        r2 = xyz[:, 0] ** 2 + xyz[:, 1] ** 2
        xyz = xyz[r2 <= RMAX * RMAX]
        h = xyz[:, 2] + C['hs']
        isobs = (h >= TAU_O) & (h <= TAU_MAX)
        isgnd = h < TAU_O
        c, s = np.cos(v[3]), np.sin(v[3])
        gx = v[0] + c * xyz[:, 0] - s * xyz[:, 1]
        gy = v[1] + s * xyz[:, 0] + c * xyz[:, 1]
        # teammate attribution
        tm = np.zeros(len(xyz), bool)
        for j, x, y in positions_at(P, st):
            if j == i:
                continue
            tm |= (gx - x) ** 2 + (gy - y) ** 2 <= C['body'] ** 2
        allc = np.unique(geo.idx(gx[~tm], gy[~tm]))
        oc = np.unique(geo.idx(gx[isobs & ~tm], gy[isobs & ~tm]))
        tc = np.unique(geo.idx(gx[isobs & tm], gy[isobs & tm]))
        near = r2[r2 <= RMAX * RMAX] <= 25.0
        gc = np.unique(geo.idx(gx[isgnd & near], gy[isgnd & near]))
        seen[allc] += 1
        obs[oc] += 1
        team[tc] += 1
        s_t.append(st); s_r.append(i)
        obs_cells.append(oc.astype(np.int64)); s_obs_off.append(s_obs_off[-1] + len(oc))
        gnd_cells.append(gc.astype(np.int64)); s_gnd_off.append(s_gnd_off[-1] + len(gc))
        nscan += 1
ratio = np.where(seen > 0, obs / np.maximum(seen, 1), 0)
S = (seen >= 3) & (ratio >= 0.5)
G = (seen >= 3) & (ratio <= 0.1)
out = os.path.join(W, 'results', ds); os.makedirs(out, exist_ok=True)
np.savez_compressed(os.path.join(out, 'ref.npz'), seen=seen, obs=obs, team=team, S=S, G=G,
                    s_t=np.array(s_t), s_r=np.array(s_r), s_obs_off=np.array(s_obs_off), s_gnd_off=np.array(s_gnd_off),
                    obs_cells=np.concatenate(obs_cells) if obs_cells else np.zeros(0, np.int64),
                    gnd_cells=np.concatenate(gnd_cells) if gnd_cells else np.zeros(0, np.int64),
                    mw=C['mw'], res=RES, scan_clock_offset=float(np.median(offs)) if offs else 0.0)
print('%s scans=%d S=%d G=%d transient(obs>0,ratio<0.5,seen>=3)=%d' % (
    ds, nscan, S.sum(), G.sum(), ((obs > 0) & (ratio < 0.5) & (seen >= 3)).sum()))
