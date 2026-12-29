#!/usr/bin/env python3
"""Per-dataset statistics for Sec. IV-A: duration, path length and speed per vehicle, scan rate, points per scan,
number of rings. usage: ds_stats.py <dataset> ..."""
import sys, json, os
import numpy as np, rosbag
from common import *

out = {}
for ds in sys.argv[1:]:
    C = DS[ds]
    P = load_poses(C['bag'], C['n'])
    veh = {}
    for i, a in P.items():
        if len(a) < 2:
            continue
        d = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2]))
        dt = np.diff(a[:, 0])
        ok = dt > 1e-3
        v = d[ok] / dt[ok]
        veh[i] = dict(duration=float(a[-1, 0] - a[0, 0]), path=float(d.sum()),
                      v_mean=float(d.sum() / max(a[-1, 0] - a[0, 0], 1e-9)),
                      v_p95=float(np.percentile(v, 95)) if len(v) else 0.0,
                      moving_frac=float((v > 0.1).mean()) if len(v) else 0.0)
    # scan stats (vehicle 1 only, first 300 scans)
    npts, rings, ts = [], set(), []
    with rosbag.Bag(C['bag']) as b:
        info = b.get_type_and_topic_info().topics
        rate = {t: info[t].frequency for t in info if t.startswith(C['scan'].split('%')[0])}
        dur = b.get_end_time() - b.get_start_time()
        for k, (_, m, t) in enumerate(b.read_messages(topics=[C['scan'] % 1])):
            npts.append(m.width * m.height)
            if 'ring' in [f.name for f in m.fields] and k < 20:
                off = [f.offset for f in m.fields if f.name == 'ring'][0]
                raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
                rings |= set(np.unique(raw[:, off:off + 2].copy().view(np.uint16)[:, 0]).tolist())
            ts.append(t.to_sec())
            if k >= 300:
                break
    out[ds] = dict(bag_duration=dur, vehicles=veh, scan_points_mean=float(np.mean(npts)),
                   scan_rate=float((len(ts) - 1) / max(ts[-1] - ts[0], 1e-9)), rings=len(rings),
                   topic_rates={k: v for k, v in rate.items()})
    print(ds, json.dumps(out[ds], indent=1, default=str), flush=True)
json.dump(out, open(os.path.join(W, 'results', 'ds_stats.json'), 'w'), indent=1, default=str)
