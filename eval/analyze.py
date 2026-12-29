#!/usr/bin/env python3
"""Evaluate one HA-Grid run against the dataset reference (build_ref.py).
Published grids L^pub(k) come from grids.pkl; the planner map is L^pl(t) = L^pub shifted by delta_pl (reported
separately, not simulated here). Per snapshot t_k:
  O*(t_k)   = S  U  dil1(obstacle cells of all scans in [t_k - WIN, t_k])  (non-teammate)
  DC(t_k)   = teammate disks (radius `body`) around every vehicle  -> excluded (own/teammate bodies)
  ghost     = occupied in L^pub, not in dil1(S), not in O*, not in DC, reference-observed (seen >= 3)
  M3        = agreement in the 50 m disk around the team centroid; occupied ref = S U Cur, free ref = G \\ dil1(Cur);
              unknown (-1) counts as disagreeing
  FC        = fraction of static cells (S) inside D = U disks(R_u) that were marked before and are now free
  ground support = fraction of cells cleared between snapshots (100 -> 0, outside footprints) that received
              ground returns from any scan in (t_{k-1}, t_k]
Departure events: for transient cells (obs>0, not in dil1(S)) the last time they were truly occupied (t_leave) is
tracked from scans; a ghost episode starts when the cell is still occupied after t_leave; removal delay = first
snapshot with label != 100 minus t_leave, free-recovery delay = first snapshot with label == 0 minus t_leave.
usage: analyze.py <dataset> <run_dir> [R_u]"""
import sys, os, json, pickle, zlib, math
import numpy as np
from common import *

ds, run = sys.argv[1], sys.argv[2]
RU = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
WIN = 0.3
C = DS[ds]
ref = np.load(os.path.join(W, 'results', ds, 'ref.npz'))
S, G, seen = ref['S'], ref['G'], ref['seen']
geo = Geo(float(ref['mw']))
w = geo.w
P = load_poses(C['bag'], C['n'])
rec = pickle.load(open(os.path.join(run, 'grids.pkl'), 'rb'))
frames = rec['frames']
assert rec['info']['w'] == w, (rec['info'], w)
s_t, s_obs_off, s_gnd_off = ref['s_t'], ref['s_obs_off'], ref['s_gnd_off']
obs_cells, gnd_cells = ref['obs_cells'], ref['gnd_cells']
order = np.argsort(s_t, kind='stable')
cfg = open(os.path.join(run, 'config.txt')).read()
nr = int(cfg.split('nr=')[1].split()[0])
robots = list(range(1, nr + 1))


def dil1(mask_idx):
    if len(mask_idx) == 0:
        return mask_idx
    nb = np.concatenate([mask_idx + d for d in (0, 1, -1, w, -w, w + 1, w - 1, -w + 1, -w - 1)])
    return np.unique(nb[(nb >= 0) & (nb < w * w)])


def scans_between(t0, t1, kind='obs'):
    k0, k1 = np.searchsorted(s_t[order], [t0, t1], side='right')
    sel = order[k0:k1]
    if len(sel) == 0:
        return np.zeros(0, np.int64)
    off, cells = (s_obs_off, obs_cells) if kind == 'obs' else (s_gnd_off, gnd_cells)
    return np.unique(np.concatenate([cells[off[j]:off[j + 1]] for j in sel]))


Sd = np.zeros(w * w, bool); Sd[dil1(np.flatnonzero(S))] = True
from scipy.ndimage import binary_dilation
# observed-area mask: cells labeled (!= -1) by the map stream in the accumulation-only run of the same dataset
obsmask = None
nonep = os.path.join(W, 'results', ds, 'none', 'grids.pkl')
if os.path.exists(nonep):
    fr = pickle.load(open(nonep, 'rb'))['frames']
    obsmask = np.frombuffer(zlib.decompress(fr[-1][3]), np.int8) != -1
observed = seen >= 3
# transient candidate cells for departure tracking
trans = np.flatnonzero((ref['obs'] > 0) & ~Sd)
tpos = -np.ones(w * w, np.int64); tpos[trans] = np.arange(len(trans))
last_true = np.full(len(trans), -np.inf)
ep_tleave = np.full(len(trans), np.nan)
events = []  # (cell, t_leave, t_removed, t_free, covered)
open_rm = {}

stats = []
marked = np.zeros(w * w, bool)
prev = None
prev_t = None
scan_ptr = 0
s_sorted = s_t[order]
ycell, xcell = None, None
for k, (stamp, recv, wall, blob) in enumerate(frames):
    L = np.frombuffer(zlib.decompress(blob), np.int8)
    t = stamp
    pos = [(i, x, y) for (i, x, y) in positions_at(P, t) if i in robots]
    # update last-true times of transient cells from scans up to t
    k1 = np.searchsorted(s_sorted, t, side='right')
    for j in order[scan_ptr:k1]:
        oc = dil1(obs_cells[s_obs_off[j]:s_obs_off[j + 1]])
        p = tpos[oc]; p = p[p >= 0]
        last_true[p] = s_t[j]
    scan_ptr = k1
    dc = np.zeros(w * w, bool)
    for i, x, y in pos:
        dc[geo.disk(x, y, C['body'])] = True
    tp = tpos[np.flatnonzero(dc)]; tp = tp[tp >= 0]
    last_true[tp] = t
    cur = np.zeros(w * w, bool); cur[dil1(scans_between(t - WIN, t))] = True
    occ = L == 100
    ghost = occ & ~Sd & ~cur & ~dc & observed
    near = np.zeros(w * w, bool)
    D = np.zeros(w * w, bool)
    D3 = np.zeros(w * w, bool)
    loc = np.zeros(w * w, bool)
    for i, x, y in pos:
        near[geo.disk(x, y, 10.0)] = True
        D[geo.disk(x, y, RU)] = True
        D3[geo.disk(x, y, 3.0)] = True
        loc[geo.disk(x, y, 15.0)] = True
    # M3
    if pos:
        cx = np.mean([p[1] for p in pos]); cy = np.mean([p[2] for p in pos])
        disk = np.zeros(w * w, bool); disk[geo.disk(cx, cy, 50.0)] = True
        ref_occ = (S | cur) & ~dc & disk
        ref_free = G & ~cur & ~dc & disk
        ev = ref_occ | ref_free
        nev = ev.sum()
        agree = (ref_occ & occ) | (ref_free & (L == 0))
        m3 = agree.sum() / max(nev, 1)
        unk = ((L == -1) & ev).sum() / max(nev, 1)
        if obsmask is not None:
            evo = ev & obsmask
            m3o = (agree & obsmask).sum() / max(evo.sum(), 1)
        else:
            m3o = np.nan
        # local validity: reference-labeled cells within 15 m of any vehicle (the reference range)
        evl = ((S | cur) & ~dc & loc) | (G & ~cur & ~dc & loc)
        agl = (((S | cur) & ~dc & loc) & occ) | ((G & ~cur & ~dc & loc) & (L == 0))
        m3l = agl.sum() / max(evl.sum(), 1)
        unkl = ((L == -1) & evl).sum() / max(evl.sum(), 1)
    else:
        m3 = unk = m3o = m3l = unkl = np.nan
    # false clearing: strict (cell no longer occupied) and tolerant (no occupied cell within 0.2 m)
    sdm = S & D & marked
    if sdm.any():
        fc = ((L != 100) & sdm).sum() / sdm.sum()
        sub = np.flatnonzero(D)
        ys, xs = sub // w, sub % w
        y0, y1, x0, x1 = ys.min() - 3, ys.max() + 4, xs.min() - 3, xs.max() + 4
        y0, x0 = max(y0, 0), max(x0, 0)
        occ2 = occ.reshape(w, w)[y0:y1, x0:x1]
        near_occ = binary_dilation(occ2, structure=np.ones((5, 5), bool))
        sdm2 = sdm.reshape(w, w)[y0:y1, x0:x1]
        fct = (sdm2 & ~near_occ).sum() / sdm.sum()
    else:
        fc = fct = np.nan
    # ground support of cleared cells
    gs = np.nan; ncl = 0
    if prev is not None:
        fp = np.zeros(w * w, bool)
        for i, x, y in pos:
            fp[geo.disk(x, y, 0.7)] = True
        cl = (prev == 100) & (L == 0) & ~fp
        ncl = int(cl.sum())
        if ncl:
            g = np.zeros(w * w, bool); g[scans_between(prev_t, t, 'gnd')] = True
            gs = (cl & g).sum() / ncl
    stats.append(dict(t=t, ghost=int(ghost.sum()), ghost_near=int((ghost & near).sum()), occ=int(occ.sum()),
                      ghost_D=int((ghost & D).sum()), ghost_D3=int((ghost & D3).sum()), m3l=float(m3l), unkl=float(unkl),
                      m3=float(m3), m3o=float(m3o), unknown=float(unk), fc=float(fc) if fc == fc else None,
                      fct=float(fct) if fct == fct else None, cleared=ncl,
                      gs=float(gs) if gs == gs else None, nS_D=int(sdm.sum())))
    # departure episodes on transient cells
    Lt = L[trans]
    is_ghost_t = (Lt == 100) & (t - last_true > WIN) & np.isfinite(last_true) & ~dc[trans]
    newep = is_ghost_t & np.isnan(ep_tleave)
    for p in np.flatnonzero(newep):
        ep_tleave[p] = last_true[p]
        open_rm[p] = [trans[p], last_true[p], None, None]
    for p in list(open_rm.keys()):
        e = open_rm[p]
        if last_true[p] > e[1] + 1e-6:  # re-occupied before resolution -> censored
            if e[2] is None:
                events.append(tuple(e) + ('reocc',))
                del open_rm[p]; ep_tleave[p] = np.nan
                continue
        if e[2] is None and Lt[p] != 100:
            e[2] = t
        if e[3] is None and Lt[p] == 0:
            e[3] = t
        if e[2] is not None and e[3] is not None:
            events.append(tuple(e) + ('done',)); del open_rm[p]; ep_tleave[p] = np.nan
        elif e[2] is not None and Lt[p] == 100:
            # removed then re-marked by the map stream
            events.append(tuple(e) + ('removed_remarked',)); del open_rm[p]; ep_tleave[p] = np.nan
    marked |= occ
    prev, prev_t = L.copy(), t
for p, e in open_rm.items():
    events.append(tuple(e) + ('open',))

# coverage of each event: some vehicle within R_u of the cell during [t_leave, t_leave + 3 s]
cov = []
for c, tl, tr, tf, st in events:
    x = geo.ox + (c % w + 0.5) * geo.res; y = geo.ox + (c // w + 0.5) * geo.res
    ok = False
    for dt in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        for i, px, py in positions_at(P, tl + dt):
            if i in robots and (px - x) ** 2 + (py - y) ** 2 <= RU * RU:
                ok = True; break
        if ok:
            break
    cov.append(ok)

# cluster cells into departure events (8-neighbourhood within 2 cells, |dt_leave| < 1 s)
ev = np.array([(e[0], e[1], np.nan if e[2] is None else e[2] - e[1], np.nan if e[3] is None else e[3] - e[1]) for e in events]) \
    if events else np.zeros((0, 4))
covered = np.array(cov, bool)
clusters = []
if len(ev):
    o = np.argsort(ev[:, 1]); parent = list(range(len(ev)))

    def f(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]; a = parent[a]
        return a
    cx_ = (ev[:, 0] % w).astype(int); cy_ = (ev[:, 0] // w).astype(int)
    for ii in range(len(o)):
        a = o[ii]
        for jj in range(ii + 1, len(o)):
            b = o[jj]
            if ev[b, 1] - ev[a, 1] >= 1.0:
                break
            if abs(cx_[a] - cx_[b]) <= 2 and abs(cy_[a] - cy_[b]) <= 2:
                parent[f(a)] = f(b)
    groups = {}
    for a in range(len(ev)):
        groups.setdefault(f(a), []).append(a)
    for g in groups.values():
        rm = ev[g, 2]; fr = ev[g, 3]
        clusters.append(dict(n=len(g), t_leave=float(ev[g, 1].min()), covered=bool(covered[g].any()),
                             removal=float(np.max(rm)) if np.all(np.isfinite(rm)) else None,
                             free=float(np.max(fr)) if np.all(np.isfinite(fr)) else None))


def summ(x):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], float)
    if len(x) == 0:
        return None
    return dict(n=int(len(x)), mean=float(x.mean()), std=float(x.std()), median=float(np.median(x)),
                p95=float(np.percentile(x, 95)), max=float(x.max()))


# profile
prof = {}
pf = os.path.join(run, 'profile.csv')
if os.path.exists(pf):
    import csv
    rows = [x for x in csv.DictReader(open(pf)) if float(x['t']) > 1e6]
    # active window: every vehicle is streaming scans (excludes the tail after a vehicle's recording ends)
    adm_all = [(float(x['t']), x['a']) for x in rows if x['tag'] == 'scan_admit']
    ids = set(a for _, a in adm_all)
    t_lo = max(min(t for t, a in adm_all if a == i) for i in ids) if ids else -np.inf
    t_hi = min(max(t for t, a in adm_all if a == i) for i in ids) if ids else np.inf
    prof['active_window_s'] = [t_lo, t_hi]
    for tag in ('map', 'map_seg', 'clear'):
        r = [x for x in rows if x['tag'] == tag and (tag != 'clear' or t_lo <= float(x['t']) <= t_hi)]
        prof[tag + '_ms'] = summ([float(x['wall_ms']) for x in r])
        if tag == 'map':
            prof['delta_map_s'] = summ([float(x['a']) for x in r])
        if tag == 'clear':
            off = float(ref['scan_clock_offset'])
            prof['scan_age_s'] = summ([float(x['a']) - (off if abs(float(x['a'])) > 1e5 else 0.0) for x in r])
    adm = [x for x in rows if x['tag'] == 'scan_admit']
    if adm:
        ts = np.array([float(x['t']) for x in adm]); rr = np.array([float(x['a']) for x in adm])
        gaps = []
        for i in np.unique(rr):
            tt = np.sort(ts[rr == i])
            gaps += list(np.diff(tt))
        prof['per_vehicle_scan_interval_s'] = summ(gaps)
rss = os.path.join(run, 'rss.txt')
if os.path.exists(rss):
    v = [float(l.split()[1]) for l in open(rss) if len(l.split()) >= 3]
    c = [float(l.split()[2]) for l in open(rss) if len(l.split()) >= 3]
    prof['rss_MB'] = summ([x / 1024 for x in v]); prof['cpu_pct'] = summ(c)

ts = np.array([f[0] for f in frames])
recv = np.array([f[1] for f in frames])
st = stats[5:] if len(stats) > 10 else stats  # skip start-up transient
res = dict(dataset=ds, run=os.path.basename(run), config=cfg.strip(), n_pub=len(frames),
           M4_hz=float((len(ts) - 1) / (ts[-1] - ts[0])) if len(ts) > 1 else None,
           pub_transport_s=summ(recv - ts),
           ghost=summ([s['ghost'] for s in st]), ghost_near=summ([s['ghost_near'] for s in st]),
           ghost_final=stats[-1]['ghost'] if stats else None,
           ghost_D=summ([s['ghost_D'] for s in st]), ghost_D3=summ([s['ghost_D3'] for s in st]),
           M3_local=summ([s['m3l'] for s in st]), unknown_local=summ([s['unkl'] for s in st]),
           M3=summ([s['m3'] for s in st]), M3_obs=summ([s['m3o'] for s in st]), unknown=summ([s['unknown'] for s in st]),
           FC=summ([s['fc'] for s in st]), FC_tol=summ([s['fct'] for s in st]),
           ground_support=summ([s['gs'] for s in st]),
           cells_total=len(ev), cells_covered=int(covered.sum()),
           cell_removal_covered=summ(ev[covered, 2]) if len(ev) else None,
           cell_free_covered=summ(ev[covered, 3]) if len(ev) else None,
           cell_removal_all=summ(ev[:, 2]) if len(ev) else None,
           cells_unresolved=int(sum(1 for e in events if e[4] == 'open')),
           cells_reocc=int(sum(1 for e in events if e[4] == 'reocc')),
           cells_remarked=int(sum(1 for e in events if e[4] == 'removed_remarked')),
           events=len(clusters), events_covered=sum(1 for c in clusters if c['covered']),
           event_removal_covered=summ([c['removal'] for c in clusters if c['covered']]),
           event_free_covered=summ([c['free'] for c in clusters if c['covered']]),
           event_removal_all=summ([c['removal'] for c in clusters]),
           events_unresolved=sum(1 for c in clusters if c['removal'] is None),
           profile=prof)
json.dump(res, open(os.path.join(run, 'metrics.json'), 'w'), indent=1)
with open(os.path.join(run, 'timeseries.csv'), 'w') as f:
    f.write('t,ghost,ghost_near,occ,m3,m3_obs,unknown,fc,fc_tol,cleared,gs,nS_D,ghost_D,ghost_D3,m3_local,unknown_local\n')
    for s in stats:
        f.write('%.3f,%d,%d,%d,%.4f,%.4f,%.4f,%s,%s,%d,%s,%d,%d,%d,%.4f,%.4f\n' % (
            s['t'], s['ghost'], s['ghost_near'], s['occ'], s['m3'], s['m3o'], s['unknown'], s['fc'], s['fct'],
            s['cleared'], s['gs'], s['nS_D'], s['ghost_D'], s['ghost_D3'], s['m3l'], s['unkl']))
with open(os.path.join(run, 'events.csv'), 'w') as f:
    f.write('n_cells,t_leave,covered,removal_s,free_s\n')
    for c in clusters:
        f.write('%d,%.3f,%d,%s,%s\n' % (c['n'], c['t_leave'], c['covered'], c['removal'], c['free']))
# per-cell episodes for the staleness-bound check: t_D = first time >= t_leave (0.1 s steps, up to 10 s) at which
# the cell lies within R_u of a vehicle position
with open(os.path.join(run, 'events_cells.csv'), 'w') as f:
    f.write('cell,t_leave,t_D,removal_s,free_s,status\n')
    for c, tl, tr, tf, stt in events:
        x = geo.ox + (c % w + 0.5) * geo.res; y = geo.ox + (c // w + 0.5) * geo.res
        tD = None
        for k in range(101):
            for i, px, py in positions_at(P, tl + 0.1 * k):
                if i in robots and (px - x) ** 2 + (py - y) ** 2 <= RU * RU:
                    tD = tl + 0.1 * k; break
            if tD is not None:
                break
        f.write('%d,%.3f,%s,%s,%s,%s\n' % (c, tl, 'nan' if tD is None else '%.3f' % tD,
                                          'nan' if tr is None else '%.3f' % (tr - tl),
                                          'nan' if tf is None else '%.3f' % (tf - tl), stt))
print(json.dumps({k: res[k] for k in ('run', 'M4_hz', 'ghost', 'M3', 'FC', 'events', 'events_covered', 'event_removal_covered', 'event_free_covered', 'events_unresolved')}, indent=None))
