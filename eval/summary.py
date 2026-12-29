#!/usr/bin/env python3
"""All runs of all datasets -> results/summary.csv.
FC_pool / FCt_pool: false-clearing fractions pooled over snapshots (weighted by the number of static marked cells
inside D, nS_D), which is less noisy than the per-snapshot mean when nS_D is small."""
import json, os, glob, csv
import numpy as np
W = os.path.join(os.path.expanduser(os.environ.get('HAGRID_EVAL_ROOT', '~/hagrid_eval')), 'results')


def g(d, *k, f='mean'):
    for x in k:
        d = d.get(x) if isinstance(d, dict) else None
        if d is None:
            return ''
    v = d.get(f, '') if isinstance(d, dict) else d
    return '' if v is None else v


cols = ['dataset', 'run', 'M4', 'ghost', 'ghost_near', 'ghost_D', 'ghost_D3', 'ghost_D3_p95', 'M3', 'M3_obs', 'M3_local',
        'unknown', 'unknown_local', 'FC', 'FC_tol', 'FC_pool', 'FCt_pool', 'nSD_sum', 'nSD_frames', 'ground_support',
        'events', 'events_covered', 'rm_mean', 'rm_p95', 'rm_max', 'fr_mean', 'events_unresolved',
        'scan_int_mean', 'scan_int_p95', 'scan_int_max', 'map_ms', 'map_ms_p95', 'clear_ms', 'clear_ms_p95',
        'delta_map_mean', 'rss_MB', 'cpu_pct', 'config']
out = csv.writer(open(f'{W}/summary.csv', 'w', newline=''))
out.writerow(cols)
for p in sorted(glob.glob(f'{W}/*/*/metrics.json')):
    run = os.path.dirname(p); ds = os.path.basename(os.path.dirname(run))
    d = json.load(open(p))
    fcp = fctp = ''; nsd = nfr = 0
    tsf = os.path.join(run, 'timeseries.csv')
    if os.path.exists(tsf):
        rows = list(csv.DictReader(open(tsf)))[5:]
        num = numt = 0.0
        for r in rows:
            try:
                n = float(r['nS_D'])
            except (KeyError, ValueError):
                continue
            if n > 0 and r['fc'] not in ('', 'None', 'nan'):
                num += float(r['fc']) * n; numt += float(r['fc_tol']) * n; nsd += n; nfr += 1
        if nsd > 0:
            fcp, fctp = num / nsd, numt / nsd
    out.writerow([ds, os.path.basename(run), d.get('M4_hz'), g(d, 'ghost'), g(d, 'ghost_near'), g(d, 'ghost_D'),
                  g(d, 'ghost_D3'), g(d, 'ghost_D3', f='p95'), g(d, 'M3'), g(d, 'M3_obs'), g(d, 'M3_local'),
                  g(d, 'unknown'), g(d, 'unknown_local'), g(d, 'FC'), g(d, 'FC_tol'), fcp, fctp, int(nsd), nfr,
                  g(d, 'ground_support'), d.get('events'), d.get('events_covered'),
                  g(d, 'event_removal_covered'), g(d, 'event_removal_covered', f='p95'),
                  g(d, 'event_removal_covered', f='max'), g(d, 'event_free_covered'), d.get('events_unresolved'),
                  g(d, 'profile', 'per_vehicle_scan_interval_s'), g(d, 'profile', 'per_vehicle_scan_interval_s', f='p95'),
                  g(d, 'profile', 'per_vehicle_scan_interval_s', f='max'),
                  g(d, 'profile', 'map_ms'), g(d, 'profile', 'map_ms', f='p95'),
                  g(d, 'profile', 'clear_ms'), g(d, 'profile', 'clear_ms', f='p95'),
                  g(d, 'profile', 'delta_map_s'), g(d, 'profile', 'rss_MB'), g(d, 'profile', 'cpu_pct'),
                  d.get('config', '')])
print('written', f'{W}/summary.csv')
