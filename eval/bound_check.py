#!/usr/bin/env python3
"""Staleness-bound check on per-cell departure episodes (events_cells.csv written by analyze.py).
Delay is counted from t_c = max(t_leave, t_D), t_D = first time the cell lies within R_u of a vehicle.
Episodes: removed (done / removed_remarked), reocc (re-occupied before removal, censored), open (never removed).
usage: bound_check.py [B=1.5] [runs...]"""
import csv, os, sys, numpy as np
W = os.path.join(os.path.expanduser(os.environ.get('HAGRID_EVAL_ROOT', '~/hagrid_eval')), 'results')
B = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
RUNS = sys.argv[2:] or ['ha_h4', 'abl_sh_lat_1_h4', 'decay2_h4']
for ds in ('indoor1', 'indoor2', 's3e_lab2', 's3e_play2', 'carla_auto'):
    for run in RUNS:
        try:
            rows = list(csv.DictReader(open(f'{W}/{ds}/{run}/events_cells.csv')))
        except FileNotFoundError:
            print(f'{ds:11s} {run:16s} (no events_cells.csv)'); continue
        cov = [r for r in rows if r['t_D'] != 'nan' and float(r['t_D']) - float(r['t_leave']) <= 3.0]
        st = {k: sum(1 for r in cov if r['status'] == k) for k in ('done', 'removed_remarked', 'reocc', 'open')}
        d = np.array([float(r['removal_s']) - (float(r['t_D']) - float(r['t_leave']))
                      for r in cov if r['removal_s'] != 'nan'])
        if len(d) == 0:
            print(f'{ds:11s} {run:16s} covered cells={len(cov)} {st}'); continue
        print(f'{ds:11s} {run:16s} cells={len(cov):6d} removed={len(d):6d} reocc={st["reocc"]:5d} open={st["open"]:5d} '
              f'remarked={st["removed_remarked"]:5d} | delay from t_c: median={np.median(d):5.2f} p95={np.percentile(d, 95):6.2f} '
              f'<=B {100 * np.mean(d <= B):5.1f}%  <=B+0.5 {100 * np.mean(d <= B + 0.5):5.1f}%  <=2B {100 * np.mean(d <= 2 * B):5.1f}%')
