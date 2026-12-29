#!/usr/bin/env python3
"""One-line-per-run summary: table.py <dataset> [run ...]"""
import json, os, sys, glob
W = os.path.join(os.path.expanduser(os.environ.get('HAGRID_EVAL_ROOT', '~/hagrid_eval')), 'results')
ds = sys.argv[1]
runs = sys.argv[2:] or sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(f'{W}/{ds}/*/metrics.json'))


def g(d, *k, f='mean'):
    for x in k:
        d = d.get(x) if isinstance(d, dict) else None
        if d is None:
            return float('nan')
    return d.get(f, float('nan')) if isinstance(d, dict) else d


H = ('run', 'M4', 'ghost', 'g_near', 'g_D3', 'M3%', 'M3o%', 'M3l%', 'unk%', 'unkl%', 'FC%', 'FCt%', 'ev', 'evc',
     'rm_mu', 'rm_max', 'fr_mu', 'unres', 'GS%', 'age95', 'clr_ms')
print('%-24s %5s %6s %6s %6s %5s %5s %5s %5s %5s %5s %5s %4s %4s %6s %6s %6s %5s %5s %6s %6s' % H)
for r in runs:
    p = f'{W}/{ds}/{r}/metrics.json'
    if not os.path.exists(p):
        continue
    d = json.load(open(p))
    print('%-24s %5.2f %6.1f %6.1f %6.1f %5.1f %5.1f %5.1f %5.1f %5.1f %5.1f %5.1f %4d %4d %6.2f %6.2f %6.2f %5d %5.1f %6.2f %6.2f' % (
        r, d['M4_hz'] or 0, g(d, 'ghost'), g(d, 'ghost_near'), g(d, 'ghost_D3'),
        100 * g(d, 'M3'), 100 * g(d, 'M3_obs'), 100 * g(d, 'M3_local'), 100 * g(d, 'unknown'), 100 * g(d, 'unknown_local'),
        100 * g(d, 'FC'), 100 * g(d, 'FC_tol'),
        d['events'], d['events_covered'], g(d, 'event_removal_covered'), g(d, 'event_removal_covered', f='max'),
        g(d, 'event_free_covered'), d['events_unresolved'], 100 * g(d, 'ground_support'),
        g(d, 'profile', 'scan_age_s', f='p95'), g(d, 'profile', 'clear_ms')))
