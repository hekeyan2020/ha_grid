import csv, sys, numpy as np
rows = list(csv.DictReader(open(sys.argv[1])))
adm = [(float(r['t']), int(float(r['a']))) for r in rows if r['tag'] == 'scan_admit']
clr = [(float(r['t']), float(r['a'])) for r in rows if r['tag'] == 'clear']
t0 = adm[0][0]
for i in sorted(set(a for _, a in adm)):
    tt = np.array([t for t, a in adm if a == i])
    g = np.diff(tt)
    print('robot', i, 'n', len(tt), 'first %.1f last %.1f' % (tt[0] - t0, tt[-1] - t0), 'gap med %.2f p95 %.2f max %.2f' % (np.median(g), np.percentile(g, 95), g.max()))
c = np.array(clr)
print('clear n', len(c), 'age med %.2f p95 %.2f max %.2f' % (np.median(c[:, 1]), np.percentile(c[:, 1], 95), c[:, 1].max()))
big = c[c[:, 1] > 5]
print('clear events with age>5s: %d, time range %.1f..%.1f' % (len(big), (big[:, 0].min() - t0) if len(big) else 0, (big[:, 0].max() - t0) if len(big) else 0))
