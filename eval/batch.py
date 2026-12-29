#!/usr/bin/env python3
"""Run a job list with bounded concurrency.  Job line: <dataset> <tag> [ENV=val ...] [launch_arg:=val ...]
usage: batch.py <jobfile> <parallel> [--skip-done]"""
import subprocess, sys, os, time, itertools
W = os.path.expanduser(os.environ.get('HAGRID_EVAL_ROOT', '~/hagrid_eval'))
E = os.path.dirname(os.path.abspath(__file__))
os.makedirs(os.path.join(W, 'logs'), exist_ok=True)
jobs = [l.split() for l in open(sys.argv[1]) if l.strip() and not l.startswith('#')]
par = int(sys.argv[2])
skip = '--skip-done' in sys.argv
ports = itertools.count(int(os.environ.get('PORT0', 12000)), 10)  # roscore -p N may also bind N+1
running = []
log = open(os.path.join(W, 'logs', os.path.basename(sys.argv[1]) + '.progress'), 'a')
for j in jobs:
    ds, tag, rest = j[0], j[1], j[2:]
    if skip and os.path.exists(os.path.join(W, 'results', ds, tag, 'grids.pkl')):
        continue
    while len(running) >= par:
        running = [p for p in running if p[0].poll() is None]
        time.sleep(2)
    env = dict(os.environ)
    args = []
    for a in rest:
        if ':=' in a:
            args.append(a)
        elif '=' in a:
            k, v = a.split('=', 1); env[k] = v
    if tag.startswith('bl_'):
        raise SystemExit('This release runs HA-Grid only; baseline job: %s' % tag)
    cmd = ['bash', os.path.join(E, 'run_hagrid.sh'), ds, tag, str(next(ports))] + args
    p = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    running.append((p, ds, tag))
    log.write('%s start %s %s\n' % (time.strftime('%H:%M:%S'), ds, tag)); log.flush()
for p, ds, tag in running:
    p.wait()
log.write('%s ALL_DONE\n' % time.strftime('%H:%M:%S')); log.flush()
