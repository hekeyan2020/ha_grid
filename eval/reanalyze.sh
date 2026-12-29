#!/bin/bash
# reanalyze.sh <dataset> [run ...]   (all runs with grids.pkl if none given); R_u read from config args
W=${HAGRID_EVAL_ROOT:-$HOME/hagrid_eval}; E=$(cd "$(dirname "$0")" && pwd); source $E/env.sh
cd $E
DS=$1; shift
RUNS="$@"
[ -z "$RUNS" ] && RUNS=$(for d in $W/results/$DS/*/grids.pkl; do basename $(dirname $d); done)
for r in $RUNS; do
  RU=$(grep -o 'dynamic_update_radius:=[0-9.]*' $W/results/$DS/$r/config.txt | cut -d= -f2)
  python3 analyze.py $DS $W/results/$DS/$r ${RU:-3.0} > $W/results/$DS/$r/analyze.log 2>&1 &
  while [ $(jobs -r | wc -l) -ge 12 ]; do sleep 1; done
done
wait
python3 table.py $DS
