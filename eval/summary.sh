#!/bin/bash
W=${HAGRID_EVAL_ROOT:-$HOME/hagrid_eval}; E=$(cd "$(dirname "$0")" && pwd); source $E/env.sh
cd $E && python3 summary.py
