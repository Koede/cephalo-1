#!/bin/bash
# Cephalo-0 legs-up study: run everything (about 6 min on 4 cores).  Reads ../rev6 only; writes only in this folder.
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
export REV6_DETENT="A:2:0.30:0.3:3,B:0:0.60:0.3:3,B:1:0.30:0.3:3,A:3:0.05:0.3:3,B:2:0.05:0.3:3"
mkdir -p results figures sim
python3 s1_geometry.py > results/s1_geometry.log 2>&1      # 45 s
python3 s1b_extra.py   > results/s1b_extra.log 2>&1        # 40 s
python3 s2_loads.py    > results/s2_loads.log 2>&1         # 20 s
# two MuJoCo jobs at most, each under 5 min (about 15 s per fraction)
python3 s3_swing_sweep.py 1.0,0.9,0.8 > sim/log_a.txt 2>&1 &
python3 s3_swing_sweep.py 0.6,0.4     > sim/log_b.txt 2>&1 &
wait
python3 figs.py                                           # 1 min
