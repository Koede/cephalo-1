#!/bin/bash
# stage 6: scenario cases with a hover snapshot made by another set:  ./run_cases.sh OUTNAME SNAPSET 'CX_CFG json' cases
#   results in out/ctl/OUTNAME, traces in traces/ctl/OUTNAME, hover snapshot from traces/ctl/SNAPSET/snap_hover.pkl
cd /home/user/cephalo-1/cephalo0/physics
NAME=$1; SNAPSET=$2; CFG=$3; CASES=$4
export CX_OUTDIR=ctl/$NAME CX_TAG="" CX_CFG="$CFG" PAD=cup SNAP_HOV=/home/user/cephalo-1/cephalo0/physics/traces/ctl/$SNAPSET/snap_hover.pkl TAG=_cup
mkdir -p out/ctl/$NAME traces/ctl/$NAME
python3 s4_hover.py $CASES > logs/cases_${NAME}.log 2>&1
