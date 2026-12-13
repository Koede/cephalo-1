#!/bin/bash
# stage 6: S7 scenarios on the hover snapshot of a set:  ./run_s7.sh OUTNAME SNAPSET 'CX_CFG json' "script args"   e.g. "s7_faults.py f3_seeds"  or  "s7_policy.py a,b A 1.0 1,2,3"
cd /home/user/cephalo-1/cephalo0/physics
NAME=$1; SNAPSET=$2; CFG=$3; shift 3
export CX_OUTDIR=ctl/$NAME CX_TAG="" CX_CFG="$CFG" PAD=cup SNAP_HOV=/home/user/cephalo-1/cephalo0/physics/traces/ctl/$SNAPSET/snap_hover.pkl TAG=_cup
mkdir -p out/ctl/$NAME traces/ctl/$NAME
python3 $@ > logs/s7_${NAME}_$(echo $1 | tr -c 'a-z0-9_\n' '_').log 2>&1
