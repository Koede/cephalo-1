#!/bin/bash
# one controller set of the stage 6 campaign:  ./run_set.sh NAME 'CX_CFG json' [skip_takeoff]
cd /home/user/cephalo-1/cephalo0/physics
NAME=$1; CFG=$2
export CX_OUTDIR=ctl/$NAME CX_TAG="" CX_CFG="$CFG" PAD=cup SNAP_HOV=snap_hover.pkl TAG=_cup
mkdir -p out/ctl/$NAME traces/ctl/$NAME
if [ -z "$3" ]; then python3 s4_hover.py takeoff > logs/set_${NAME}_takeoff.log 2>&1; fi
python3 s4_hover.py hold,impulse,yaw,draught1,cg,cg3,landing > logs/set_${NAME}_cases.log 2>&1
