#!/bin/bash
# stage 6 lane 4f: after lane1e: v2 gains with the final cross-feed (set refcmd), then the three remaining aero cases with KGYRO_CMD 1
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane1e.done ]; do sleep 5; done
./run_set.sh refcmd '{"ctrl":{"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.25,"kiv":0.1,"int_th_max":0.06}}}'
for c in lift_slope_+20 cd0_-20 wake_kappa_x1.3; do SENS_TAG=_cmd python3 run_sens.py $c '{"KGYRO_CMD":1}' > /dev/null 2>&1; done
echo done > logs/lane4f.done
