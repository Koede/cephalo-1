#!/bin/bash
# stage 6 lane 1d: nominal set with the commanded-speed cross-feed, remaining aero cases, sensor sweeps
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f "out/sens_cmd/lift_slope_-20/S4_takeoff_cup.json" ]; do sleep 5; done
./run_set.sh cmdnom '{"ctrl":{"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}}}'
for c in incidence_+3 ground_effect_off wake_kappa_x0.7; do python3 run_sens.py $c > /dev/null 2>&1; done
CT='"KGYRO":1.0,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'
sed -i '/^\.\/run_cases.sh sw_all/d' run_sweeps.sh
./run_sweeps.sh prop "$CT" hold,impulse
echo done > logs/lane1d.done
