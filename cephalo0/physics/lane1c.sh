#!/bin/bash
# stage 6 lane 1c: commanded-speed cross-feed variant on the two failed aero cases, then the remaining aero cases, policies, sweeps
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f "out/sens/incidence_-3/S4_takeoff_cup.json" ]; do sleep 5; done
for c in cd0_+20 lift_slope_-20; do SENS_TAG=_cmd python3 run_sens.py $c '{"KGYRO_CMD":1}' > /dev/null 2>&1; done
for c in incidence_+3 ground_effect_off wake_kappa_x0.7; do python3 run_sens.py $c > /dev/null 2>&1; done
CT='"KGYRO":1.0,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_s7.sh final_pol prop "$CFG" s7_policy.py a,b,c1,c2,d A 1.0 1
./run_s7.sh final_pol prop "$CFG" s7_policy.py a,b,d B 1.0 1
./run_s7.sh final_pol prop "$CFG" s7_policy.py a,b A 0.5 1
sed -i '/^\.\/run_cases.sh sw_all/d' run_sweeps.sh
./run_sweeps.sh prop "$CT" hold,impulse
echo done > logs/lane1c.done
