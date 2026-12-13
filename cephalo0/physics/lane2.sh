#!/bin/bash
# stage 6 lane 2: seeds, S7, policies, sensor sweeps on the hover snapshot of set "prop" (final controller)
cd /home/user/cephalo-1/cephalo0/physics
CT='"KGYRO":1.0,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'
CFG="{\"ctrl\":{$CT}}"
./run_cases.sh final_seeds prop "$CFG" "seeds_takeoff,seeds_land_bare,seeds_land_cup"
./run_s7.sh final_s7 prop "$CFG" s7_faults.py f4_seeds
./run_s7.sh final_s7 prop "$CFG" s7_faults.py f3_seeds
./run_s7.sh final_pol prop "$CFG" s7_policy.py a,b,c1,c2,d A,B 1.0 1
./run_s7.sh final_pol prop "$CFG" s7_policy.py a,b A 0.5 1
./run_sweeps.sh prop "$CT" hold,impulse
echo done > logs/lane2.done
