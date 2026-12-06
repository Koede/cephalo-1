#!/bin/bash
# stage 6 lane 2e (final controller: v3 gains, KGYRO_CMD 1): seeds, then S7 seeds, on the hover snapshot of the set cmdnom
cd /home/user/cephalo-1/cephalo0/physics
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_cases.sh final_seeds cmdnom "$CFG" "seeds_takeoff,seeds_land_bare,seeds_land_cup"
./run_s7.sh final_s7 cmdnom "$CFG" s7_faults.py f4_seeds
./run_s7.sh final_s7 cmdnom "$CFG" s7_faults.py f3_seeds
echo done > logs/lane2e.done
