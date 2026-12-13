#!/bin/bash
# stage 6 lane 2b: S7 seeds after the seed cases of lane 2
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f "out/ctl/final_seeds/S4_seeds_land_cup.json" ]; do sleep 5; done
CT='"KGYRO":1.0,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_s7.sh final_s7 prop "$CFG" s7_faults.py f4_seeds
./run_s7.sh final_s7 prop "$CFG" s7_faults.py f3_seeds
echo done > logs/lane2b.done
