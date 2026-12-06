#!/bin/bash
# stage 6 lane 10f: cup take-off, 5 seeds, with the 0.35 / 0.14 gains and the final cross-feed (set midcmd), to compare with the delivered 0.5 / 0.2
cd /home/user/cephalo-1/cephalo0/physics
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.35,"kiv":0.14,"int_th_max":0.23}'
./run_cases.sh seeds_mid midcmd "{\"ctrl\":{$CT}}" "seeds_takeoff"
echo done > logs/lane10f.done
