#!/bin/bash
# stage 6 lane 6f: after lane5f: ESC-loss policies on the hover snapshot of the set cmdnom (final controller).
# a, b, d on both rotors with 5 seeds at 1.0 m; c1, c2 on rotor A, one seed; a, b, d at 0.5 m on rotor A, one seed
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane5f.done ]; do sleep 5; done
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,c1,c2,d A 1.0 1
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,d B 1.0 1
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,d A 0.5 1
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,d A,B 1.0 2,3,4,5
echo done > logs/lane6f.done
