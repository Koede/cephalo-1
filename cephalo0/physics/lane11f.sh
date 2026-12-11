#!/bin/bash
# stage 6 lane 11f: policy a (cut both) when the policy starts 0.2 s after the detection (the dwell of rule 4 of the spec on top of the 0.09 to 0.10 s of detection), 5 seeds, both rotors, 1.0 m
cd /home/user/cephalo-1/cephalo0/physics
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a A,B 1.0 1,2,3,4,5 0.2
echo done > logs/lane11f.done
