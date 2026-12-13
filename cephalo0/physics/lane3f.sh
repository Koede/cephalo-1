#!/bin/bash
# STOPPED by hand after its first calls: the impact speed in s7_policy.py was read one record too late (wrong sign and size). Fixed, results discarded, replaced by lane6f.sh. logs/lane3f.done was written by hand so that lane5f could start.
# stage 6 lane 3f: after lane2e: the ESC-loss policies on the hover snapshot of the set cmdnom (final controller)
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane2e.done ]; do sleep 5; done
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'; CFG="{\"ctrl\":{$CT}}"
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,c1,c2,d A 1.0 1
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b,d B 1.0 1
./run_s7.sh final_pol cmdnom "$CFG" s7_policy.py a,b A 0.5 1
echo done > logs/lane3f.done
