#!/bin/bash
# stage 6 lane 7f: after lane4f: the third gain candidate 0.35 / 0.14 with the final cross-feed (set midcmd)
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane4f.done ]; do sleep 5; done
./run_set.sh midcmd '{"ctrl":{"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.35,"kiv":0.14,"int_th_max":0.23}}}'
echo done > logs/lane7f.done
