#!/bin/bash
# stage 6 sensor sweeps with the chosen controller:  ./run_sweeps.sh SNAPSET 'ctrl json fragment, e.g. "KGYRO":1.0,"GAINS":{...}'
cd /home/user/cephalo-1/cephalo0/physics
SNAP=$1; CT=$2; CASES=${3:-hold,impulse,draught1}
./run_cases.sh sw_imu2 $SNAP "{\"ctrl\":{$CT},\"sensor\":{\"gyro_noise\":2.0,\"accel_noise\":2.0}}" $CASES
./run_cases.sh sw_flow2 $SNAP "{\"ctrl\":{$CT},\"sensor\":{\"flow_delay_n\":4}}" $CASES
./run_cases.sh sw_rdrop $SNAP "{\"ctrl\":{$CT},\"sensor\":{\"range_drop\":0.1,\"range_burst\":[2.0,0.3]}}" $CASES
