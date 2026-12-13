#!/bin/bash
# stage 6 lane 5f: after lane3f: sensor sweeps, all three together and the next step up (IMU x4, flow delay x4), final controller, hold and tap
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane3f.done ]; do sleep 5; done
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'
./run_cases.sh sw_all cmdnom "{\"ctrl\":{$CT},\"sensor\":{\"gyro_noise\":2.0,\"accel_noise\":2.0,\"flow_delay_n\":4,\"range_drop\":0.1,\"range_burst\":[2.0,0.3]}}" hold,impulse
./run_cases.sh sw_imu4 cmdnom "{\"ctrl\":{$CT},\"sensor\":{\"gyro_noise\":4.0,\"accel_noise\":4.0}}" hold,impulse
./run_cases.sh sw_flow4 cmdnom "{\"ctrl\":{$CT},\"sensor\":{\"flow_delay_n\":8}}" hold,impulse
echo done > logs/lane5f.done
