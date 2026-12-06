#!/bin/bash
# stage 6 lane 1: aero sensitivity, closed loop (controller defaults of flight2/controller.py v3)
cd /home/user/cephalo-1/cephalo0/physics
for c in lift_slope_-20 cd0_+20 incidence_-3 incidence_+3 ground_effect_off lift_slope_+20 cd0_-20 wake_kappa_x1.3 wake_kappa_x0.7 inflow_none; do
  python3 run_sens.py $c > /dev/null 2>&1
done
echo done > logs/lane1.done
