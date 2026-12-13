#!/bin/bash
# Run every avionics sim.  Heavy sims (S-A1, S-A3) run one after the other; about 6 minutes in total.
cd "$(dirname "$0")"
for s in s_a4_kill s_a2_adc s_a5_imu_noise s_imu_mount s_a3_buses s_a1_power; do
  echo "== $s"; python3 $s.py | grep -E "^\[|FAIL"
done
