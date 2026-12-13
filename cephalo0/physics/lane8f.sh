#!/bin/bash
# stage 6 lane 8f: after lane6f: hold 10 s FROM THE NOMINAL HOVER SNAPSHOT (no take-off) with one aero perturbation switched on at t = 0 (final controller).
# Separates the hover from the take-off in the aero sensitivity: the take-off cases of run_sens.py are lost in four of eight cases.
cd /home/user/cephalo-1/cephalo0/physics
while [ ! -f logs/lane6f.done ]; do sleep 5; done
CT='"KGYRO":1.0,"KGYRO_CMD":1,"GAINS":{"kith":0.5,"kiv":0.2,"int_th_max":0.23}'
h() { ./run_cases.sh sh_$1 cmdnom "{\"ctrl\":{$CT},\"aero\":$2}" hold; }
h slope_p20 '{"a_scale":1.2}'; h slope_m20 '{"a_scale":0.8}'
h cd0_p20 '{"cd0_scale":1.2}'; h cd0_m20 '{"cd0_scale":0.8}'
h inc_p3 '{"inc_offset_deg":3.0}'; h inc_m3 '{"inc_offset_deg":-3.0}'
h kappa_x0.7 '{"kappa":0.49}'; h kappa_x1.3 '{"kappa":0.91}'
echo done > logs/lane8f.done
