import sys, time; sys.path.insert(0,'/home/user/cephalo-1/cephalo0/cosim')
from cs import world, fw
import numpy as np
w = world.World(aero=False, extra_mass_kg=0.25); w.add_arm_extras()
w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
w.operator("CMD_LEGS")
nxt=[0]
def cb(w):
    if w.t_us*1e-6 >= nxt[0]:
        nxt[0]+=0.5
        inf=w.fl.info(); a=w.rec[-1]
        sw=[w.swing_deg(k) for k in range(4)]
        print(f"t={w.t_us*1e-6:.2f} {fw.STATES[w.fstate()]} seq={inf[3]:.0f} step={inf[5]:.0f} z={w.truth()['pos'][2]*1e3-150:.1f}mm tilt={a[6]:.1f} sw={[round(x,1) for x in sw]} crank={[round(w.sens['servo'][f'a{k}.crank']['pos_deg'],1) for k in range(4)]} ft={[round(x,1) for x in w.p.foot_forces()]}", flush=True)
w.run(30, until=lambda w: w.fstate() in (fw.SI['LEGS'],fw.SI['HOLD_FAULT']), on_step=cb)
lm = w.lock_bits(); print('lock bits', lm, 'rstat', [ [hex(x) for x in w.fl.info()[:3]] ])
print('state', fw.STATES[w.fstate()], w.fl.log()[-6:])
