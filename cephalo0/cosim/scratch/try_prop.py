import sys, time; sys.path.insert(0,'/home/user/cephalo-1/cephalo0/cosim')
from cs import world, fw
import numpy as np
w = world.World(aero=True, extra_mass_kg=0.25, record_every_us=10000, xml='/home/user/cephalo-1/cephalo0/cosim/snap/physics/mjcf/cephalo0_phys_cup.xml'); w.add_arm_extras()
w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
w.operator("CMD_PROP")
nxt=[0]; t0=time.time()
def cb(w):
    if w.t_us*1e-6 >= nxt[0]:
        nxt[0]+=1.0
        inf=w.fl.info(); a=w.rec[-1]; pr=inf
        print(f"t={w.t_us*1e-6:.2f} {fw.STATES[w.fstate()]} seq={inf[3]:.0f} step={inf[5]:.0f} fail={fw.SEQ_FAIL[int(inf[4])]} wA={a[7]*9.549:.0f} wB={a[8]*9.549:.0f}rpm V={a[9]:.2f} I={a[10]:.1f} tqA={a[14]:.2f} tqB={a[15]:.2f} esc={[fw.ESC_STATES[int(e.telemetry()[0])] for e in w.esc]} sw={[round(w.swing_deg(k)) for k in range(4)]} wall={time.time()-t0:.0f}", flush=True)
w.run(90, until=lambda w: w.fstate() in (fw.SI['PROP_READY'],fw.SI['HOLD_FAULT'],fw.SI['KILLED']), on_step=cb)
print('state', fw.STATES[w.fstate()], w.fl.log()[-8:], w.events[:10])
