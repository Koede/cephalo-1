import sys, time; sys.path.insert(0,'/home/user/cephalo-1/cephalo0/cosim')
from cs import world, fw
import numpy as np
w = world.World(aero=False, extra_mass_kg=0.25)
w.run(1.5)
print('state', fw.STATES[w.fstate()])
w.operator("CMD_ARM"); w.run(0.5); print('state', fw.STATES[w.fstate()], flush=True)
w.operator("CMD_LEGS")
last=-1
def cb(w):
    global last
    s=w.fstate(); inf=w.fl.info()
    key=(s,int(inf[3]),int(inf[4]),int(inf[5]))
    if key!=last:
        last=key; print(f"t={w.t_us*1e-6:.3f} state={fw.STATES[s]} sq_state={inf[3]} fail={fw.SEQ_FAIL[int(inf[4])]} step={inf[5]} z={w.truth()['pos'][2]*1e3:.1f}", flush=True)
t0=time.time()
w.run(50, until=lambda w: w.fstate() in (fw.SI['LEGS'],fw.SI['HOLD_FAULT']), on_step=cb)
print('wall', time.time()-t0, 'state', fw.STATES[w.fstate()])
a=w.array()
print('z end mm', a[-1,4]*1e3, 'tilt', a[:,6].max())
print('servo stats', {k:(b.stats['pkts'],b.stats['replies'],b.stats['bad_cksum']) for k,b in w.sbus.items()})
print('ring stats', [ (l.stats, l.load(w.t_us)) for l in w.ring])
