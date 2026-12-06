import sys, time; sys.path.insert(0,'/home/user/cephalo-1/cephalo0/cosim')
from cs import world, fw
import numpy as np
w = world.World(aero=True, extra_mass_kg=0.25, record_every_us=10000, xml='/home/user/cephalo-1/cephalo0/cosim/snap/physics/mjcf/cephalo0_phys_cup.xml'); w.add_arm_extras()
p = w.p
w.extra['sel0'] = lambda w: w.p.sel_pos[0]; w.extra['sel2'] = lambda w: w.p.sel_pos[2]
for k in (0, 2):
    w.extra[f'bolt{k}'] = (lambda w, k=k: w.sens['lock'][f'a{k}.L2']['x_mm'])
    w.extra[f'lockbits{k}'] = (lambda w, k=k: w.lock_bits()[0])
w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
w.operator("CMD_PROP")
w.run(8.4, until=lambda w: w.fstate()==fw.SI['HOLD_FAULT'])
inf = w.fl.info(); print('t', w.t_us*1e-6, fw.STATES[w.fstate()], 'seq fail', fw.SEQ_FAIL[int(inf[4])], 'step', inf[5], 'state', inf[3])
A = w.array(); C = w.cols(); t = A[:,0]
for tt in np.arange(5.0, 10.3, 0.25):
    i = np.searchsorted(t, tt)
    print(f"{tt:5.2f} sel0={A[i,C.index('sel0')]:7.1f} sel2={A[i,C.index('sel2')]:7.1f} bolt0={A[i,C.index('bolt0')]:6.2f} bolt2={A[i,C.index('bolt2')]:6.2f} sw0={A[i,C.index('sw0')]:6.1f} sw2={A[i,C.index('sw2')]:6.1f} lock={int(A[i,C.index('lockbits0')]):3d} crank0={A[i,C.index('crank0')]:6.1f}")
print([ (k, w.devs[k][2].goal, w.devs[k][2].speed_reg, w.devs[k][2].acc) for k in ('a0.sel','a2.sel')])
print(w.sbus[(0,0)].log[-6:], w.sbus[(0,1)].log[-6:])
