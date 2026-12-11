lg = w.fl.log()
for t, c, a in lg[-14:]:
    name = {1:'BOOT',2:'STATE',3:'FAULT',4:'REJECT',5:'SELFTEST',6:'CMD',7:'ARMSEQ',8:'VERSION',9:'CAL',10:'TRIM',11:'STEER',12:'BRAKE_HOLD',13:'ESC_SPEED'}.get(c, c)
    if c == 3: print(t, 'FAULT', fw.FAULTS[a >> 8], 'in state', fw.STATES[a & 255])
    elif c == 2: print(t, 'STATE', fw.STATES[a >> 8], '->', fw.STATES[a & 255])
    else: print(t, name, a)
print('pack', w.pack.v_term, w.pack_i, 'esc', [fw.ESC_STATES[int(e.telemetry()[0])] for e in w.esc], [hex(int(e.telemetry()[8])) for e in w.esc], [e.telemetry()[1] for e in w.esc], 'rpm', [x*9.55 for x in (w.truth()['wA'], w.truth()['wB'])])
print('esc tel', [e.telemetry() for e in w.esc])
a = w.array(); C = w.cols()
import numpy as np
t = a[:,0]
for tt in np.arange(15.9, 20.1, 0.25):
    i = np.searchsorted(t, tt); print(f"{tt:6.2f} {fw.STATES[int(a[i,1])]:12s} z={a[i,4]*1e3-150:6.1f} wA={a[i,7]*9.55:7.1f} wB={a[i,8]*9.55:7.1f} V={a[i,9]:5.2f} I={a[i,10]:5.1f} iqA={a[i,12]:6.1f} iqB={a[i,13]:6.1f} tqA={a[i,14]:5.2f} tqB={a[i,15]:5.2f}")
