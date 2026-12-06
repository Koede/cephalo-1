import sys, time; sys.path.insert(0,'/home/user/cephalo-1/cephalo0/cosim')
from cs import world, fw
import numpy as np
w = world.World(aero=True, extra_mass_kg=0.25, record_every_us=10000, xml='/home/user/cephalo-1/cephalo0/cosim/snap/physics/mjcf/cephalo0_phys_cup.xml'); w.add_arm_extras()
w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
w.operator("CMD_PROP")
w.run(8.4, until=lambda w: w.fstate()==fw.SI['HOLD_FAULT'])
print('t', w.t_us*1e-6, fw.STATES[w.fstate()])
for i in (0,1):
    tr = w.ring[i].transactions(); bad=[x for x in tr if not x['ok']]
    print('ring', i, 'n', len(tr), 'failed', len(bad), [ (round(x['t']*1e-6,4), x['cmd'], x['seq']) for x in bad[:12]])
    print('  stats', w.ring[i].stats, 'link', w.fl.info()[15+i], 'retry', w.fl.info()[10+3*i], 'fail', w.fl.info()[11+3*i])
    lat=[x['lat_last'] for x in tr if x['ok']]; print('  lat_last max', max(lat), 'lat_first max', max(x['lat_first'] for x in tr if x['ok']))
print('rotor tel', [r.telemetry() for r in w.ro])
print('uart stats flight ring', [w.fl.uart_stats(u) for u in (0,1)])
print('uart stats rotor', [w.ro[r].uart_stats(0) for r in (0,1)])
print('sbus stats', {k:(b.stats, round(b.load(w.t_us),2)) for k,b in w.sbus.items()})
print('log', w.fl.log()[-6:])
print('events', w.events)
# commands in flight around failure
