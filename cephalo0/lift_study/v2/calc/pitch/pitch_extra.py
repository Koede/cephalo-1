# Extra: blade-to-blade tracking mismatch and thick-slab cd0 sensitivity. Hand calcs, reuses pitch_sweep model.
import math, runpy, io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    ps=runpy.run_path("pitch_sweep.py")
rotor=ps["rotor"]; Om=1744*2*math.pi/60
# isolated model rpm at 16 deg is 1831; use that rpm for the mismatch ratio
Om_iso=1831*2*math.pi/60
T16,_=rotor(16,Om_iso,"repo_plan"); T18,_=rotor(18,Om_iso,"repo_plan"); T14,_=rotor(14,Om_iso,"repo_plan")
dTb=(T18-T14)/4/2   # per blade per deg
print("rotor thrust at fixed rpm: 14/16/18 deg %.1f/%.1f/%.1f N -> per blade %.2f N per deg [calc]"%(T14,T16,T18,dTb))
for d in (1,2,3):
    print("  blade-to-blade mismatch %d deg: thrust offset %.1f N at r_cp 0.25 m -> 1P rotating moment %.2f N m (steer budget 0.06-0.13 [repo]) [calc]"%(d,dTb*d,dTb*d*0.25))
# slab cd0 sensitivity, 16 and 18 deg
src=open("pitch_sweep.py").read()
for cd0 in (0.06,0.08,0.12):
    s2=src.replace('a,a0,clmax,cd0,k=4.0,0.0,0.8,0.20,0.03','a,a0,clmax,cd0,k=4.0,0.0,0.8,%.2f,0.03'%cd0)
    with contextlib.redirect_stdout(io.StringIO()):
        g=runpy.run_path_dummy if False else None
    ns={}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(s2,"s2","exec"),ns)
    for th in (14,16,18):
        sc=ns["scaled"]("servo_slab",th)
        print("slab cd0 %.2f, %d deg: A %.0f rpm, Q %.2f N m (%.0f%% ESC), hover %.2f min, FM iso %.3f [calc, cd0 guessed]"%(cd0,th,sc[0],sc[2],sc[3],sc[5],sc[6]))
