"""Re-run of design2 S3 spool-up (rotor spin-up from rest to hover, both ESCs, BMS board, harness, motors, ngspice) with other pack parameters.
Own driver: imports design2/sims/flight_sims.py unchanged and changes only K.PACK_CELL (per-cell R0 and capacity) in-process; writes only here.
Pack total resistance 8 * (R0 + R1): design 40 mohm; here 30, 60, 80 mohm; and 85 percent capacity (CAPAH 2.3).  SOC 0.90 and 0.15.
Criteria of design2 S3: bus never below 26.4 V (flight cut-off), modulation <= 1.0, both rotors reach 95 percent of hover speed within 4 s, pack peak <= 65 A.
Run: PYTHONDONTWRITEBYTECODE=1 python3 rev_spoolup_pack.py R_total_mohm soc0 capah"""
import sys, os, json, time
D2 = "/home/user/cephalo-1/cephalo0/electronics/design2"
sys.path.insert(0, D2); sys.path.insert(0, D2 + "/sims")
os.chdir("/home/user/cephalo-1/cephalo0/review_mech_elec")
import flight_sims as fs
from plant import K
Rtot = float(sys.argv[1]) / 1e3; soc0 = float(sys.argv[2]); cap = float(sys.argv[3])
per = Rtot / 8.0
K.PACK_CELL["R0"] = per * 0.7; K.PACK_CELL["R1"] = per * 0.3; K.PACK_CELL["CAPAH"] = cap
t0 = time.time()
a, res, rows = fs.s3(soc0=soc0, tag="rev", t_end=4.0)
res.update(R_total_mohm=Rtot * 1e3, capah=cap, wall_s=round(time.time() - t0))
print(json.dumps(res))
open(f"rev_spoolup_R{int(Rtot*1e3)}_soc{int(soc0*100)}_cap{cap}.json", "w").write(json.dumps(res, indent=1))
