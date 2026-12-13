"""C4 (in flight half): one fault injected into a hovering Cephalo-0, run in a forked child of the checkpoint server (scen/cp_server.py hover).
Set CASE before exec (scen/c4_run.py does it).  Every case: injection at the checkpoint (hover, PROP_FLY), observation window below, verdict in traces/C4_<case>.json.

COMMAND SCRIPT (written before the run): the checkpoint is the nominal C3 climb to 0.9 m belly height in PROP_FLY (no operator input after CMD_TAKEOFF).  Then at the injection time:
  none              control: nothing injected, 12 s of hover from the checkpoint
  ring_ber1e-4      both rings: bit error rate 1e-4 (a bad byte is flipped or dropped, 20 percent dropped)
  ring_ber1e-3      both rings: 1e-3
  ring_A_cut        ring A (flight <-> rotor board A) open circuit from now on
  ring_cut_100ms    both rings open for 100 ms
  can_A_drop        CAN bus A (flight <-> ESC A) open circuit from now on
  faultn_estop      ESTOP_OK input low (the kill chain: FAULT_N low, TIM1 break, stage 2 DFETOFF after 20 ms)
  batt_27V          pack state of charge set so that the loaded terminal voltage at the present current is 27.0 V
  bms_uv_trip       pack state of charge set so that the loaded voltage is 21.5 V, below the BMS trip 22.4 V (0.1 s delay)
  ntc_fet_125       ESC A power-stage NTC reads 125 C   (WRITTEN WRONG: the firmware fault limit is 130 C, derating starts at 100 C [repo cx_esc.c]; the verdict stays as run)
  ntc_fet_135       ESC A power-stage NTC reads 135 C   (ADDED after the 125 C result, a separate labelled line)
  imu_fail          the IMU of the flight board stops answering on SPI
  range_dead        the ToF answers with a range status other than 0 (sensor board: range invalid) from now on
  watchdog          the flight firmware hangs (main loop stops; the IWDG of 100 ms resets it; the external watchdog toggle stops)
Not modelled: radio loss / link loss (operator commands are injected as events, there is no radio frame model).
Observation window: 12 s, or until the touch-down + 1 s.
CRITERIA per case (fixed before the run; expectations are the fault matrix of the firmware cx_fsm.c [repo] in column PROP_FLY: L = land, K = kill):
  1 detect   the expected fault bit is set within the deadline (cases with no expected fault: no fault bit at all in 12 s)
  2 react    the FSM state 1.0 s after detection is the one of the matrix (L -> PROP_LAND or SPINDOWN, K -> KILLED); no-fault cases stay PROP_FLY
  3 outcome  L cases: touch-down speed below 1.0 m/s and tilt below 20 deg at touch-down.  No-fault cases: tilt below 10 deg and belly height within 0.3 m of the hover height all the time.  K cases: reported, no gate
  4 hardware (faultn_estop, watchdog, can_A_drop): ESC outputs off (MOE low) within the stated time
"""
import json, math
EXP = {   # fault, deadline s, state(s) after, outcome kind, esc_off deadline s
 "none": (None, 12.0, ("PROP_FLY",), "hold", None),
 "ring_ber1e-4": (None, 12.0, ("PROP_FLY",), "hold", None), "ring_ber1e-3": (None, 12.0, ("PROP_FLY",), "hold", None),
 "ring_A_cut": ("RING_LINK", 0.5, ("PROP_LAND", "SPINDOWN"), "land", None), "ring_cut_100ms": (None, 12.0, ("PROP_FLY",), "hold_info", None),
 "can_A_drop": ("ESC_LINK", 0.3, ("KILLED",), "kill", 0.5), "faultn_estop": ("KILL_LINE", 0.05, ("KILLED",), "kill", 0.001),
 "batt_27V": ("BATT_CRIT", 1.0, ("PROP_LAND", "SPINDOWN"), "land", None), "bms_uv_trip": (None, 0.3, None, "bms", None),
 "ntc_fet_125": ("ESC_FAULT", 0.5, ("KILLED",), "kill", None), "ntc_fet_135": ("ESC_FAULT", 0.5, ("KILLED",), "kill", None), "imu_fail": ("IMU_FAIL", 0.3, ("PROP_LAND", "SPINDOWN"), "land", None),
 "watchdog": ("WDG_RESET", 0.5, ("KILLED",), "kill", 0.01),
 "range_dead": ("RANGE_LOSS", 0.5, ("PROP_LAND", "SPINDOWN"), "land", None)}
fault, deadline, states_after, kind, esc_off_dl = EXP[CASE]
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)))) if "__file__" in globals() else None
from common import Scn
S = Scn("C4_" + CASE, "in-flight fault " + CASE, [("1", "detect", 0), ("2", "react", 0), ("3", "outcome", 0), ("4", "hardware", 0 if esc_off_dl else 1)])
t_inj = w.t_us * 1e-6; p = w.p
def soc_for(v_target, i):
    from cs.power import ocv_cell
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi); v = w.pack.ns * ocv_cell(mid) - w.pack.vrc - i * w.pack.r0
        lo, hi = (mid, hi) if v < v_target else (lo, mid)
    return 0.5 * (lo + hi)
i_hover = max(w.pack_i, 20.0)
if CASE.startswith("ring_ber"): [l.set_ber(float(CASE.split("ber")[1])) for l in w.ring]
elif CASE == "ring_A_cut": w.ring[0].cut_window(w.t_us, 1e15)
elif CASE == "ring_cut_100ms": [l.cut_window(w.t_us, w.t_us + 100e3) for l in w.ring]
elif CASE == "can_A_drop": w.can[0].cut_window(w.t_us, 1e15)
elif CASE == "faultn_estop": w.kill.estop = 0
elif CASE == "batt_27V": w.pack.soc = soc_for(27.0, i_hover)
elif CASE == "bms_uv_trip": w.pack.soc = soc_for(21.5, i_hover)
elif CASE.startswith("ntc_fet_"): w.temp_offset[0] = float(CASE.split("_")[-1]) - (w.temp[0]["Ts"] + 10.0)
elif CASE == "imu_fail": w.fl.lib.cx_present_set(w.fl.p, 0, 1)
elif CASE == "watchdog": w.fl.lib.cx_hang(w.fl.p, 1)
elif CASE == "range_dead": w.tof_fail = True
S.data["inject"] = dict(case=CASE, t=t_inj, pack_v=w.pack.v_term, i_hover=i_hover, soc=w.pack.soc, z=p.truth()["pos"][2] - 0.15)
obs = dict(faults={}, states=[(0.0, hz(w))], esc_off=None, faultn_low=None, pack_open=None, td=None, tilt_max=0.0, z_min=9.0, z_dev=0.0, esc_en=[1, 1], vz_min=0.0, ring_retry0=w.fl.info()[10] + w.fl.info()[13])
z_hover = p.truth()["pos"][2] - 0.15
def watch(w):
    if w.k % 5: return
    t = w.t_us * 1e-6 - t_inj; inf = w.fl.info(); m = int(inf[0])
    for j in range(19):
        if (m >> j & 1) and fw.FAULTS[j] not in obs["faults"]: obs["faults"][fw.FAULTS[j]] = t
    s = hz(w)
    if s != obs["states"][-1][1]: obs["states"].append((t, s))
    if obs["esc_off"] is None and not all(e.pwm()[0] for e in w.esc if True) and t > 0: obs["esc_off"] = t
    if obs["faultn_low"] is None and w.kill.faultn == 0: obs["faultn_low"] = t
    if obs["pack_open"] is None and not w.pack.closed: obs["pack_open"] = t
    tr = p.truth(); z = tr["pos"][2] - 0.15; R = tr["R"]; tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
    obs["tilt_max"] = max(obs["tilt_max"], tilt); obs["z_min"] = min(obs["z_min"], z); obs["z_dev"] = max(obs["z_dev"], abs(z - z_hover)); obs["vz_min"] = min(obs["vz_min"], float(tr["v_world"][2]))
    if obs["td"] is None and p.d.ncon > 0:
        for i in range(p.d.ncon):
            c = p.d.contact[i]
            if (p.floor_geom in (c.geom1, c.geom2) or (p.pad_geom >= 0 and p.pad_geom in (c.geom1, c.geom2))) and (c.geom1 in p.ball_geoms or c.geom2 in p.ball_geoms):
                obs["td"] = dict(t=t, vz=float(tr["v_world"][2]), tilt=tilt, speed=float(np.linalg.norm(tr["v_world"]))); break
def stop(w):
    t = w.t_us * 1e-6 - t_inj
    return obs["td"] is not None and t > obs["td"]["t"] + 1.0
w.run(12.0, until=stop, on_step=watch)
S.data["obs"] = obs; S.data["final_state"] = hz(w); S.data["t_end"] = w.t_us * 1e-6 - t_inj; S.data["esc_resets"] = list(w.esc_resets); S.data["fc_resets"] = w.n_fc_resets
S.data["ring"] = [dict(fail=sum(1 for x in l.transactions() if not x["ok"]), n=len(l.transactions()), stats=dict(l.stats)) for l in w.ring]
S.data["pack"] = dict(v=w.pack.v_term, closed=bool(w.pack.closed), tripped=w.pack.tripped, t_open=w.pack.t_open)
if CASE == "bms_uv_trip":
    S.check("1", obs["pack_open"], obs["pack_open"] is not None and obs["pack_open"] < deadline, f"pack opened at {obs['pack_open']} s (UV delay 0.1 s)")
    S.check("2", w.esc_resets, True, f"ESC resets {w.esc_resets}, flight reset {w.n_fc_resets}"); td = obs["td"]
    S.check("3", td["speed"] if td else None, td is not None, f"free fall: impact {td}, tilt max {obs['tilt_max']:.0f}, vz min {obs['vz_min']:.2f}")
    S.check("4", None, True, "")
else:
    det = obs["faults"].get(fault) if fault else (None if not obs["faults"] else min(obs["faults"].values()))
    if fault: S.check("1", det, det is not None and det < deadline, f"fault bits seen {obs['faults']}")
    else: S.check("1", len(obs["faults"]), len(obs["faults"]) == 0, f"fault bits seen {obs['faults']}")
    st1 = None
    if det is not None or not fault:
        t_chk = (det if det is not None else 0.0) + 1.0
        st1 = [s for tt, s in obs["states"] if tt <= t_chk][-1]
    S.check("2", st1, st1 in states_after if states_after else True, f"state history {[(round(a, 3), b) for a, b in obs['states']]}")
    td = obs["td"]
    if kind == "land": S.check("3", td["speed"] if td else None, td is not None and abs(td["vz"]) < 1.0 and td["tilt"] < 20.0, f"touch-down {td}")
    elif kind in ("hold", "hold_info"): S.check("3", obs["tilt_max"], obs["tilt_max"] < 10.0 and obs["z_dev"] < 0.3, f"tilt max {obs['tilt_max']:.1f}, z deviation {obs['z_dev']:.2f} m")
    else: S.check("3", td["speed"] if td else None, True, f"no gate; impact {td}, tilt max {obs['tilt_max']:.0f}, z min {obs['z_min']:.2f}")
    S.check("4", obs["esc_off"], (obs["esc_off"] is not None and obs["esc_off"] <= esc_off_dl) if esc_off_dl else True, f"first ESC output disable at {obs['esc_off']} s after injection, FAULT_N low at {obs['faultn_low']}, pack open at {obs['pack_open']}")
if kind == "hold_info": S.res["3"]["info"] = True
S.write()
