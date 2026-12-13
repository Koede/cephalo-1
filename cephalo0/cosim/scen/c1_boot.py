"""C1  boot, self test, arm, ball-mode checks over the real buses.        python3 scen/c1_boot.py      (about 30 s)

COMMAND SCRIPT (written before the run, 2026-12-06):
  t = 0.0 s   power on (pack closed, SoC 0.90, firmware starts from reset, no operator input)
  t = 3.5 s   operator CMD_ARM              (flight_event, not a radio frame: the radio is not modelled)
  t = 8.0 s   operator CMD_DISARM
  t = 9.0 s   end
CRITERIA (fixed before the run; "info" = recorded, not a gate)
  C1-1  self test: all required bits set and state DISARMED before t = 3.0 s
  C1-2  after CMD_ARM the flight state is BALL within 0.5 s; FAULT_N high; both ESCs armed (not FAULT, not BREAK_HELD); ESC bridges still disabled (no drive without a spool request)
  C1-3  ring A and B: every master transaction answered (0 failed, 0 retries), 0 bad CRC frames, first reply byte within 400 us of the end of the request (the master timeout), bus load below 20 percent
  C1-4  CAN A and B: no bus-off, no queue overflow, worst queueing latency of a frame below 500 us, bus load below 25 percent, ESC telemetry frames arrive at 500 Hz +-2 percent
  C1-5  servo buses (4 rotor buses, steering bus): zero bad checksum; every addressed read/write/ping answered; bus load below 80 percent
  C1-6  lock sense in ball mode: the flight board sees the stow bit of all 4 arms set after arming
  C1-7  sensor link: 1 kHz +-2 percent, zero bad CRC, flight sensor fusion running (IMU ok)
  C1-8  flight control loop gap below 1.2 ms in BALL (world tick 50 us)
  C1-9  CMD_DISARM returns to DISARMED within 0.2 s and FAULT_N goes low (ESCs BREAK_HELD or WAIT_ARM, bridges off)
  C1-10 idle pack current below 1.0 A (info) and pack voltage 31.0 to 33.6 V
  C1-11 ADDED AFTER THE FIRST RUN (the first run missed a harness defect, found while debugging C3): the sensor board found IMU, flow sensor and ToF at boot (flags 15) and takes flow and ToF samples
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from cs import world, fw
import numpy as np

CR = [("C1-1", "self test all required bits, DISARMED before 3.0 s", 0), ("C1-2", "CMD_ARM -> BALL < 0.5 s, FAULT_N high, ESCs armed, bridges off", 0),
      ("C1-3", "ring: all answered, no retry, no bad CRC, first byte < 400 us, load < 20 %", 0), ("C1-4", "CAN: no bus-off, no overflow, latency < 500 us, load < 25 %, 500 Hz +-2 %", 0),
      ("C1-5", "servo buses: no bad checksum, all answered, load < 80 %", 0), ("C1-6", "stow lock bit of 4 arms seen by flight", 0), ("C1-7", "sensor link 1 kHz +-2 %, no bad CRC, IMU ok", 0),
      ("C1-8", "flight control loop gap < 1.2 ms in BALL", 0), ("C1-8b", "(ADDED after the result) control task gap at most 2.1 ms: the task period is 2 ms, so C1-8 at 1.2 ms was ill-posed (info)", 1), ("C1-9", "DISARM -> DISARMED < 0.2 s, FAULT_N low", 0), ("C1-10", "idle current < 1.0 A (info), pack 31.0 to 33.6 V", 1),
      ("C1-11", "sensor board found IMU, flow sensor and ToF at boot (flags 15), flow and ToF samples taken (ADDED after the first run, see changed)", 0)]

def main():
    S = Scn("C1_boot", "boot, self test, arm, ball-mode checks over the buses", CR)
    w = world.World(aero=False, seed=1); w.add_arm_extras()
    t_dis = None
    def cb(w):
        nonlocal t_dis
        if t_dis is None and w.fstate() == fw.SI["DISARMED"]: t_dis = w.t_us * 1e-6
    w.run(3.5, on_step=cb)
    st_bits = int(w.fl.telemetry()[19]); S.data["selftest_bits"] = st_bits; S.data["t_disarmed_s"] = t_dis
    S.check("C1-1", t_dis, t_dis is not None and t_dis < 3.0 and w.fstate() != fw.SI["BOOT"], f"selftest bits 0x{st_bits:x}")
    t_arm = w.t_us * 1e-6; w.operator("CMD_ARM"); t_ball = None
    def cb2(w):
        nonlocal t_ball
        if t_ball is None and w.fstate() == fw.SI["BALL"]: t_ball = w.t_us * 1e-6 - t_arm
    w.run(0.6, on_step=cb2)
    e_st = [fw.ESC_STATES[int(e.telemetry()[0])] for e in w.esc]; e_arm = [e.telemetry()[9] for e in w.esc]; en = [e.pwm()[0] for e in w.esc]
    S.data["esc_state_after_arm"] = e_st; S.data["faultn_after_arm"] = w.kill.faultn; S.data["esc_armed"] = e_arm; S.data["esc_pwm_en"] = en
    ok2 = t_ball is not None and t_ball < 0.5 and w.kill.faultn == 1 and all(s not in ("FAULT", "BREAK_HELD", "INIT") for s in e_st) and all(a == 1 for a in e_arm) and not any(en)
    S.check("C1-2", t_ball, ok2, f"ESC {e_st} armed {e_arm} pwm_en {en} FAULT_N {w.kill.faultn}")
    n0 = dict(tel=w.fl.info()[17], ctrl=w.fl.telemetry()[12]); t0 = w.t_us
    w.run(4.0)
    # ring
    inf = w.fl.info(); ringres = []
    ok3 = True
    for i in (0, 1):
        tr = w.ring[i].transactions(); n = len(tr); nok = sum(1 for x in tr if x["ok"]); lf = [x["lat_first"] for x in tr if x["ok"]]; ll = [x["lat_last"] for x in tr if x["ok"]]
        bad = w.ring[i].tr[0].bad + w.ring[i].tr[1].bad; ld = w.ring[i].load(w.t_us)
        ringres.append(dict(n=n, ok=nok, lat_first_max_us=max(lf), lat_last_max_us=max(ll), bad_crc=bad, load=ld, retry=inf[10 + 3 * i], fail=inf[11 + 3 * i]))
        ok3 &= (nok == n and bad == 0 and max(lf) <= 400 and ld < 0.20 and inf[10 + 3 * i] == 0 and inf[11 + 3 * i] == 0)
    S.data["ring"] = ringres; S.check("C1-3", ringres[0]["lat_first_max_us"], ok3, str([(r["n"], r["ok"], r["lat_first_max_us"], r["lat_last_max_us"], round(r["load"], 3), r["retry"], r["fail"]) for r in ringres]))
    # CAN
    canres = []; ok4 = True
    for i in (0, 1):
        c = w.can[i]; lat = c.stats["lat"][0] + c.stats["lat"][1]; fr = c.stats["frames"]; ld = c.load(w.t_us)
        canres.append(dict(frames=fr, bus_off=c.stats["bus_off"], overflow=c.stats["overflow"], lat_max_us=max(lat), load=ld, arb_lost=c.stats["arb_lost"]))
        ok4 &= (sum(c.stats["bus_off"]) == 0 and sum(c.stats["overflow"]) == 0 and max(lat) < 500 and ld < 0.25)
    dt = (w.t_us - t0) * 1e-6; tel_rate = (w.fl.info()[17] - n0["tel"]) / dt / 2.0
    S.data["can"] = canres; S.data["telem_rate_hz_per_esc"] = tel_rate
    ok4 &= abs(tel_rate - 500.0) < 10.0
    S.check("C1-4", tel_rate, ok4, str([(r["frames"], round(r["load"], 3), r["lat_max_us"]) for r in canres]))
    # servo buses
    ok5 = True; sres = {}
    for nm, b in list(w.sbus.items()) + [("steer", w.steer_bus)]:
        st = b.stats; asked = st["reads"] + st["writes"] + st["pings"]; sres[str(nm)] = dict(stats=dict(st), load=b.load(w.t_us), replies=st["replies"], asked=asked)
        ok5 &= (st["bad_cksum"] == 0 and st["replies"] == asked and b.load(w.t_us) < 0.8)
    S.data["servo_buses"] = sres; S.check("C1-5", max(v["load"] for v in sres.values()), ok5, str({k: (v["asked"], v["replies"], round(v["load"], 2)) for k, v in sres.items()}))
    lm = w.lock_bits(); arms_at = w.fl.info()[2]
    S.data["lock_bits"] = lm; S.data["arms_at"] = arms_at
    S.check("C1-6", str(lm), all((lm[r] & 0b001001) == 0b001001 for r in (0, 1)), f"lock bits {lm}, flight arms_at {arms_at}")
    fr = [f for f in w.slink.tr[0].frames]; ts = np.array([f["t0"] for f in fr]); rate = 1e6 / np.median(np.diff(ts)) if len(ts) > 3 else 0
    S.data["sensor_rate_hz"] = rate
    S.check("C1-7", rate, abs(rate - 1000) < 20 and w.slink.tr[0].bad == 0 and w.fl.telemetry()[14] > 0.5, f"{len(fr)} frames, bad {w.slink.tr[0].bad}, imu_ok {w.fl.telemetry()[14]}")
    gap = w.fl.telemetry()[13]; S.data["max_ctrl_gap_us"] = gap
    S.check("C1-8", gap, gap < 1200, f"max gap {gap} us, n_ctrl {w.fl.telemetry()[12]}")
    S.check("C1-8b", gap, gap <= 2100, f"max gap {gap} us against the 2 ms task period; recorded as a separate labelled line, C1-8 keeps its original verdict")
    S.changed.append("C1-8 (gap < 1.2 ms) was written against a 2 ms task period and cannot pass; the verdict FAIL stays.  C1-8b (info only, gap <= 2.1 ms) added after the result.")
    i_idle = w.pack_i; vp = w.pack.v_term
    w.operator("CMD_DISARM"); t_d = w.t_us; td = None
    def cb3(w):
        nonlocal td
        if td is None and w.fstate() == fw.SI["DISARMED"]: td = (w.t_us - t_d) * 1e-6
    w.run(0.6, on_step=cb3)
    e_st2 = [fw.ESC_STATES[int(e.telemetry()[0])] for e in w.esc]
    S.check("C1-9", td, td is not None and td < 0.2 and w.kill.faultn == 0, f"ESC {e_st2}, FAULT_N {w.kill.faultn}")
    S.check("C1-10", i_idle, 31.0 <= vp <= 33.6, f"I {i_idle:.3f} A, V {vp:.2f} V")
    S.data["wall_s_per_sim_s"] = w.wall / (w.t_us * 1e-6); S.data["trace_hash"] = w.trace_hash(); w.save("C1_boot")
    sb = [int(x) for x in w.sb.telemetry()[:10]]; S.data["sboard_tel"] = sb
    S.check("C1-11", sb[0], sb[0] == 15 and sb[5] > 100 and sb[7] > 100, f"sensor board flags {sb[0]} (1 IMU, 2 flow, 4 ToF, 8 stream), n_flow {sb[5]}, n_flow_bad {sb[6]}, n_tof {sb[7]}, n_tof_bad {sb[8]}")
    S.changed.append("C1-11 added after the first run: in the first runs the sensor board never found its flow sensor and ToF at boot (the harness created the devices after the firmware init), so no range or flow ever reached the flight board; found in C3 debugging, fixed in csrc/cosim_api.c")
    S.write()
    return S

if __name__ == "__main__": main()
