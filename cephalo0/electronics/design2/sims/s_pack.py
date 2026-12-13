"""S-PACK (new in design2): pack resistance 30 to 60 mohm at 58 A: loaded voltage, warning and BMS trip margins, land-by voltage and hover time.  python3 s_pack.py   (Python only, about 1 s)

Model (fidelity): DC pack = 8 cells in series, cell open-circuit voltage from the repo OCV table (electronics/lib/models/battery.lib, via common.py), pack resistance R (series, DC, the R1 C1 polarisation branch of the
LIPACK model is folded into R: its DC value is R0 + R1 = 5 mohm per cell = 40 mohm for 8 cells), capacity 2.7 Ah.  The load is a constant POWER at the ESC bus (1255 W at hover [repo body_spec]; 58 A is the peak bus current
[task]), so I = (V0 - sqrt(V0^2 - 4 R P)) / (2 R) and the energy drawn from the cell is the integral of V0 I.  No temperature, no ageing, no rate effect on capacity, no cell spread (all cells equal): the BMS UV trip is
therefore at the same instant for all cells; a real weakest cell trips earlier.
Warning: the power-board comparator U9: falling 27.04 V, rising 28.04 V [calc from the E96 resistors in boards/power/circuit.py], measured at the power-board bus node (pack voltage minus the BMS and fuse drops, here 2 mohm
[assumed]).  BMS trip: UVC 2.8 V per cell loaded, 0.1 s [assumed, boards/bms/circuit.py parameters].
"""
import numpy as np

from common_sim import *               # noqa: F401,F403
import common as C

P_HOVER = float(C.BODY["pack"]["hover_electrical_W"])      # 1254.9 W [repo]
Q_AH = float(C.BODY["pack"]["cap_Ah"])
NS = C.CELLS_S
I_PEAK = 58.0                                              # A bus peak [task]
V_WARN_FALL, V_WARN_RISE = 27.04, 28.04                    # [calc] boards/power/circuit.py U9 network
V_LAND_BY_FW = float(C.BODY["power"]["pack"]["land_by_V"]) if "power" in C.BODY else 27.0
UVC_CELL = 2.8                                              # V per cell loaded [assumed]
R_PATH = 2e-3                                               # ohm BMS discharge FETs + fuse + connectors between the pack terminal and the power-board comparator [assumed]
R_LIST = (0.030, 0.040, 0.050, 0.060)


def v0(soc):
    return NS * C.ocv_cell(soc)


def current_for_power(v_oc, r, p):
    disc = v_oc * v_oc - 4 * r * p
    return (v_oc - np.sqrt(disc)) / (2 * r) if disc > 0 else float("nan")


def run_hover(r, p=P_HOVER, soc0=1.0, dt=0.5, v_warn=V_WARN_FALL):
    """Constant power hover from soc0 until the first of: warning (falling 27.04 V at the power board), BMS trip (cell below 2.8 V loaded), empty.  Returns times (s) and states."""
    soc, t, e_wh = soc0, 0.0, 0.0
    ev = {}
    while soc > 0.0 and t < 3600:
        vo = v0(soc)
        i = current_for_power(vo, r, p)
        if not np.isfinite(i):
            ev.setdefault("power_not_deliverable_s", t)
            break
        vt = vo - i * r                                    # pack terminal voltage (loaded)
        vb = vt - i * R_PATH                               # at the power-board comparator
        if "warn_s" not in ev and vb < v_warn:
            ev.update(warn_s=t, warn_soc=soc, warn_i=i, warn_vb=vb, warn_wh=e_wh)
        if "trip_s" not in ev and vt / NS < UVC_CELL:
            ev.update(trip_s=t, trip_soc=soc, trip_i=i, trip_vt=vt, trip_wh=e_wh)
        if "trip_s" in ev:
            break
        e_wh += vo * i * dt / 3600.0
        soc -= i * dt / (Q_AH * 3600.0)
        t += dt
    ev["end_s"] = t
    ev["end_soc"] = soc
    ev["limit_s"] = ev.get("trip_s", t)                      # the BMS trip, or the empty pack when the model reaches SOC 0 first (the OCV table ends at 3.0 V per cell)
    ev["limit_is"] = "BMS trip" if "trip_s" in ev else "empty pack (no trip before SOC 0)"
    return ev


def threshold_for_margin(r, margin_s, p=P_HOVER):
    """Highest-margin-first search: the lowest warning voltage (at the power board, falling) that leaves at least margin_s to the trip or empty at hover."""
    lo, hi = 24.0, 33.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        ev = run_hover(r, p, v_warn=mid, dt=0.25)
        ok = ("warn_s" in ev) and (ev["limit_s"] - ev["warn_s"] >= margin_s)
        lo, hi = (lo, mid) if ok else (mid, hi)
    return hi


def main():
    res, crit = {}, []
    rows = []
    for r in R_LIST:
        row = dict(R_mohm=r * 1e3)
        for soc in (1.0, 0.9, 0.5, 0.25, 0.10):
            vo = v0(soc)
            row[f"V_loaded_58A_soc{int(soc * 100)}"] = vo - I_PEAK * r
        row["sag_58A_V"] = I_PEAK * r
        row["sag_58A_V_per_cell"] = I_PEAK * r / NS
        ev = run_hover(r)
        row.update({k: v for k, v in ev.items()})
        row["hover_min_to_warning"] = ev.get("warn_s", float("nan")) / 60.0
        row["hover_min_to_trip_or_empty"] = ev["limit_s"] / 60.0
        row["limit_is"] = ev["limit_is"]
        row["warning_to_trip_s"] = ev["limit_s"] - ev.get("warn_s", float("nan"))
        row["energy_Wh_at_warning"] = ev.get("warn_wh", float("nan"))
        row["energy_Wh_left_at_warning"] = float(Q_AH * np.mean([v0(ev["warn_soc"]), v0(0.0)]) * ev["warn_soc"]) if "warn_soc" in ev else float("nan")   # trapezoid of OCV between the warning SOC and 0, no sag
        row["warn_threshold_V_for_60s_margin"] = threshold_for_margin(r, 60.0)
        # 58 A transient on top of hover: extra sag and the hysteresis of the warning comparator
        row["extra_sag_hover_to_58A_V"] = (I_PEAK - ev.get("warn_i", 42.4)) * (r + R_PATH)
        row["hysteresis_margin_V"] = (V_WARN_RISE - V_WARN_FALL) - row["extra_sag_hover_to_58A_V"]
        # trigger error if the firmware compensates IR with the assumed 40 mohm while the true pack is r: loaded land-by at 27 V
        # soc at which the loaded bus passes 27.0 V at hover current
        rows.append(row)
        res[f"R_{int(r * 1e3)}mohm"] = row
    # the stage 3/4 number: usable energy 63.9 Wh = 80 percent of 79.9 Wh -> 3.06 min [repo]
    res["stage34_hover_min"] = float(C.BODY["pack"]["hover_min"])
    res["stage34_usable_Wh"] = float(C.BODY["pack"]["usable_Wh"])
    # firmware land-by criterion in the loaded voltage versus a fixed-R compensation
    comp = []
    for r_true in R_LIST:
        ev = run_hover(r_true)
        soc_w = ev.get("warn_soc", float("nan"))
        i = ev.get("warn_i", float("nan"))
        v_oc_est = ev.get("warn_vb", float("nan")) + i * (0.040 + R_PATH)      # estimate with the assumed 40 mohm
        v_oc_true = v0(soc_w)
        comp.append(dict(R_true_mohm=r_true * 1e3, soc_at_warning=soc_w, ocv_true_V=v_oc_true, ocv_estimated_with_40mohm_V=v_oc_est, ocv_error_V=v_oc_est - v_oc_true))
    res["ir_compensation_error"] = comp
    res["proposed_warning_threshold_V_for_60s_at_every_R"] = max(res[f"R_{int(r * 1e3)}mohm"]["warn_threshold_V_for_60s_margin"] for r in R_LIST)
    for r in R_LIST:
        row = res[f"R_{int(r * 1e3)}mohm"]
        crit.append((f"R {int(r * 1e3)} mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover", "warn_s" in row and row["warn_s"] < row["limit_s"]))
        crit.append((f"R {int(r * 1e3)} mohm: warning to trip at least 60 s at hover (landing time [assumed])", row["warning_to_trip_s"] >= 60.0))
        crit.append((f"R {int(r * 1e3)} mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag)", row["hysteresis_margin_V"] > 0.0))
        crit.append((f"R {int(r * 1e3)} mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor", row["V_loaded_58A_soc100"] > 24.0))
    style()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    socs = np.linspace(1.0, 0.0, 200)
    for r in R_LIST:
        vt = []
        for s in socs:
            vo = v0(s)
            i = current_for_power(vo, r, P_HOVER)
            vt.append(vo - i * r if np.isfinite(i) else np.nan)
        ax[0].plot(socs * 100, vt, label=f"{int(r * 1e3)} mohm")
    ax[0].axhline(V_WARN_FALL, color="k", ls="--", lw=0.8); ax[0].text(2, V_WARN_FALL + 0.2, "warning 27.04 V", fontsize=7)
    ax[0].axhline(NS * UVC_CELL, color="r", ls="--", lw=0.8); ax[0].text(2, NS * UVC_CELL + 0.2, "BMS trip 22.4 V per pack (2.8 V per cell, loaded)", fontsize=7)
    ax[0].invert_xaxis(); ax[0].set_xlabel("state of charge (percent)"); ax[0].set_ylabel("loaded pack voltage at 1255 W (V)"); ax[0].legend(); ax[0].set_title("hover loaded voltage against SOC")
    ax[1].bar([f"{int(r * 1e3)}" for r in R_LIST], [res[f"R_{int(r * 1e3)}mohm"]["hover_min_to_warning"] for r in R_LIST], label="to warning")
    ax[1].bar([f"{int(r * 1e3)}" for r in R_LIST], [res[f"R_{int(r * 1e3)}mohm"]["hover_min_to_trip_or_empty"] - res[f"R_{int(r * 1e3)}mohm"]["hover_min_to_warning"] for r in R_LIST],
              bottom=[res[f"R_{int(r * 1e3)}mohm"]["hover_min_to_warning"] for r in R_LIST], label="warning to trip")
    ax[1].axhline(res["stage34_hover_min"], color="k", ls="--", lw=0.8); ax[1].text(-0.4, res["stage34_hover_min"] + 0.1, "stage 3/4: 3.06 min", fontsize=7)
    ax[1].set_xlabel("pack resistance (mohm)"); ax[1].set_ylabel("hover time from full (min)"); ax[1].legend(); ax[1].set_title("hover time to warning and to BMS trip")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_pack.png"))
    return record("s_pack", "What does the pack resistance (30 to 60 mohm) do to the loaded voltage, the warning and trip margins, and the hover time?", crit, res, True,
                  notes="DC model, equal cells, assumed resistance and BMS threshold; the number that matters for the land-by decision is the loaded voltage at the moment of the warning, which depends on R.")


if __name__ == "__main__":
    main()
