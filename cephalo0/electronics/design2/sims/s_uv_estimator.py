"""S-UV-ESTIMATOR (new in design2 v3): the landing warning.  python3 s_uv_estimator.py   (Python only, about 1 minute)

Problem (stage 6 finding 3): the 27.04 V hardware warning leaves 30 to 77 s before the BMS trip (pack R 30 to 60 mohm); 60 s [assumed] are needed to land.
Here three warning policies are run on the pack model of s_pack.py (8S, 2.7 Ah, repo OCV table, constant-power hover 1255 W, trip at 2.8 V per cell loaded, pack R as a DC resistor) and compared:
  P0  hardware warning only (27.04 V falling at the power board)                                    [stage 6]
  P1  voltage with a FIXED IR compensation: warn when V + I * 45 mohm <= V_thr (V_thr set for 90 s at 45 mohm)
  P2  the proposed flight-board estimate: coulomb counter + pack resistance from the take-off current step + a 2-D table of the remaining hover time to the trip, t_trip(SOC, R):
        R_est   = (V_rest - V_hover) / (I_hover - I_rest) taken 3 s after the spool-up (error of the estimate: sigma 3 mohm [assumed], from V noise 20 mV and I error 1 A of the ADC [assumed])
        SOC_est = SOC_rest_est - integral(I dt) / 2.7 Ah;  SOC_rest_est from the rest voltage via the OCV table (error sigma 3 percent SOC [assumed])
        warn when t_trip(SOC_est, R_est) <= T_WARN
      The pack capacity is not known to the flight board: the true capacity is 85 to 100 percent of 2.7 Ah (ageing, temperature) [assumed], so SOC_est is optimistic in an aged pack.
T_WARN is chosen as the smallest value that gives at least 60 s to the trip in 99 percent of the Monte Carlo trials (pack R uniform 30 to 60 mohm, capacity 85 to 100 percent, errors as above, 2000 trials).
Fidelity: DC pack model, equal cells (a weak cell trips earlier), constant power hover only, no temperature.  The error sigmas and the capacity range are [assumed], not measured.
"""
import numpy as np
import json
from common_sim import *               # noqa: F401,F403
import common as C
import s_pack as P

NS, Q_AH = P.NS, P.Q_AH
PH = P.P_HOVER
RNG = np.random.default_rng(7)


def hover_until_trip(soc0, r, cap_ah=Q_AH, p=PH, dt=0.5, stop_soc=0.0):
    """time from soc0 at constant power until the BMS trip or empty (s); also returns the (t, soc, v_terminal, i) arrays when asked via hover_traj."""
    soc, t = soc0, 0.0
    while soc > stop_soc and t < 3600:
        vo = P.v0(soc); i = P.current_for_power(vo, r, p)
        if not np.isfinite(i) or (vo - i * r) / NS < P.UVC_CELL:
            return t
        soc -= i * dt / (cap_ah * 3600.0); t += dt
    return t


def table():
    socs = np.linspace(0.0, 1.0, 51); rs = np.linspace(0.020, 0.080, 13)
    T = np.zeros((len(socs), len(rs)))
    for a, s in enumerate(socs):
        for b, r in enumerate(rs):
            T[a, b] = hover_until_trip(s, r, dt=1.0)
    return socs, rs, T


def lookup(T, socs, rs, soc, r):
    soc = float(np.clip(soc, 0, 1)); r = float(np.clip(r, rs[0], rs[-1]))
    i = np.searchsorted(socs, soc) - 1; i = int(np.clip(i, 0, len(socs) - 2)); j = int(np.clip(np.searchsorted(rs, r) - 1, 0, len(rs) - 2))
    fx = (soc - socs[i]) / (socs[i + 1] - socs[i]); fy = (r - rs[j]) / (rs[j + 1] - rs[j])
    return (T[i, j] * (1 - fx) * (1 - fy) + T[i + 1, j] * fx * (1 - fy) + T[i, j + 1] * (1 - fx) * fy + T[i + 1, j + 1] * fx * fy)


def flight(r_true, cap_ratio, soc0_true, policy, T=None, socs=None, rs=None, t_warn=90.0, v_thr=None, r_est_err=0.0, soc_err=0.0, dt=1.0):
    """returns (t_warn_s, remaining_to_trip_s, flight_time_to_trip_s)"""
    cap = Q_AH * cap_ratio
    soc, t = soc0_true, 0.0
    soc_est = soc0_true + soc_err
    r_est = r_true + r_est_err
    t_w = None; i_prev = None
    while soc > 0 and t < 3600:
        vo = P.v0(soc); i = P.current_for_power(vo, r_true, PH)
        if not np.isfinite(i): break
        vt = vo - i * r_true
        if vt / NS < P.UVC_CELL:
            break
        vb = vt - i * P.R_PATH
        if t_w is None:
            if policy == "P0" and vb < P.V_WARN_FALL: t_w = t
            if policy == "P1" and (vt + i * 0.045) <= v_thr: t_w = t
            if policy == "P2" and lookup(T, socs, rs, soc_est, r_est) <= t_warn: t_w = t
        soc -= i * dt / (cap * 3600.0); soc_est -= i * dt / (Q_AH * 3600.0); t += dt
    t_trip = t
    return (t_w, (t_trip - t_w) if t_w is not None else 0.0, t_trip)


def main():
    socs, rs, T = table()
    res = dict(table_shape=list(T.shape), t_trip_full_30mohm_s=float(lookup(T, socs, rs, 1.0, 0.030)), t_trip_full_60mohm_s=float(lookup(T, socs, rs, 1.0, 0.060)))
    # P0 and P1 nominal sweeps
    nom = {}
    for r in P.R_LIST:
        w = flight(r, 1.0, 1.0, "P0")
        nom[f"P0_R{int(r*1e3)}"] = dict(warn_to_trip_s=w[1], flight_to_trip_s=w[2], warn_at_s=w[0])
    # V_thr for 90 s at 45 mohm (loaded + IR comp): bisection
    lo, hi = 24.0, 36.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        w = flight(0.045, 1.0, 1.0, "P1", v_thr=mid)
        ok = w[0] is not None and w[1] >= 90.0
        lo, hi = (lo, mid) if ok else (mid, hi)
    v_thr = hi
    res["P1_V_thr_V"] = v_thr
    for r in P.R_LIST:
        w = flight(r, 1.0, 1.0, "P1", v_thr=v_thr)
        nom[f"P1_R{int(r*1e3)}"] = dict(warn_to_trip_s=w[1], flight_to_trip_s=w[2], warn_at_s=w[0])
    res["nominal"] = nom
    # Monte Carlo
    N = 1000
    samples = []
    for k in range(N):
        samples.append(dict(r=RNG.uniform(0.030, 0.060), cap=RNG.uniform(0.85, 1.0), soc0=RNG.uniform(0.95, 1.0), er=RNG.normal(0, 0.003), es=RNG.normal(0, 0.03)))
    def mc(policy, **kw):
        out = []
        for s in samples:
            w = flight(s["r"], s["cap"], s["soc0"], policy, T=T, socs=socs, rs=rs, r_est_err=s["er"], soc_err=s["es"], **kw)
            out.append((w[1], w[2], w[0] if w[0] is not None else np.nan, s["r"]))
        return np.array(out)
    mcres = {}
    mcres["P0"] = mc("P0")
    mcres["P1"] = mc("P1", v_thr=v_thr)
    # find the smallest T_WARN with the 1st percentile of warn-to-trip >= 60 s
    chosen = None
    sweep = {}
    for tw in (70, 80, 90, 100, 110, 120):
        a = mc("P2", t_warn=float(tw))
        sweep[tw] = dict(p01=float(np.percentile(a[:, 0], 1)), p50=float(np.median(a[:, 0])), min=float(a[:, 0].min()), mean_flight_to_warn_s=float(np.nanmean(a[:, 2])))
        if chosen is None and sweep[tw]["p01"] >= 60.0:
            chosen = tw; mcres["P2"] = a
    res["P2_sweep"] = sweep
    res["P2_T_WARN_s"] = chosen
    if chosen is None:
        mcres["P2"] = mc("P2", t_warn=120.0)
    stats = {}
    for k, a in mcres.items():
        stats[k] = dict(p01_s=float(np.percentile(a[:, 0], 1)), p05_s=float(np.percentile(a[:, 0], 5)), p50_s=float(np.median(a[:, 0])), min_s=float(a[:, 0].min()), max_s=float(a[:, 0].max()),
                        frac_below_60s=float(np.mean(a[:, 0] < 60.0)), mean_usable_flight_s=float(np.nanmean(a[:, 2])), mean_flight_to_trip_s=float(np.mean(a[:, 1])))
    res["monte_carlo"] = stats
    crit = [(f"P0 (hardware only): at least 60 s from warning to trip in 99 percent of the packs", stats["P0"]["p01_s"] >= 60.0),
            (f"P1 (fixed IR compensation 45 mohm): at least 60 s in 99 percent", stats["P1"]["p01_s"] >= 60.0),
            (f"P2 (coulomb counter + R from the take-off step + table), T_WARN {chosen} s: at least 60 s in 99 percent", chosen is not None and stats["P2"]["p01_s"] >= 60.0)]
    # false warning in a 58 A climb at 50 percent SOC: P2 depends on SOC_est and R_est only (the table is a function of the state, not of the instantaneous load)
    res["false_warning_in_climb"] = "P2: none by construction (decision uses SOC_est and R_est, not the instantaneous voltage); P0 and P1 are tested in s_pack.py (hysteresis 1.0 V against 0.38 to 0.73 V of extra sag)"
    # flight time given up by P2 against flying to the BMS trip with no landing time: the hover time from full is the mean flight_to_trip
    res["flight_time_given_up_s"] = float(stats["P0"]["mean_flight_to_trip_s"] - stats["P2"]["mean_usable_flight_s"])
    style()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for k, col in (("P0", "#c44"), ("P1", "#a84"), ("P2", "#48a")):
        ax[0].hist(mcres[k][:, 0], bins=40, alpha=0.55, label=f"{k}", color=col)
    ax[0].axvline(60, color="k", ls="--"); ax[0].set_xlabel("time from warning to BMS trip (s)"); ax[0].set_ylabel("trials"); ax[0].legend(); ax[0].set_title("landing time left at the warning")
    for k, col in (("P0", "#c44"), ("P1", "#a84"), ("P2", "#48a")):
        ax[1].scatter(mcres[k][:, 3] * 1e3, mcres[k][:, 0], s=4, alpha=0.4, color=col, label=k)
    ax[1].axhline(60, color="k", ls="--"); ax[1].set_xlabel("true pack resistance (mohm)"); ax[1].set_ylabel("warning to trip (s)"); ax[1].legend(); ax[1].set_title("what the pack resistance does to each policy")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_uv_estimator.png"))
    return record("s_uv_estimator", "Which warning policy leaves 60 s to land at every pack resistance and capacity?", crit, res, True,
                  notes="[assumed] error sigmas, capacity 85 to 100 percent, constant-power hover; a weak cell is not modelled. 60 s landing time is [assumed].")


if __name__ == "__main__":
    main()
