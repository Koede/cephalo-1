"""S1b (new in design2): inrush at the moment the main switch closes after the precharge, versus the pre-discharge exit voltage VPRE of the monitor, at a full pack (SOC 1.0).
Why: S1 at SOC 1.0 on the design2 boards shows 24.8 A after the close against the 15 A criterion (S1 at SOC 0.9 gives 9.5 A).  The close current is about VPRE / (pack + switch + harness resistance).
The criterion (15 A) is NOT changed; the parameter VPRE is the lever (CELL_MON parameter, a programmable threshold in the real monitor class [recall]).  This is a labelled design change after a result.
Fidelity: same as S1 (pack equivalent circuit with ASSUMED cell resistance, behavioural monitor, averaged ESC).
"""
import numpy as np
from common_sim import *
from s1_powerup import run

def main():
    out, crit = {}, []
    for vpre in (1.5, 1.0, 0.5):
        rows, wall = run(soc0=1.0, bms_params={"VPRE": vpre})
        a = np.array(rows)
        t, ib, en = a[:, 0], a[:, 3], a[:, 8]
        k = int(np.argmax(en > 0.5)) if (en > 0.5).any() else None
        out[f"VPRE_{vpre}"] = dict(t_close_ms=float(t[k] * 1e3) if k is not None else None, i_after_close_peak_A=float(ib[k:k + 50].max()) if k is not None else None,
                                   i_precharge_peak_A=float(ib[:k].max()) if k is not None else None, wall_s=wall)
    for key, v in out.items():
        crit.append((f"{key}: peak current after close <= 15 A and closed within 150 ms", v["i_after_close_peak_A"] is not None and v["i_after_close_peak_A"] <= 15.0 and v["t_close_ms"] <= 150.0))
    return record("s1b_precharge_exit", "How far must the pre-discharge exit voltage VPRE come down for the close inrush to stay under 15 A at a full pack?", crit, out, True)

if __name__ == "__main__":
    main()
