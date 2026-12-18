#!/usr/bin/env python3
"""ANSUR II hand/wrist/finger percentiles and Pearson r against hand length.

NOT RUN in the session that produced hand_data.json: tools.openlab.psu.edu was refused by the
session proxy. Run it once the host is allowed:

  curl -O https://tools.openlab.psu.edu/publicData/ANSUR-II-MALE-Public.csv
  curl -O https://tools.openlab.psu.edu/publicData/ANSUR-II-FEMALE-Public.csv
  python3 -I ansur_stats.py ANSUR-II-MALE-Public.csv ANSUR-II-FEMALE-Public.csv ansur_stats_out.json

Then copy the numbers into build_hand_data.py (ANCHOR and VARS tables) and re-run it.
Needs only the standard library plus numpy.
"""
import csv, json, sys
import numpy as np

KEYS = ("hand", "wrist", "palm", "finger", "thumb", "metacarp", "digit")


def load(path):
    with open(path, newline="", encoding="utf-8-sig", errors="replace") as f:
        rows = list(csv.DictReader(f))
    cols = {}
    for k in rows[0]:
        kl = k.lower()
        if any(s in kl for s in KEYS) and "glove" not in kl:
            try:
                cols[k] = np.array([float(r[k]) for r in rows])
            except ValueError:
                pass
    return cols


def stats(cols):
    hl_key = next(k for k in cols if k.lower() == "handlength")
    hl = cols[hl_key]
    out = {}
    for k, v in cols.items():
        p5, p50, p95 = np.percentile(v, [5, 50, 95])
        r = float(np.corrcoef(v, hl)[0, 1])
        out[k] = dict(n=int(len(v)), mean=float(v.mean()), sd=float(v.std(ddof=1)),
                      p5=float(p5), p50=float(p50), p95=float(p95), r_with_handlength=r)
    return out


if __name__ == "__main__":
    male, female, dest = sys.argv[1:4]
    res = {"male": stats(load(male)), "female": stats(load(female))}
    json.dump(res, open(dest, "w"), indent=1)
    for sex in res:
        print(sex)
        for k, d in res[sex].items():
            print(f"  {k:28s} p5 {d['p5']:7.1f} p50 {d['p50']:7.1f} p95 {d['p95']:7.1f}  r(HL) {d['r_with_handlength']:.2f}")
