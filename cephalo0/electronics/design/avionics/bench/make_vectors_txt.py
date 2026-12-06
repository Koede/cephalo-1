"""Flatten cephalo0/flight/test_vectors.json (read only) into out/vectors.txt for the C++ host test (no JSON library on the bench).  python3 make_vectors_txt.py"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "..", "..", "flight", "test_vectors.json")


def main():
    d = json.load(open(SRC))
    lines = []
    for c in d["cases"]:
        s = c["init_state"]
        i = c["inputs_held_each_tick"]
        e = c["expected"]
        x = c["expected_state"]
        lines.append(f"case {c['name']}")
        lines.append(f"ticks {c['ticks']} dt {c['dt']!r}")
        lines.append("tol " + " ".join(repr(c["tolerance"][k]) for k in ("omega", "slider", "state")))
        lines.append("init " + " ".join(repr(float(v)) for v in (*s["th"], *s["v"], *s["b"], *s["pos"], *s["iv"], *s["ith"], *s["d_cmd"], s["z"], s["vz"], s["iz"], s["psi"], s["ir"], s["gyro_bias_r"],
                                                               *s["flow"], s["rng"], s["t"], s["spool"], s["z_cmd"], s["t_mode"], s["sc"], s["cut"], *s["cal_g"], *s["cal_a"])))
        lines.append("initi " + " ".join(str(int(v)) for v in (s["mode"], s["sat_flag"], s["near"], s["v_init"], s["cal_n"], s["flow_new"], s["rng_new"])))
        cmd = i["cmd"]
        lines.append("in " + " ".join(repr(float(v)) for v in (*i["gyro"], *i["flow"], i["rng"], *i["accel"], *cmd["pos"], cmd["z"], cmd["psi"])) + " " +
                     " ".join(str(int(b)) for b in (i["flow_valid"], i["rng_valid"], cmd["land"])))
        dg = e["diag"]
        lines.append("exp " + " ".join(repr(float(v)) for v in (e["omega_A_cmd"], e["omega_B_cmd"], e["slider_x"], e["slider_y"], dg["th_x"], dg["th_y"], dg["vx_hat"], dg["vy_hat"], dg["z_hat"], dg["vz_hat"], dg["a_cmd"], dg["n_z"])))
        lines.append("expstate " + " ".join(repr(float(v)) for v in (*x["th"], *x["v"], *x["b"], *x["pos"], *x["iv"], *x["ith"], x["z"], x["vz"], x["iz"], x["psi"], x["ir"], x["z_cmd"], x["sc"], x["cut"])) + " " +
                     " ".join(str(int(v)) for v in (x["mode"], x["near"], x["v_init"])))
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    open(os.path.join(HERE, "out", "vectors.txt"), "w").write("\n".join(lines) + "\n")
    print(len(d["cases"]), "cases written")


if __name__ == "__main__":
    main()
