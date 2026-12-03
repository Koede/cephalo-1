"""Clearance check over a recorded flex flight (python3 flex_checks.py flexsim_tour.npz [...]):
every 30 fps frame, measured joint angles: arm-arm, arm-body, spinning disc vs every arm / the body / other discs,
and (tour only) the two gap posts vs discs and arms.  Dead rotors' discs are skipped (claw folded)."""
import sys, json, numpy as np
import cephalo4 as C
import flex4 as F
import states4 as ST
import flexsim4 as FS

POST_R = 0.02
POSTS = np.array([[-FS.GAP_W / 2, FS.GAP_Y], [FS.GAP_W / 2, FS.GAP_Y]])


def check(npz):
    Z = np.load(npz, allow_pickle=True)
    keys = ("arm", "body", "disc_arm", "disc_body", "disc_disc")
    worst = {k: (9.0, 0.0, "") for k in keys}; post = (9.0, 0.0)
    for j in range(len(Z["t"])):
        p, R, q, c, _ = ST.state(Z["qpos"][j])
        dead = tuple(np.where(Z["dead"][j])[0])
        g = F.check_config(q + c, dead)                      # body frame; clutch slip added to the joint angle
        for k in keys:
            if g[k] < worst[k][0]: worst[k] = (float(g[k]), float(Z["t"][j]), str(Z["label"][j]))
        if "tour" in npz and abs(p[1] - FS.GAP_Y) < 0.8:
            for i in range(8):
                hw = p + R @ g["hubs"][i]
                dd = np.linalg.norm(hw[:2] - POSTS, axis=1).min() - POST_R - (0 if i in dead else F.R_DISC)
                P, r, _ = ST.arm_pts(i, p, R, q[i], c[i])
                da = (np.linalg.norm(P[:, None, :2] - POSTS[None], axis=2) - r[:, None]).min() - POST_R
                m = min(dd, da)
                if m < post[0]: post = (float(m), float(Z["t"][j]))
    return worst, post


if __name__ == "__main__":
    out = {}
    for f in sys.argv[1:]:
        w, post = check(f)
        print(f, " | ".join(f"{k} {v[0] * 1000:.0f} mm (t {v[1]:.1f}, {v[2]})" for k, v in w.items()) + (f" | gap posts {post[0] * 1000:.0f} mm (t {post[1]:.1f})" if post[0] < 9 else ""))
        out[f] = dict(worst={k: v for k, v in w.items()}, post=post)
        json.dump(out[f], open(f.replace(".npz", "_clear.json"), "w"), indent=1)
