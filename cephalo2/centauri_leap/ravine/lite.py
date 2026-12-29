"""mesh thinning for the phone page: quadric first, then vertex clustering where quadric cannot get there."""
import numpy as np, fast_simplification as FS
def cluster(v, f, h):
    k = np.round(v / h).astype(int); _, idx, inv = np.unique(k, axis=0, return_index=True, return_inverse=True); inv = inv.ravel(); n = len(idx); s = np.zeros((n, 3)); np.add.at(s, inv, v); s /= np.bincount(inv, minlength=n)[:, None]
    g = inv[f]; g = g[(g[:, 0] != g[:, 1]) & (g[:, 1] != g[:, 2]) & (g[:, 0] != g[:, 2])]; g = g[np.unique(np.sort(g, 1), axis=0, return_index=True)[1]] if len(g) else g; return s, g
def thin(v, f, t):
    v = np.asarray(v, np.float32); f = np.asarray(f, np.int32)
    if len(f) <= t: return v, f
    a, b = FS.simplify(v, f, target_count=int(t), agg=7)
    if len(b) <= t * 1.35 and len(b) >= 4: return a, b
    e = np.ptp(v, axis=0).max(); h = e / 40; v0, f0 = v, f
    for _ in range(14):
        a, b = cluster(v0, f0, h)
        if len(b) <= t: break
        h *= 1.22
    if len(b) < 8: return v0, f0
    u, i = np.unique(b, return_inverse=True); return a[u].astype(np.float32), i.reshape(-1, 3).astype(np.int32)
