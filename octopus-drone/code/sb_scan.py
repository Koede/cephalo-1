import sys, json, scaleblade as S
from multiprocessing import Pool
def one(a):
    tag, h, kw = a
    p = dict(S.P, **kw)
    yaw = kw.pop('YAW', 90); dx = kw.pop('DX', 0.0); p = dict(S.P, **kw)
    res = [S.run_case(h, yaw, c, p, dx=dx) for c in S.CASES]
    return tag, h, sum(r['ok'] for r in res), ' '.join(f"{r['case'][:2]}:{'ok' if r['ok'] else 'X'}({r['move_mm']:.0f},{r['turn_deg']:.0f})" for r in res)
if __name__ == "__main__":
    V = json.loads(sys.argv[1]); hs = sys.argv[2].split(',')
    jobs = [(t, h, kw) for t, kw in V.items() for h in hs]
    with Pool(2) as pool:
        for r in pool.imap(one, jobs): print(*r, flush=True)
