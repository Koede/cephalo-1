import json,sys
for t in sys.argv[1:]:
    s=json.load(open(f'runs/{t}/summary.json'))
    for k,f in s['flights'].items(): print(f"{t:14s} {k:12s} ok {f['ok']!s:5s} z {f.get('z_max',0):.2f} tilt {f.get('tilt_max_air') or 0:5.1f}/{f.get('tilt_max',0):5.1f} minV {f.get('min_V',0):.2f} hovA {f.get('hover_pack_A') or 0:.0f} overs {len(f['overs'])} {f['overs']}")
