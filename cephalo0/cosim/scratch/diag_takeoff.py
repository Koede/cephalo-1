w.operator("CMD_TAKEOFF")
for i in range(8):
    w.run(0.1)
    inf = w.fl.info(); m = int(inf[0])
    print(f"t={w.t_us*1e-6:.2f} {hz(w)} faults={[fw.FAULTS[j] for j in range(19) if m >> j & 1]} sens_valid? range={w.sens['range']['m']:.3f} flow_valid={w.sens['flow']['valid']} sb={w.sb.telemetry()[:10]}", flush=True)
print(w.fl.log()[-10:])
print('sensor tracker', w.slink.tr[0].frames[-1] if w.slink.tr[0].frames else None)
