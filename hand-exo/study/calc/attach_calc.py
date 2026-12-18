"""Attach/anchor sub-function hand numbers. Frame: x along index finger from MCP (+ to tip), mm/g/N/N*m.
All inputs tagged in attach.md. Run: python3 attach_calc.py"""
import math
g = 9.81
# --- 1. Friction-only ring torque capacity  T = mu * p * 2*pi*r^2*w
def T_ring(p_kPa, r_mm, w_mm, mu):
    return mu * p_kPa*1e3 * 2*math.pi*(r_mm/1e3)**2*(w_mm/1e3)
def p_needed(T, r_mm, w_mm, mu):
    return T/(mu*2*math.pi*(r_mm/1e3)**2*(w_mm/1e3))/1e3
print("1. friction ring")
for (lab, r, w) in [("one ring 20mm @prox phalanx", 10, 20), ("two rings 2x17.5mm (35mm)", 9.5, 35), ("long sleeve 50mm", 9.5, 50)]:
    for mu in (0.3, 0.5, 0.8):
        print(f"  {lab:32s} mu={mu}: T@8kPa={T_ring(8,r,w,mu):.3f}  T@16kPa={T_ring(16,r,w,mu):.3f} N*m;"
              f" p for 0.05/0.1/0.2/0.3 N*m = " + "/".join(f"{p_needed(T,r,w,mu):.0f}" for T in (0.05,0.1,0.2,0.3)) + " kPa")
# skin shear for a bonded (form-fit) sleeve: tau = T/(2*pi*r^2*L)
for L in (20, 35, 50):
    print(f"  shear stress at 0.2 N*m, L={L} mm, r=9.5: {0.2/(2*math.pi*0.0095**2*L/1e3)/1e3:.1f} kPa")
# --- 2. Hand plate couple: torque about x reacted by two dorsal/palmar pads
print("2. hand-plate couple")
for T in (0.05, 0.2, 0.3):
    for lever in (50, 60):
        F = T/(lever/1e3); A = 20*40
        print(f"  T={T} lever={lever}mm: F={F:.1f} N per pad, p over 20x40mm={F/A*1e3:.1f} kPa")
# --- 3. Push 10-30 N into various body sites
print("3. push pressure")
sites = {"fingertip cap (pulp+nail end) 150 mm2": 150, "thumb-web strap 25x40": 1000, "forearm cuff taper 30mm x 160mm circumf, ~15% bears": 0.15*30*160, "palm grip handle ~ 2500 mm2": 2500}
for s, A in sites.items():
    print(f"  {s}: 10 N -> {10/A*1e3:.0f} kPa, 30 N -> {30/A*1e3:.0f} kPa")
# --- 4. Mass moments. MCP at x=0, wrist at x=-95 (guess)
print("4. moments")
xw = -95
opts = {
 "A finger rings":      {"finger": [(35,70),(6,40),(8,45)], "hand": [], "arm": []},
 "B thimble+ring":      {"finger": [(35,70),(9,60),(8,45)], "hand": [], "arm": []},
 "C plate+lock splint": {"finger": [(35,70),(5,80),(8,40)], "hand": [(40,-45),(10,-50),(12,-40),(10,-40),(8,-10)], "arm": []},
 "D full gauntlet":     {"finger": [(35,70),(5,80),(8,40)], "hand": [(40,-45),(10,-50),(8,-10)], "arm": [(30,-120),(12,-200),(10,-200),(40,-180)]},
 "E glove":             {"finger": [(35,70),(4,80),(3,40)], "hand": [(30,-45),(25,-40),(12,-40),(10,-40)], "arm": []},
 "F thimble+thumb wing":{"finger": [(35,70),(9,60),(6,50)], "hand": [(8,-60),(12,-40),(10,-40)], "arm": []},
 "G hand-held grip":    {"finger": [(5,60)], "hand": [(35,60),(40,-20),(12,-30),(10,-30)], "arm": []},
}
for k,v in opts.items():
    mf = sum(m for m,_ in v["finger"]); Mmcp = sum(m*x for m,x in v["finger"])*g/1e6
    on_hand = v["finger"]+v["hand"]; mh = sum(m for m,_ in on_hand)
    Mw = sum(m*(x-xw) for m,x in on_hand)*g/1e6
    mt = mh + sum(m for m,_ in v["arm"])
    print(f"  {k:22s} finger {mf:3d} g, M_MCP={Mmcp:.3f} N*m | on hand {mh:3d} g, M_wrist={Mw:.3f} N*m | total {mt} g")
# --- 5. MCP extension capacity from Li 2003: extension = 37.6% of 110.7 N flexion, applied at proximal phalanx (~22 mm lever, guess)
Fext = 0.376*110.7
print(f"5. MCP extension force {Fext:.1f} N, torque at 22 mm lever ~{Fext*0.022:.2f} N*m")
# --- 6. thumb wing: torque reacted by thumb push at lateral offset
for T in (0.2,0.3):
    for off in (20,30):
        print(f"6. thumb wing T={T} offset {off} mm: thumb force {T/(off/1e3):.1f} N")
