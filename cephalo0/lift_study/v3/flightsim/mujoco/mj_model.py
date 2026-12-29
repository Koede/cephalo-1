"""Cephalo-0 equal-leg sphere as a MuJoCo model: fixed body + 3 spinning rotor sections + sliding battery.
Masses are a GUESSED breakdown that adds to the study total; the inertias then come from the geometry (MuJoCo), not from my earlier guess.
Aero forces (thrust, rotor torque) are applied by mj_sim.py from the study's blade-element coefficients."""
import math, json, os
HERE = os.path.dirname(os.path.abspath(__file__))
COEF = json.load(open(os.path.join(HERE, '..', 'coeffs.json')))
SECT = [  # name, z of rotor plane, root radius, blade radius
    ('cap',   -0.1644, 0.0737, 0.461),
    ('lower', -0.1170, 0.1370, 0.525),
    ('upper', -0.0466, 0.1740, 0.562)]
R_BALL = 0.18


def breakdown(total=8.69, arm_m=0.60, batt_m=0.71, shell_m=0.35, rot_hw=0.10, batt_rotating=False):
    """kg per piece. The fixed core takes whatever is left so the total matches."""
    rot = 3 * (shell_m + rot_hw) + 6 * arm_m + (batt_m if batt_rotating else 0)
    core = total - rot - (0 if batt_rotating else batt_m)
    return dict(arm=arm_m, shell=shell_m + rot_hw, batt=batt_m, core=core, total=total, batt_rotating=batt_rotating)


def ring_boxes(r, z, h, mass, n=12, name='ring', rgba='0.8 0.8 0.8 1', t=0.012):
    """a hollow ring approximated by n boxes tangent to the circle"""
    out = []
    w = 2 * math.pi * r / n
    m = mass / n
    for i in range(n):
        a = 2 * math.pi * i / n
        out.append(f'<geom type="box" size="{t/2:.4f} {w/2:.4f} {h/2:.4f}" pos="{r*math.cos(a):.4f} {r*math.sin(a):.4f} {z:.4f}" '
                   f'euler="0 0 {math.degrees(a):.2f}" mass="{m:.5f}" rgba="{rgba}" contype="0" conaffinity="0"/>')
    return '\n'.join(out)


def build(total=8.69, mass_scale=1.0, batt_rotating=False, travel=0.03, cd='base', arm_m=0.60, ballast=(0, 0, 0), slider_m=None):
    """ballast = extra kg per section (cap, lower, upper) bolted at the blade tips, split over the two arms; it ADDS to the total.
    slider_m overrides the sliding battery mass (the extra comes out of the fixed core so the total stays)."""
    b = breakdown(total * mass_scale, arm_m, batt_m=(0.71 if slider_m is None else slider_m), batt_rotating=batt_rotating)
    k = mass_scale
    x = []
    x.append('<mujoco model="cephalo0">')
    x.append('<compiler angle="degree" inertiafromgeom="true"/>')
    x.append('<option timestep="0.001" gravity="0 0 -9.81" integrator="RK4"/>')
    x.append('<worldbody>')
    x.append('<body name="base" pos="0 0 3">')
    x.append('<freejoint name="free"/>')
    # fixed core: electronics + motors + mast (cylinder on axis), upper shell ring, eye
    core = b['core'] * k
    x.append(f'<geom type="cylinder" size="0.065 0.17" mass="{0.50*core:.4f}" rgba="0.5 0.5 0.55 1" contype="0" conaffinity="0"/>')
    x.append(ring_boxes(0.14, 0.09, 0.10, 0.30 * core, name='upper_shell', rgba='0.9 0.9 0.95 1'))
    x.append(ring_boxes(0.10, 0.0, 0.18, 0.20 * core, name='fixed_mid', rgba='0.9 0.9 0.95 1'))
    # slider battery
    x.append(f'<body name="slider" pos="0 0 0"><joint name="sx" type="slide" axis="1 0 0" range="{-travel} {travel}"/>'
             f'<joint name="sy" type="slide" axis="0 1 0" range="{-travel} {travel}"/>'
             f'<geom type="box" size="0.04 0.03 0.025" pos="0 0 0.02" mass="{b["batt"]*k if not batt_rotating else 1e-4:.4f}" rgba="0.9 0.7 0.1 1" contype="0" conaffinity="0"/></body>')
    cols = ['0.91 0.53 0.23 1', '0.30 0.69 0.42 1', '0.29 0.53 0.84 1']
    for i, (nm, z, r0, Rb) in enumerate(SECT):
        x.append(f'<body name="rot_{nm}" pos="0 0 {z}">')
        x.append(f'<joint name="spin_{nm}" type="hinge" axis="0 0 1" damping="0"/>')
        # shell section as a ring at the sphere radius at that latitude (ring height 0.07)
        lat = math.asin(z / R_BALL)
        rr = R_BALL * math.cos(lat)
        x.append(ring_boxes(rr * 0.97, 0.0, 0.07, b['shell'] * k, rgba=cols[i]))
        if batt_rotating:
            x.append(f'<geom type="box" size="0.04 0.03 0.025" pos="{0.5*rr:.3f} 0 0" mass="{b["batt"]*k/3:.4f}" rgba="0.9 0.7 0.1 1" contype="0" conaffinity="0"/>')
        for a0 in (0, 180):
            ar = math.radians(a0)
            for j in range(5):
                rad = r0 + 0.04 + 0.08 * j
                x.append(f'<geom type="box" size="0.038 0.045 0.018" pos="{rad*math.cos(ar):.4f} {rad*math.sin(ar):.4f} 0" '
                         f'euler="{20*math.cos(ar):.1f} {20*math.sin(ar):.1f} {a0}" mass="{b["arm"]*k/5:.5f}" rgba="{cols[i]}" contype="0" conaffinity="0"/>')
        if ballast[i] > 0:
            rb = r0 + 0.04 + 0.08 * 4
            for a0 in (0, 180):
                ar = math.radians(a0)
                x.append(f'<geom type="box" size="0.02 0.02 0.02" pos="{(rb+0.04)*math.cos(ar):.4f} {(rb+0.04)*math.sin(ar):.4f} 0" mass="{ballast[i]/2:.5f}" rgba="0.2 0.2 0.2 1" contype="0" conaffinity="0"/>')
        x.append('</body>')
    x.append('</body></worldbody>')
    x.append('<actuator>')
    for nm, *_ in SECT:
        x.append(f'<motor name="m_{nm}" joint="spin_{nm}" gear="1" ctrlrange="-7.5 7.5"/>')
    x.append(f'<position name="px" joint="sx" kp="4000" kv="150" ctrlrange="{-travel} {travel}"/>')
    x.append(f'<position name="py" joint="sy" kp="4000" kv="150" ctrlrange="{-travel} {travel}"/>')
    x.append('</actuator></mujoco>')
    return '\n'.join(x), b


if __name__ == '__main__':
    import mujoco
    xml, b = build()
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    print('breakdown', {k: round(v, 3) if isinstance(v, float) else v for k, v in b.items()})
    print('total mass', round(float(sum(m.body_mass)), 3))
    for i in range(m.nbody):
        print(m.body(i).name.ljust(12), 'mass %.3f' % m.body_mass[i], 'inertia', [round(float(v), 4) for v in m.body_inertia[i]])
