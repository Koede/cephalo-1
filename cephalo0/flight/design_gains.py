"""Observer gains and loop gains for controller.py, from the linearised vehicle.  python3 design_gains.py  (prints; numbers are pasted into controller.py).
Per horizontal axis the tilt is not observable from the accelerometer in hover (the specific force is along the mast whatever the tilt),
so a 3-state observer (tilt, velocity, gyro bias) uses the gyro as input and the optical-flow velocity as measurement."""
import numpy as np, math, json, os, sys
from scipy.signal import place_poles
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rigid
V = rigid.Vehicle()
A, B, _ = V.jacobian(z=5.0)
kd = -A[6, 6]; g = 9.81
print(f"hover trim: m {V.m:.3f} kg  Omega A {V.OmA0:.2f} B {V.OmB0:.2f} rad/s   drag rate kd {kd:.3f} 1/s")
Ao = np.array([[0, 0, -1.0], [g, -kd, 0], [0, 0, 0]]); C = np.array([[0, 1.0, 0]])
for poles in ((-4, -5, -6), (-5, -6.5, -8), (-3, -4, -5)):
    L = place_poles(Ao.T, C.T, poles).gain_matrix.T
    print("observer poles", poles, " L =", np.round(L.ravel(), 4))
# mixer: d[T, Mz]/d[OmA, OmB] at hover
z0 = np.zeros(3); base = V.aero(z0, z0, z0, V.OmA0, V.OmB0, z_world=5.0)
J = np.zeros((2, 2)); h = 0.5
for j, (da, db) in enumerate(((h, 0), (0, h))):
    p = V.aero(z0, z0, z0, V.OmA0 + da, V.OmB0 + db, z_world=5.0); m = V.aero(z0, z0, z0, V.OmA0 - da, V.OmB0 - db, z_world=5.0)
    J[0, j] = (p["F"][2] - m["F"][2]) / (2 * h); J[1, j] = ((p["MzA"] + p["MzB"]) - (m["MzA"] + m["MzB"])) / (2 * h)
print("J = d[thrust N, yaw moment on the body N m]/d[OmA, OmB rad/s] =\n", np.round(J, 4))
print("J inverse:\n", np.round(np.linalg.inv(J), 4))
# thrust per rotor speed (for the collective): T ~ k Om^2 ?  log-derivative
print("dlnT/dlnOm collective:", (J[0, 0] * V.OmA0 + J[0, 1] * V.OmB0) / (V.m * g))
Ibody = V.I_z - V.I_A - V.I_B
print(f"body yaw inertia {Ibody:.4f} kg m2; pitch/roll inertia {V.I_t:.4f}; Mq {A[10,10]:.2f} 1/s -> damping coefficient c = {V.I_t*-A[10,10]:.3f} N m s/rad")
json.dump(dict(J=J.tolist(), OmA0=V.OmA0, OmB0=V.OmB0, m=V.m, kd=kd, I_t=V.I_t, I_body=Ibody, c_damp=V.I_t * -A[10, 10]), open(os.path.join(HERE, "design_gains.json"), "w"), indent=1)
