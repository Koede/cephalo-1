"""Planar leg model of the claw tetrapod (radial plane: u = horizontal distance from the robot axis, z up; ball centre origin).
Shoulder pin P0 at the dome rim (u=150, z=0).  Upper link L1 at theta1 below horizontal, elbow, lower link L2 at phi2 below horizontal (phi2 > theta1: elbow bends out-and-over then down).
Claw (R=150 lune) hangs from attach point A on its flat top face, a_c mm outboard of the spine (spine = lune axis), pole 150 mm below A.  Orientation of the claw is kept by double parallelograms
(translation only), so the foot (pole) = A - (a_c, 150)."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
from geom_lib import *

P0 = np.array([R, 0.0])
A_C = 15.0              # attach offset from the spine [assumed]
G = 9.81
# mass model [assumed unless tagged]: see g4 for the table
M_CLAW = 0.200          # kg: 2 mm open-top PETG shell 175 g [CAD g1] + 25 g tip/attach fittings [assumed]
M_LINKS = 0.040         # kg per leg: 4 bars + pins [assumed]
M_ELBOW_SERVO = 0.055   # kg STS3215 [repo actuators.json]
M_SHOULDER_SERVO = 0.055
Z_DOME_CG = 45.0        # mm above the dome base, CG of the dome incl. body [assumed; hemisphere solid 3R/8=56]
CLAW_CG_BELOW_TOP = 51.0  # mm [CAD g1b-like estimate, refreshed in g4 from the shell mesh]


def stance(theta1, phi2, L1, L2, a_c=A_C):
    t1 = math.radians(theta1); p2 = math.radians(phi2)
    E = P0 + L1 * np.array([math.cos(t1), -math.sin(t1)])
    A = E + L2 * np.array([math.cos(p2), -math.sin(p2)])
    pole = A - np.array([a_c, R])
    return dict(E=E, A=A, rho_f=float(pole[0]), pole_z=float(pole[1]), H=float(-pole[1]), drop=float(-A[1]), reach=float(np.linalg.norm(A - P0)),
                bend=float(phi2 - theta1))


def fold(L1, L2, a_c=A_C, up=True):
    """closed ball: attach A0=(a_c,0), root P0; returns elbow point, bulge height above the chord (mm) or None if the chain cannot close."""
    A0 = np.array([a_c, 0.0]); E = ik2(P0, A0, L1, L2, up=up)
    if E is None: return None, None
    return E, float(abs(E[1]))


def joint_angles(P0_, E, A):
    """heading of L1 (deg, ccw from +u), heading of L2, relative elbow angle q2 = h2 - h1 (deg, negative = clockwise bend = out-and-over then down)."""
    h1 = math.degrees(math.atan2(E[1] - P0_[1], E[0] - P0_[0])); h2 = math.degrees(math.atan2(A[1] - E[1], A[0] - E[0]))
    d = (h2 - h1 + 180) % 360 - 180
    return h1, h2, d


def polar_path(t, reach_s, head_s_deg, a_c=A_C):
    """claw attach point A(t) while the folded chain is rotated about the shoulder: chord heading 180 deg (closed, pointing inboard) -> head_s_deg (stance, measured ccw, i.e. 360-x),
    chord length D0 -> reach_s linearly.  The displacement A - A0 stays in the free (out, down) octant."""
    D0 = P0[0] - a_c
    r = D0 + t * (reach_s - D0); h = math.radians(180.0 + t * (head_s_deg - 180.0))
    return P0 + r * np.array([math.cos(h), math.sin(h)])


def tip_angle_deg(rho_f, h_cg):
    return math.degrees(math.atan2(rho_f / math.sqrt(2), h_cg))     # square of 4 feet at 90 deg: inscribed radius = rho_f cos45


def cg_height(M, H, drop, z_elbow, z_dome=Z_DOME_CG, m_claw=M_CLAW, m_links=M_LINKS, m_es=M_ELBOW_SERVO, m_ss=M_SHOULDER_SERVO):
    """CG height above the floor (mm).  H = height of the dome base above the floor.  Dome carries everything not in the legs (incl. 4 shoulder servos at the rim z~0)."""
    m_leg = m_claw + m_links + m_es
    m_dome = M - 4 * m_leg
    zc = -drop - CLAW_CG_BELOW_TOP
    z_cg = (m_dome * z_dome + 4 * (m_claw * zc + m_links * (z_elbow / 2 - drop / 2) + m_es * z_elbow)) / M
    return H + z_cg, m_dome


if __name__ == "__main__":
    # quick reproduction of the sketch-like stance
    s = stance(35, 80, 75, 75); print(s, fold(75, 75))
