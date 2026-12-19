"""Variant of c7_aero_bemt.py: thin FLAT plate (uncambered, sharp edges, 5 mm, Re 5e4-2e5) and a worse built-blade case.
All section data [guessed].  Run: python3 -I c7_aero_bemt_flatplate.py"""
import importlib.util, math, os
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("b", os.path.join(here, "c7_aero_bemt.py"))
b = importlib.util.module_from_spec(spec); spec.loader.exec_module(b)

def make(a0_deg, slope, clmax, cdmin0, k, clopt):
    def airfoil(alpha, Re, cd_scale=1.0, clmax_=None):
        a0 = math.radians(a0_deg)
        cl = slope*(alpha-a0)
        if cl > clmax: cl = clmax - 0.8*(cl-clmax)
        if cl < -0.6: cl = -0.6
        cdmin = cdmin0*(2e5/max(Re,2e4))**0.3*cd_scale
        cd = cdmin + k*(cl-clopt)**2*cd_scale
        if alpha-a0 > clmax/slope: cd += 0.6*(alpha-a0-clmax/slope)
        return cl, cd
    return airfoil
untw = lambda off: (lambda r: off)
for tag, af in (("flat plate a0=0 slope4.5 CLmax0.9 Cdmin0.030 k0.08", make(0.0,4.5,0.9,0.030,0.08,0.3)),
                ("flat plate, worse: CLmax0.8 Cdmin0.040", make(0.0,4.2,0.8,0.040,0.10,0.3)),
                ("cambered built blade a0=-3 slope5 CLmax1.0 Cdmin0.022 k0.05", make(-3.0,5.0,1.0,0.022,0.05,0.5))):
    b.airfoil = af
    print("--", tag)
    b.report("untwisted", untw, 1.0)
