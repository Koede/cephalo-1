"""Fixed-pitch hover blade-element/momentum model, nondimensional. Polar is a GUESS (lift slope 5.0, clmax 0.9, k 0.03, stall drag), taken from the repo flight study's 'study' polar [repo]; cd0 depends on blade thickness ratio [guessed].
CT = T/(rho A (Omega R)^2), CP = P/(rho A (Omega R)^3).  With a fixed polar CT depends only on solidity, pitch, root cutout and cd0.
"""
import numpy as np
from functools import lru_cache

def _polar(alpha, cd0):
    cl = np.clip(5.0*alpha, -0.9, 0.9)
    cl = np.where(alpha > 0.45, 0.9 - (alpha-0.45)*0.9, cl)
    cd = cd0 + 0.03*cl**2 + 1.1*np.maximum(0.0, np.abs(alpha)-0.2)**2
    return cl, cd

@lru_cache(maxsize=200000)
def bem(sigma_q, pitch_q, x0_q, cd0_q, nb):
    sigma=sigma_q/1000.0; theta=np.radians(pitch_q/10.0); x0=x0_q/100.0; cd0=cd0_q/1000.0
    n=60
    x=np.linspace(x0,1.0,n); dx=x[1]-x[0]
    lam=np.full(n,0.06)
    for _ in range(120):
        phi=np.arctan2(lam,x)
        alpha=theta-phi
        cl,cd=_polar(alpha,cd0)
        U2=x**2+lam**2
        dct=0.5*sigma*(cl*np.cos(phi)-cd*np.sin(phi))*U2*dx
        f=nb/2.0*(1.0-x)/np.maximum(lam,1e-4)
        F=(2/np.pi)*np.arccos(np.clip(np.exp(-f),0,1)); F=np.maximum(F,0.05)
        lam_new=np.sqrt(np.maximum(dct,1e-12)/(4*F*x*dx))
        lam=0.7*lam+0.3*lam_new
    phi=np.arctan2(lam,x); alpha=theta-phi
    cl,cd=_polar(alpha,cd0); U2=x**2+lam**2
    dct=0.5*sigma*(cl*np.cos(phi)-cd*np.sin(phi))*U2*dx
    dcq=0.5*sigma*(cl*np.sin(phi)+cd*np.cos(phi))*U2*x*dx
    CT=float(dct.sum()); CP=float(dcq.sum()); CPi=float((lam*dct).sum())
    tip_alpha=float(np.degrees(alpha[-1]))
    return CT,CPi,max(CP-CPi,1e-9),tip_alpha

def hover(T_rotor, Rb, chord, nb, pitch_deg, hub_r, cd0, kappa=1.0, rho=1.2):
    """returns rpm, shaft power W for ONE rotor carrying T_rotor [N]; kappa scales the induced part (coax)."""
    sigma=nb*chord/(np.pi*Rb)
    x0=hub_r/Rb
    CT,CPi,CP0,ta=bem(int(round(sigma*1000)), int(round(pitch_deg*10)), int(round(x0*100)), int(round(cd0*1000)), int(nb))
    if CT<=1e-4: return None
    A=np.pi*Rb**2
    Om=np.sqrt(T_rotor/(CT*rho*A*Rb**2))
    P=(CPi*kappa+CP0)*rho*A*(Om*Rb)**3
    FM=(CT**1.5/np.sqrt(2.0))/(CPi+CP0)
    return dict(rpm=Om*60/(2*np.pi), omega=Om, P=P, FM=FM, CT=CT, tip_alpha=ta, Q=P/Om)

if __name__=='__main__':
    # calibration against the repo rev6.1: 2 coax rotors, 2 blades each, tip radius 0.33 m, chord 0.08, pitch 16 deg, 51.6 N, A 1744 rpm / B 2045 rpm, 2.74 N m each
    for cd0 in (0.06,0.114,0.15):
        r=hover(51.6/2,0.33,0.08,2,16,0.12,cd0,kappa=1.28)
        print('cd0',cd0,{k:round(float(v),3) for k,v in r.items()})
