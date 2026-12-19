# Independent hover check: classical BEMT with Prandtl tip loss, written separately from bem.py (different polar form + solver)
import numpy as np, json, math
rho=1.18
def indep(T,R,hub,c,nb,pitch_deg,cd0,kappa,clmax=1.0):
    r=np.linspace(hub,R,200); dr=r[1]-r[0]
    def solve(om):
        phi=np.full_like(r,0.1)
        for _ in range(200):
            th=math.radians(pitch_deg)
            alpha=th-phi
            cl=np.clip(2*math.pi*np.sin(alpha),-clmax,clmax)         # thin-airfoil with hard clip (not the bem.py stall model)
            cd=cd0+0.02*cl**2+np.where(np.abs(2*math.pi*np.sin(alpha))>clmax,0.6*(np.abs(2*math.pi*np.sin(alpha))-clmax)*0.3,0)
            f=nb/2*(R-r)/(r*np.maximum(np.sin(phi),1e-3)); F=2/math.pi*np.arccos(np.clip(np.exp(-f),0,1))
            sig=nb*c/(2*math.pi*r)
            # solve momentum: lam from  4 F lam (lam - ... ) : use local inflow ratio lam = vi/(om r)
            vi=0.0
            lam=np.tan(phi)
            cn=cl*np.cos(phi)-cd*np.sin(phi)
            # momentum for annulus: dT = 4 pi r rho vi^2 F dr ; blade: dT=0.5 rho (om r)^2 c nb cn / cos? ; solve for lam
            a=sig*cn/(8*np.maximum(F,0.05)*np.sin(phi)**2+1e-9)
            phi_new=np.arctan(np.sqrt(np.maximum(sig*cn*0+ (sig*cl/(8*np.maximum(F,0.05)))*np.sin(alpha+1e-9)*0+0,0))+1e-6) # placeholder
            # simple fixed-point on inflow angle: tan(phi)=lam, lam^2*4F=sig*cl*... (hover, small angles): lam=(sig*cla/(16F))*(sqrt(1+32F*alpha_geo/(sig*cla)*r/ r)-1)
            cla=2*math.pi
            lamn=(sig*cla/(16*np.maximum(F,0.05)))*(np.sqrt(1+32*np.maximum(F,0.05)*th*1.0/(sig*cla))-1)
            phi=0.5*phi+0.5*np.arctan(lamn)
        U2=(om*r)**2+0*r
        dT=0.5*rho*U2*c*nb*cn*dr; 
        dQ=0.5*rho*U2*c*nb*(cl*np.sin(phi)+cd*np.cos(phi))*r*dr
        return dT.sum(),dQ.sum()
    lo,hi=20.0,400.0
    for _ in range(60):
        mid=0.5*(lo+hi); Tm,Qm=solve(mid)
        if Tm*1.0<T/1.0: lo=mid
        else: hi=mid
    om=0.5*(lo+hi); Tm,Qm=solve(om)
    # coax / multi-rotor interference as an induced-power penalty on the ideal part
    A=math.pi*(R**2-hub**2); Pi=T**1.5/math.sqrt(2*rho*A)
    P=Qm*om+(kappa-1)*Pi
    return om*60/(2*math.pi),Qm,P
if __name__=='__main__':
    from bem import hover
    o=json.load(open('scored100.json'))
    for w in o[:3]+[x for x in o if x['id']=='C080']:
        V=w['V']; g=V['g']; S=V['S']; nr=S['n_rotors']; apr=S['arms_per_rotor']; mass=w['mass']
        Rb=w['Rb']; c=g['seg_w']; hub=0.82*g['R']*0.9
        cd0=min(0.2,max(0.05,0.045+0.15*g['seg_t']/c)); kappa={1:1.0,2:1.28,3:1.5}[nr]
        T=mass*9.81/nr
        h=hover(T,Rb,c,apr,S['pitch'],hub,cd0,kappa)
        rpm_i,Q_i,P_i=indep(T,Rb,hub,c,apr,S['pitch'],cd0,kappa)
        print(w['id'],'model rpm %.0f  P/rotor %.0f W  Q %.2f | independent rpm %.0f  P/rotor %.0f W  Q %.2f'%(h['rpm'],h['P'],h['Q'],rpm_i,P_i,Q_i))
