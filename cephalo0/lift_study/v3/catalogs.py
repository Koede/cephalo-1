import random, itertools, json, math
random.seed(7)
def diverse(cands,keys,n):
    """greedy farthest-point selection in categorical hamming space"""
    chosen=[cands[0]]
    def dist(a,b): return sum(1 for k in keys if a[k]!=b[k])
    while len(chosen)<n and len(chosen)<len(cands):
        best=None;bd=-1
        for c in cands:
            if c in chosen: continue
            d=min(dist(c,x) for x in chosen)
            if d>bd: bd=d;best=c
        chosen.append(best)
    return chosen

def leg_catalog(n=100):
    ax=dict(k=[2,3,4,5],yaw=['none','turret','section'],act=['segment','belt','cable'],
            hip=['STS3250','STS3215','DS3225','XL430','NEMA17-10','RMD-X6'],dist=['STS3215','DS3225','MG996R','SCS0009','N20worm','XL430'],
            rem=['individual','ganged'],stance_m=[3,4,5,6],beta=[0,15,30],spring=[0,1])
    C=[]
    for _ in range(6000):
        c={a:random.choice(v) for a,v in ax.items()}
        c['alpha']=60
        if c['k']>c['stance_m']: c['k']=c['stance_m']
        if c not in C: C.append(c)
    L=diverse(C,list(ax),n)
    for i,c in enumerate(L):
        c['id']='L%03d'%(i+1)
        c['name']='%d-joint %s leg, yaw %s, %s/%s motors, %s rest%s'%(c['k'],c['act'],c['yaw'],c['hip'],c['dist'],c['rem'],', spring' if c['spring'] else '')
    return L

def spin_catalog(n=100):
    ax=dict(n_rotors=[1,2,2,2,3],apr=[2,3,4],pitch=[12,14,16,18,20],pm=['cant','servo','passive'],drive=['direct','belt2','belt3','belt4','gear5'],
            motor=['T4006','T5008','T6007','T8108'],pt=['slipring','pogo','rotor_batt','contactless'],lock=['pin','hirth','dog'],
            att=['move_mass','swash','torque_cyclic','vanes'],move_d=[0.03,0.05])
    C=[]
    for _ in range(6000):
        c={a:random.choice(v) for a,v in ax.items()}
        c['n_rotors']=c['n_rotors']; c['arms_per_rotor']=c.pop('apr')
        if c['att']!='move_mass': c['move_d']=0.0
        if c not in C: C.append(c)
    S=diverse(C,['n_rotors','arms_per_rotor','pitch','pm','drive','motor','pt','lock','att','move_d'],n)
    for i,c in enumerate(S):
        c['id']='S%03d'%(i+1)
        c['name']='%dx%d blades, %s drive, %s, %s pitch, %s, %s'%(c['n_rotors'],c['arms_per_rotor'],c['drive'],c['motor'],c['pm'],c['pt'],c['att'])
    return S

def roll_catalog(n=100):
    C=[]
    for t in ['pendulum1','pendulum2','cart','bandwheel','slider','armshift','reaction']:
        for mp in [0.3,0.5,0.8,1.2]:
            for e in [0.35,0.5,0.7]:
                for motor in ['STS3215','DS3225','N20worm','XL430','NEMA17-10']:
                    for ub in [True,False]:
                        c=dict(type=t,mp=mp,e=e,motor=motor,gear_inv=1.0,uses_battery=ub,wheel_r=0.03,frac=random.choice([0.5,1.0]))
                        C.append(c)
    random.shuffle(C)
    seen=[];
    keys=['type','mp','e','motor','uses_battery','frac']
    # dedupe by what each type actually uses
    def sig(c):
        t=c['type']
        if t=='bandwheel': return (t,)
        if t=='armshift': return (t,c['frac'])
        if t in ('pendulum1','pendulum2'): return (t,c['mp'],c['e'],c['motor'],c['uses_battery'])
        if t=='cart': return (t,c['mp'],c['motor'],c['uses_battery'])
        if t=='slider': return (t,c['mp'],c['e'])
        if t=='reaction': return (t,c['mp'],c['motor'])
    u={}
    for c in C: u.setdefault(sig(c),c)
    C=list(u.values())
    R=diverse(C,keys,n)
    for i,c in enumerate(R):
        c['id']='R%03d'%(i+1)
        c['name']='%s %.1f kg e %.2f %s%s'%(c['type'],c['mp'],c['e'],c['motor'],' (battery as mass)' if c['uses_battery'] else '')
    return R
if __name__=='__main__':
    L,S,R=leg_catalog(),spin_catalog(),roll_catalog()
    print(len(L),len(S),len(R))
    json.dump(dict(L=L,S=S,R=R),open('catalogs.json','w'),indent=1)
