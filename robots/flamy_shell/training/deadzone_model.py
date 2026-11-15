import math, statistics
D2R = math.pi/180
def run(P, db_m=0.22, T=30, lag=0.06, l=0.10, vreal=0.95, bias=0.5, cmd_fn=None, backlash=0.004, seed_th=1.0):
    """P: dict of gains. db_m: the motor's real dead zone (duty). Returns metrics after 8 s."""
    dt=0.005; th=seed_th*D2R; om=0; v=0; x=0; I=0; lp=0; Iv=0; rf=0
    kp,ki,kd,kv,kvi,kc,db,ramp,maxlean,tau,dtau,vfull = (P[k] for k in ("kp","ki","kd","kv","kvi","kc","db","ramp","maxlean","tau","dtau","vfull"))
    ileak = P.get("ileak", 0.0); izone = P.get("izone", 0.0)
    slack=0.0  # backlash position state (m), wheel must take up +-backlash before pushing
    ps=[]; ds=[]; xs=[]; vs=[]
    for i in range(int(T/dt)):
        t=i*dt; c = cmd_fn(t) if cmd_fn else 0.0
        pitch=th/D2R+bias; rate=om/D2R; rf+=(rate-rf)*min(1,dt/dtau)
        vest=lp*vfull; Iv+=(vest-c)*dt
        if kvi>0: Iv=max(-maxlean/kvi,min(maxlean/kvi,Iv))
        target=-max(-maxlean,min(maxlean,kv*vest-kc*c+kvi*Iv))
        e=pitch-target; pd=kp*e+kd*rf; raw=pd+ki*I
        if abs(e) > izone:
            if not ((raw>=1 and e>0) or (raw<=-1 and e<0)): I+=e*dt
        I -= I*ileak*dt
        if ki>0: I=max(-1/ki,min(1/ki,I))
        duty=max(-1,min(1,pd+ki*I)); lp+=(duty-lp)*min(1,dt/tau)
        m=abs(duty); u=duty+math.copysign(db*min(1,m/ramp) if ramp>0 else (db if m>1e-3 else 0),duty); u=max(-1,min(1,u))
        mu=abs(u); vt=math.copysign(max(0,mu-db_m)/(1-db_m)*vreal,u)
        vm_prev=v; vmot = v + (vt-v)*dt/lag
        # backlash: motor moves freely inside the slack
        a=(vmot-v)/dt
        v=vmot; x+=v*dt
        om+=(9.81*th-a)/l*dt; th+=om*dt
        if abs(th)>0.7: return None
        if t>8: ps.append(th/D2R); ds.append(duty); xs.append(x); vs.append(v)
    rev=sum(1 for a,b in zip(ds,ds[1:]) if a*b<0)/(T-8)
    return dict(p_sd=statistics.pstdev(ps), p_pp=max(ps)-min(ps), x_pp=max(xs)-min(xs), duty=statistics.mean(abs(d) for d in ds), rev=rev, v_end=statistics.mean(vs[-400:]))
CUR=dict(kp=0.10,ki=0.4,kd=0.003,kv=0.008,kvi=0.004,kc=0.015,db=0.15,ramp=0.04,maxlean=5.0,tau=0.3,dtau=0.025,vfull=1291.0)
if __name__=="__main__":
    for dbm in (0.10,0.15,0.20,0.25,0.30):
        r=run(CUR,db_m=dbm); print("real dead zone %.2f:"%dbm, r and {k:round(v,2) for k,v in r.items()})
