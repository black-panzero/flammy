"""Which wheel turns the robot: least-squares fit of the turn rate against each wheel command over a recording.
A working pair gives equal and opposite numbers. Usage: python3 wheel_fit.py <recording.jsonl> ..."""
import json, sys, numpy as np
def fit(path,a=None,b=None):
    L=[json.loads(l) for l in open(path)]; t0=L[0]['t']
    st=[m for m in L if m['kind']=='state' and m.get('state_name')=='balancing' and (a is None or a<=m['t']-t0<b)]
    if len(st)<200: print(path,"too short"); return
    sm=lambda x,n=12: np.convolve(x,np.ones(n)/n,'same')
    ul=sm(np.array([m['v_left'] for m in st])/1291.); ur=sm(np.array([m['v_right'] for m in st])/1291.); y=sm(np.array([m['yaw_rate_dps'] for m in st]))
    A=np.c_[ul,ur,np.ones_like(ul)]; c=np.linalg.lstsq(A,y,rcond=None)[0]
    print(f"{path[:15]} {a}-{b}: n={len(st)} yaw = {c[0]:.0f}*left + {c[1]:.0f}*right; sd(left-right)={np.std(ul-ur):.2f}")
for p in sys.argv[1:]: fit(p)
