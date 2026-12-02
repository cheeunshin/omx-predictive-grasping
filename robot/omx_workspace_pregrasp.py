#!/usr/bin/env python3
"""Piecewise interpolation of user-verified grasp references, model-space IK.
Only inside the measured polygon. Interior poses are unverified candidates.
No claim of global TCP accuracy or full-link collision checking.
"""
import math
import omx_disk_geometry as g

# Coordinates of older cardinal samples are nominal measured placements.
SAMPLES=[
    ((0.,0.),(2050,2100,2050,2800,2000)),
    ((60.,0.),(1900,2100,2050,2800,2000)),
    ((0.,60.),(2050,2400,1500,2950,2000)),
    ((-60.,0.),(2250,2100,2050,2800,2000)),
    ((-50.,-53.),(2215,1840,2393,2700,2200)),
    ((-10.4,-84.8),(2080,1650,2600,2650,2000)),
    ((47.5,-49.6),(1914,1856,2352,2814,2006)),
    ((0.,-60.),(2050,1800,2450,2700,2000)),
    ((-.6,-37.7),(2054,1897,2319,2805,2001)),
]

def weights(xy,tri):
    (ax,ay),(bx,by),(cx,cy)=[SAMPLES[i][0] for i in tri]
    den=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy)
    if abs(den)<1e-9:return None
    x,y=xy
    u=((by-cy)*(x-cx)+(cx-bx)*(y-cy))/den
    v=((cy-ay)*(x-cx)+(ax-cx)*(y-cy))/den
    w=1-u-v
    return (u,v,w) if min(u,v,w)>=-1e-8 else None

TRIANGLES=[(0,i,1 if i==6 else i+1) for i in range(1,7)]
for index in (7,8):
    replacement=[]
    for tri in TRIANGLES:
        if weights(SAMPLES[index][0],tri) is None:
            replacement.append(tri);continue
        for a,b in ((tri[0],tri[1]),(tri[1],tri[2]),(tri[2],tri[0])):
            test=(a,b,index)
            if weights(SAMPLES[index][0],test) is not None:replacement.append(test)
    TRIANGLES=replacement

FEATURES=[]
for xy,raw in SAMPLES:
    q=g.angles(raw)
    FEATURES.append((g.position(raw),sum(q[1:4]),q[4]))

def interpolated(xy):
    if not all(math.isfinite(v) for v in xy) or math.hypot(*xy)>100:
        raise ValueError('Target outside R100')
    for tri in TRIANGLES:
        w=weights(xy,tri)
        if w is None:continue
        target=[sum(w[k]*FEATURES[i][0][j] for k,i in enumerate(tri)) for j in range(3)]
        pitch=sum(w[k]*FEATURES[i][1] for k,i in enumerate(tri))
        roll=sum(w[k]*FEATURES[i][2] for k,i in enumerate(tri))
        ref=[sum(w[k]*SAMPLES[i][1][j] for k,i in enumerate(tri)) for j in range(5)]
        return target,pitch,roll,ref,tri,w
    raise ValueError('Outside measured-reference polygon; no pregrasp motion')

def goals(c,xy,validate_path=True):
    target,pitch,roll,ref,tri,w=interpolated(xy)
    def solve(zoffset):
        xyz=list(target);xyz[2]+=zoffset
        candidates=[list(map(round,r)) for r in g.ik_candidates(xyz,pitch,roll)
                    if all(c['BOUNDS'][i][0]<=r[k]<=c['BOUNDS'][i][1] for k,i in enumerate(c['ARM']))]
        candidates=[r for r in candidates if math.dist(g.position(r),xyz)<.5]
        if not candidates:raise ValueError('No interpolated IK within arm bounds')
        raw=min(candidates,key=lambda r:math.dist(r,ref))
        return dict(zip(c['ARM'],raw))
    high,grasp=solve(30.),solve(0.)
    for coord,raw in SAMPLES:
        if math.dist(coord,xy)<1e-6:grasp=dict(zip(c['ARM'],raw));break
    final_z=g.position([grasp[i] for i in c['ARM']])[2]
    for n in (range(101) if validate_path else ()):
        raw=[round(high[i]+(grasp[i]-high[i])*n/100) for i in c['ARM']]
        if g.position(raw)[2]<final_z-.5:
            raise ValueError('Descent endpoint dips below final model height')
    return high,grasp

def configure_bounds(c):
    c['BOUNDS'][13]=(1450,2700)
    c['BOUNDS'][14]=(2600,3100)
    c['BOUNDS'][15]=(1900,2200)
    return c
