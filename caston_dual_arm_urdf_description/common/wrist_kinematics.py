'''Closed-loop wrist target validation, CAD frame and degrees.
No hardware command is sent. A clear sampled cell is screening evidence only.
'''
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

PACKAGE=Path(__file__).resolve().parent
GRID=json.loads((PACKAGE/'wrist_cad_sweep.json').read_text(encoding='utf-8'))
MODEL=ET.parse(PACKAGE.parent/'mujoco'/'caston_dual_arm_mujoco.xml').getroot()
ORIGINS={}
SITES={}

def add(a,b):
    return tuple(x+y for x,y in zip(a,b))

def sub(a,b):
    return tuple(x-y for x,y in zip(a,b))

def scale(a,k):
    return tuple(x*k for x in a)

def dot(a,b):
    return sum(x*y for x,y in zip(a,b))

def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])

def norm(a):
    return math.sqrt(dot(a,a))

def unit(a):
    return scale(a,1/norm(a))

def rotation(v,axis,rad):
    c,s=math.cos(rad),math.sin(rad)
    return add(add(scale(v,c),scale(cross(axis,v),s)),scale(axis,dot(axis,v)*(1-c)))

def about(p,center,axis,rad):
    return add(center,rotation(sub(p,center),axis,rad))

def read_positions(body,parent=(0,0,0)):
    origin=add(parent,tuple(map(float,body.get('pos').split())))
    ORIGINS[body.get('name')]=origin
    for site in body.findall('site'):
        SITES[site.get('name')]=add(origin,tuple(map(float,site.get('pos').split())))
    for child in body.findall('body'):
        read_positions(child,origin)
read_positions(MODEL.find('worldbody/body'))

def bracket(value,keys):
    for k in keys:
        if abs(value-k)<1e-9:
            return (k,)
    for lo,hi in zip(keys,keys[1:]):
        if lo<value<hi:
            return (lo,hi)
    return ()

def sampled_cell_clear(pitch,roll):
    ps=bracket(pitch,sorted(map(int,GRID)))
    rs=bracket(roll,sorted(map(int,GRID[str(ps[0])])) if ps else [])
    if not ps or not rs:
        return False
    return all(isinstance(GRID[str(p)][str(r)],list) and not GRID[str(p)][str(r)][2] for p in ps for r in rs)

def solve_wrist(side,pitch_deg,roll_deg,tilt_limit_deg=13):
    if side not in ('left','right'):
        raise ValueError('side must be left or right')
    pitch,roll=map(math.radians,(pitch_deg,roll_deg))
    sign=1 if side=='left' else -1
    def local(name):
        return ORIGINS[f'{side}_{name}_1']
    center=local('wrist_pitch')
    Y=(0,1,0);X=(1,0,0)
    def wrist_rotate(v):
        return rotation(rotation(v,X,pitch),Y,roll)
    def wrist_point(p):
        return add(center,wrist_rotate(sub(p,center)))
    motors={};tilts={}
    for suffix in ('a','b'):
        crank=local('crank_'+suffix)
        top0=local('rod_'+suffix)
        lower0=SITES[f'{side}_rod_{suffix}_closure_b']
        lower=wrist_point(lower0)
        v=sub(top0,crank);d=sub(lower,crank);L=norm(sub(lower0,top0))
        A=d[0]*v[0]+d[2]*v[2];B=d[0]*v[2]-d[2]*v[0]
        ratio=(dot(d,d)+dot(v,v)-2*d[1]*v[1]-L*L)/(2*math.hypot(A,B))
        if abs(ratio)>1+1e-9:
            return dict(kinematic_reachable=False,reason=f'rod_{suffix} closure')
        phase=math.atan2(B,A);delta=math.acos(max(-1,min(1,ratio)))
        theta=min(((math.degrees(phase+s*delta)+180)%360-180 for s in (-1,1)),key=abs)
        motors[suffix]=theta
        top=about(top0,crank,Y,math.radians(theta))
        old=unit(sub(lower0,top0));new=unit(sub(lower,top))
        axis=cross(old,new);angle=math.atan2(norm(axis),dot(old,new))
        align=lambda v: rotation(v,unit(axis),angle) if norm(axis)>1e-12 else v
        top_outer=align(Y);bottom_outer=align(X)
        lower_pin=wrist_rotate(X)
        def tilt(pin,outer):
            return math.degrees(math.acos(min(1,abs(dot(unit(pin),unit(outer))))))
        def candidate(deg):
            a=tilt(Y,rotation(top_outer,new,math.radians(deg)))
            b=tilt(lower_pin,rotation(bottom_outer,new,math.radians(deg)))
            return max(a,b),a,b,deg
        no_twist=candidate(0)
        best=min((candidate(i) for i in range(-180,181)),key=lambda v:v[0])
        tilts[suffix]=dict(no_twist_deg=[no_twist[1],no_twist[2]],
                            best_twist_deg=best[3],best_case_deg=[best[1],best[2]],
                            lower_bound_deg=[math.degrees(math.asin(min(1,abs(dot(new,Y))))),
                                             math.degrees(math.asin(min(1,abs(dot(new,lower_pin)))) )])
    motor_ok=all(abs(v)<=75 for v in motors.values())
    cad_ok=sampled_cell_clear(pitch_deg,sign*roll_deg)
    catalog_ok=all(max(t['no_twist_deg'])<=tilt_limit_deg for t in tilts.values())
    return dict(kinematic_reachable=True,motor_deg=motors,motor_limit_ok=motor_ok,
                sampled_cad_cell_clear=cad_ok,rod_end_tilt=tilts,
                catalog_tilt_ok=catalog_ok,screening_pass=motor_ok and cad_ok and catalog_ok)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('side',choices=('left','right'))
    parser.add_argument('pitch',type=float)
    parser.add_argument('roll',type=float)
    parser.add_argument('--tilt-limit',type=float,default=13)
    args=parser.parse_args()
    print(json.dumps(solve_wrist(args.side,args.pitch,args.roll,args.tilt_limit),indent=2))
