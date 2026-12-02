#!/usr/bin/env python3
"""Fresh successful auto grasp -> local lift -> transport -> red bin HOLD.
Default read-only. --run requires operator confirmation of stopped turntable,
actual lift and basket clearance. ID16 READ ONLY throughout this carry stage.
"""
import argparse,json,math,select,signal,sys,time,uuid
from pathlib import Path
import omx_right_down_onego as arm
import omx_workspace_pregrasp as local
import omx_disk_geometry as geometry
from omx_gripper_once import Gripper,signed

def wait_arm_still(r,c,timeout=.8,stable_seconds=.12):
    began=time.monotonic();stable_since=None;reported=False
    while True:
        r.health()
        velocities={i:c['signed'](r.read(i,128,4)) for i in c['ARM']}
        now=time.monotonic()
        if all(abs(v)<=5 for v in velocities.values()):
            if stable_since is None:stable_since=now
            if now-stable_since>=stable_seconds:
                if reported:r.event('arm_settled',elapsed_s=now-began,velocity_raw=velocities)
                return r.positions()
        else:
            stable_since=None
            if not reported:
                r.event('arm_settle_wait',velocity_raw=velocities,timeout_s=timeout)
                reported=True
        if now-began>=timeout:
            raise ValueError(f'Arm did not settle within {timeout}s; velocity_raw={velocities}; no next segment')
        time.sleep(.04)

def lift_goal(c,current,mm=30.):
    raw=[current[i] for i in c['ARM']];q=geometry.angles(raw)
    xyz=list(geometry.position(raw));xyz[2]+=mm
    candidates=[list(map(round,x)) for x in geometry.ik_candidates(xyz,sum(q[1:4]),q[4])]
    candidates=[x for x in candidates if all(c['BOUNDS'][i][0]<=x[k]<=c['BOUNDS'][i][1] for k,i in enumerate(c['ARM'])) and math.dist(geometry.position(x),xyz)<.5]
    if not candidates:raise ValueError('No local lift IK within bounds; no movement')
    target=dict(zip(c['ARM'],min(candidates,key=lambda x:math.dist(x,raw))))
    check_lift(c,current,target)
    return target

def check_lift(c,start,target):
    raw=[start[i] for i in c['ARM']];floor=geometry.position(raw)[2]-.5
    for n in range(101):
        x=[round(start[i]+(target[i]-start[i])*n/100) for i in c['ARM']]
        if geometry.position(x)[2]<floor:raise ValueError('Model lift dips below initial height; no movement')

def confirm(r,message):
    print('\n'+message+'\n확인했으면 Enter, 중단하려면 q 후 Enter: ',flush=True)
    while True:
        r.health()
        ready,_,_=select.select([sys.stdin],[],[],.15)
        if not ready:continue
        line=sys.stdin.readline()
        if line=='':raise KeyboardInterrupt('Confirmation input disconnected')
        if line.strip():raise KeyboardInterrupt('Operator stopped carry')
        r.health();return

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--state',type=Path,required=True);ap.add_argument('--run',action='store_true')
    ap.add_argument('--port',default='/dev/ttyACM0')
    ap.add_argument('--log',default='/tmp/omx_grasp_carry_'+uuid.uuid4().hex+'.jsonl')
    args=ap.parse_args();args.loaded=False
    state=json.loads(args.state.read_text())
    if state.get('status')!='GRASP_COMPLETE':raise ValueError('No fresh completed grasp; carry blocked')
    if not 0<=time.monotonic()-state['saved_s']<=300:raise ValueError('Grasp state expired; no movement')
    c=local.configure_bounds(arm.load_control());r=arm.make_robot(c,args);g=Gripper(r)
    r.log=r.log_path.open('a',encoding='utf-8',buffering=1)
    base=r.health;contact=state['contact_position'];success=False;phase='preflight'
    # Hard block all gripper writes, including opening, torque and current writes.
    def blocked(*a):raise RuntimeError('ID16 writes forbidden during carry')
    g.write=blocked
    def health():
        base();g.health()
        if g.read(11,1)!=5 or g.read(64,1)!=1:raise RuntimeError('ID16 mode/torque changed; no release')
        if g.read(102,2)!=150 or g.read(116,4)!=contact:raise RuntimeError('ID16 hold settings changed')
        pos=signed(g.read(132,4))
        if abs(pos-contact)>50:raise RuntimeError('Gripper position changed; inspect held block')
        r.grip_status=dict(position=pos,baseline=contact,current_mA=signed(g.read(126,2),16),goal_current_mA=150)
    r.health=health
    old={s:signal.getsignal(s) for s in (signal.SIGINT,signal.SIGTERM)}
    def interrupted(s,f):raise KeyboardInterrupt('signal '+str(s))
    for s in old:signal.signal(s,interrupted)
    def move(name,target,slow=False):
        nonlocal phase
        phase=name;q,_,_=r.inspect()
        q=wait_arm_still(r,c)
        c.update(MIN_SECONDS=3.,PEAK_SPEED=160. if slow else 220.,PEAK_ACCEL=140. if slow else 180.)
        vel={i:min(20 if slow else 35,r.read(i,44,4)) for i in c['ARM']}
        if min(vel.values())<=0:raise ValueError('Velocity limit zero')
        acc={i:8 if slow else 10 for i in c['ARM']}
        r.event('carry_stage',stage=name,goal=target,id16_writes=False)
        r.move(q,target,c['duration'](q,target,vel),acc,vel)
    try:
        q,_,_=r.inspect();saved={int(i):v for i,v in state['positions'].items()}
        if any(abs(q[i]-saved[i])>(75 if i==14 else 50) for i in c['ARM']):raise ValueError('Arm changed since successful grasp')
        high=lift_goal(c,q)
        r.event('carry_plan',source=q,local_lift=high,transport=c['POSES']['transport'],red=c['POSES']['red'],id16_writes=False,
                note='30mm MODEL lift; physical clearance requires operator checks. No release or return.')
        if not args.run:print('READ ONLY; no motor writes.');return
        confirm(r,'원판을 완전히 멈추고 실제 파지·배치 유지·Wizard 연결 해제를 확인하세요.')
        q2=r.positions()
        if any(abs(q2[i]-q[i])>10 for i in c['ARM']):raise ValueError('Arm shifted while waiting; replan required')
        state['status']='CARRY_STARTED';state['carry_log']=args.log
        args.state.write_text(json.dumps(state))
        move('local_lift',high,True)
        confirm(r,'블록이 원판에서 실제로 떨어져 있고 그리퍼·블록이 걸리지 않는지 확인하세요.')
        move('high_transport',c['POSES']['transport'])
        confirm(r,'통 배치가 기존과 같고, 블록 하단과 그리퍼가 통 테두리보다 최소 30mm 높은지 확인하세요.')
        move('red_bin_hold',c['POSES']['red'])
        r.health();r.finished=True;success=True
        state['status']='RED_BIN_HOLD';args.state.write_text(json.dumps(state))
        r.event('carry_complete',destination='red',positions=r.positions(),gripper=r.grip_status,
                note='RED bin overhead HOLD. ID16 not written. NO release/return.')
        print('빨강 통 위 도착. 블록 파지 유지. 열기·복귀 없음. Log:',args.log,flush=True)
    except BaseException as exc:
        r.event('carry_aborted',phase=phase,reason=repr(exc),id16_writes=False)
        raise
    finally:
        try:r.close()
        finally:
            for s,v in old.items():signal.signal(s,v)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('중단: 팔 유지 요청. ID16 유지 설정은 건드리지 않았습니다.')
    except Exception as e:raise SystemExit('ERROR: '+str(e))
