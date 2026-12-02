#!/usr/bin/env python3
"""Empty/open gripper: taught bin -> transport -> observation. NO ID16 writes."""
import argparse,signal,uuid
from pathlib import Path
import omx_right_down_onego as arm
import omx_workspace_pregrasp as local
from omx_fast_carry import ready_for_next
from omx_gripper_once import Gripper,signed

def identify(c,q):
    tolerance=c['START_POSE_TOL']
    scores={n:max(abs(q[i]-c['POSES'][n][i])/tolerance[i] for i in c['ARM']) for n in ('red','blue','green','transport','observe')}
    name=min(scores,key=scores.get)
    if scores[name]>1:raise ValueError(f'Unknown arm pose; no return. positions={q}, nearest={name}, ratio={scores[name]:.2f}')
    return name

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true');p.add_argument('--empty-confirmed',action='store_true')
    p.add_argument('--port',default='/dev/ttyACM0');p.add_argument('--log',default='/tmp/omx_empty_bin_return_'+uuid.uuid4().hex+'.jsonl')
    args=p.parse_args();args.loaded=False
    if args.run and not args.empty_confirmed:raise ValueError('Verify block is released and fingers are empty, then add --empty-confirmed')
    c=local.configure_bounds(arm.load_control());r=arm.make_robot(c,args);g=Gripper(r)
    r.log=r.log_path.open('a',encoding='utf-8',buffering=1)
    arm_health=r.health
    def health():
        arm_health();g.health()
        if g.read(11,1)!=5 or g.read(116,4)!=3000 or not 2850<=signed(g.read(132,4))<=3150:
            raise RuntimeError('ID16 no longer open near3000; no automatic gripper changes')
    r.health=health
    old={s:signal.getsignal(s) for s in (signal.SIGINT,signal.SIGTERM)}
    def stop(s,f):raise KeyboardInterrupt('return interrupted')
    for s in old:signal.signal(s,stop)
    try:
        q,_,_=r.inspect();source=identify(c,q)
        stages=[] if source=='observe' else ['observe'] if source=='transport' else ['transport','observe']
        r.event('empty_return_plan',source=source,positions=q,stages=stages,id16_writes=False)
        if not args.run:print('READ ONLY: no motion.');return
        for stage in stages:
            q=ready_for_next(r,c)
            c.update(MIN_SECONDS=3.,PEAK_SPEED=220.,PEAK_ACCEL=180.)
            vel={i:min(35,r.read(i,44,4)) for i in c['ARM']}
            if min(vel.values())<=0:raise ValueError('Velocity limit zero')
            goal=c['POSES'][stage]
            r.event('empty_return_stage',stage=stage,goal=goal)
            r.move(q,goal,c['duration'](q,goal,vel),{i:10 for i in c['ARM']},vel)
        r.health();r.finished=True
        r.event('empty_return_complete',positions=r.positions(),id16_writes=False)
        print('관측 자세 복귀 완료. ID16 설정 변경 없음. Log:',args.log,flush=True)
    except BaseException as e:
        r.event('empty_return_aborted',reason=repr(e));raise
    finally:
        try:r.close()
        finally:
            for s,v in old.items():signal.signal(s,v)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit('중단: 팔 유지 요청. ID16 변경 없음.')
    except Exception as e:raise SystemExit('ERROR: '+str(e))
