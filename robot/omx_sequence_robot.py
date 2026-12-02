#!/usr/bin/env python3
"""Predicted pregrasp, one timed closure, immediate same-session lift/carry/release/return.
Same observation pose/layout and open empty fingers required.
Requires omx_right_down_onego.py and omx_disk_geometry.py beside this file.
Default is read-only. --run authorizes transport -> HIGH -> PREGRASP -> ID16 close once at target-0.86s.
Applies inside the polygon spanned by nine taught references. Interior poses require physical verification.
"""
import argparse
import json
import math
from pathlib import Path
import time
import uuid
import signal
import sys
import traceback
from omx_host_watch import HostWatch
import omx_right_down_onego as arm
import omx_disk_geometry as geometry
import omx_workspace_pregrasp as local
from omx_gripper_once import Gripper
from omx_fast_carry import run_after_grasp,lift_goal

SETTLE_STAGE_BUDGET_S=.8
GRIPPER_PREP_BUDGET_S=.2
REQUEST_MARGIN_S=.5

def contact_delay_budget(seconds):
    """Budget the same bounded settling waits used by the real executor."""
    return REQUEST_MARGIN_S+len(seconds)*SETTLE_STAGE_BUDGET_S+GRIPPER_PREP_BUDGET_S+1.085*sum(seconds)+.86

def wait_arm_still(r,c,timeout=.8,stable_seconds=.12):
    """Bounded settle check. Same velocity threshold; no motion or ID16 writes."""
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

def point(model,when):
    angle=model['phase_rad']+model['omega_rad_s']*(when-model['reference_s'])
    return [model['center_mm'][0]+model['radius_mm']*math.cos(angle),
            model['center_mm'][1]+model['radius_mm']*math.sin(angle)]

def configure(c,limits):
    local.configure_bounds(c)
    c.update(MIN_SECONDS=3.,PEAK_SPEED=220.,PEAK_ACCEL=180.)
    return {i:min(35,limits[i]) for i in c['ARM']}

def solve_plan(c,model,current,now,limits):
    vel=configure(c,limits)
    if min(vel.values())<=0:raise ValueError('Velocity limit zero')
    transport=c['POSES']['transport']
    first=c['duration'](current,transport,vel)
    def evaluate(h):
        xy=point(model,now+h);goal,grasp=local.goals(c,xy,validate_path=False)
        second=c['duration'](transport,goal,vel)
        slow={i:min(20,limits[i]) for i in c['ARM']}
        c.update(PEAK_SPEED=160.,PEAK_ACCEL=140.)
        third=c['duration'](goal,grasp,slow)
        c.update(PEAK_SPEED=220.,PEAK_ACCEL=180.)
        # Solve future XY again with settle and preparation budgets included.
        needed=contact_delay_budget([first,second,third])
        return h-needed,xy,(goal,grasp),[first,second,third]
    # Search time rather than accepting an unreachable candidate or a stale XY.
    previous=None
    for n in range(501):
        h=5+n*.05
        try:f,xy,goal,durations=evaluate(h)
        except ValueError:previous=None;continue
        if abs(f)<.025:return dict(target_s=now+h,xy_mm=xy,high_goal=goal[0],pregrasp_goal=goal[1],seconds=durations)
        if previous and f*previous[1]<0:
            lo,fl=previous
            hi=h
            for _ in range(18):
                mid=(lo+hi)/2
                try:fm,xm,gm,ds=evaluate(mid)
                except ValueError:break
                if abs(fm)<.005:return dict(target_s=now+mid,xy_mm=xm,high_goal=gm[0],pregrasp_goal=gm[1],seconds=ds)
                if fl*fm<=0:hi=mid
                else:lo,fl=mid,fm
        previous=(h,f)
    raise ValueError('No reachable target inside measured-reference polygon within5..30s; wait for another phase.')

def move_with_stage_tolerance(r,c,name,q,goal,seconds,acc,vel):
    original=c['POSE_TOL'];tolerance=dict(original)
    if name=='predicted_pregrasp':tolerance[12]=60
    try:
        c['POSE_TOL']=tolerance
        r.event('stage_arrival_tolerance',stage=name,tolerance=tolerance,goal=goal)
        try:
            r.move(q,goal,seconds,acc,vel)
        except RuntimeError as exc:
            if 'Arrival timeout' in str(exc):
                actual=r.positions();errors={i:actual[i]-goal[i] for i in c['ARM']}
                r.event('arrival_failed_details',stage=name,goal=goal,positions=actual,errors=errors,tolerance=tolerance)
            raise
    finally:c['POSE_TOL']=original

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--request',required=True,type=Path)
    p.add_argument('--run',action='store_true')
    p.add_argument('--watch-host',action='store_true')
    p.add_argument('--port',default='/dev/ttyACM0')
    p.add_argument('--log',default='/tmp/omx_fast_color_cycle_'+uuid.uuid4().hex+'.jsonl')
    args=p.parse_args();args.loaded=False
    request=json.loads(args.request.read_text());model=request['circle_model']
    if request.get('color') not in ('red','blue','green'):raise ValueError('Missing or unsupported selected color')
    for value in [model['reference_s'],model['phase_rad'],model['omega_rad_s'],model['radius_mm'],*model['center_mm']]:
        if not math.isfinite(value):raise ValueError('Invalid circle parameters')
    if not 5<=model['radius_mm']<=100 or not .01<=abs(model['omega_rad_s'])<=1:
        raise ValueError('Unsupported circle geometry/speed')
    age=time.monotonic()-model['reference_s']
    if not -.1<=age<=2:raise ValueError(f'Stale request or incompatible host/container clock: age={age:.2f}s. No motion.')
    c=local.configure_bounds(arm.load_control());r=arm.make_robot(c,args)
    gripper=Gripper(r)
    success=False
    phase='preflight'
    watch=HostWatch(sys.stdin) if args.watch_host else None
    r.log_path.parent.mkdir(parents=True,exist_ok=True)
    r.log=r.log_path.open('a',encoding='utf-8',buffering=1)
    def record(name,**values):
        row=dict(event=name,monotonic_s=time.monotonic(),**values)
        line=json.dumps(row,ensure_ascii=False)
        r.log.write(line+'\n');r.log.flush()
        try:print(line,flush=True)
        except (BrokenPipeError,OSError):pass
    r.event=record
    def check_host():
        if watch:watch.check()
    def interrupted(signum,frame):
        raise KeyboardInterrupt(f'received signal{signum}')
    old_signals={s:signal.getsignal(s) for s in (signal.SIGINT,signal.SIGTERM)}
    for s in old_signals:signal.signal(s,interrupted)
    try:
        check_host()
        r.event('trial_started',host_watch=args.watch_host,build_id='restored_20261130_v1')
        current,_,_=r.inspect()
        gripper.preflight()
        base_health=r.health
        def combined_health():
            check_host();base_health();gripper.health()
        r.health=combined_health
        start_tolerance=dict(c['START_POSE_TOL'])
        start_tolerance[12]=80
        differences={i:current[i]-c['POSES']['observe'][i] for i in c['ARM']}
        r.event('observation_check',positions=current,differences=differences,tolerance=start_tolerance)
        if any(abs(differences[i])>start_tolerance[i] for i in c['ARM']):
            raise ValueError(f'Arm must start at observation pose; actual={current}; differences={differences}; tolerance={start_tolerance}')
        limits={i:r.read(i,44,4) for i in c['ARM']}
        plan=solve_plan(c,model,current,time.monotonic(),limits)
        local.goals(c,plan['xy_mm'],validate_path=True)
        r.event('calibration_references',samples=local.SAMPLES,triangles=local.TRIANGLES)
        r.event('intercept_plan',plan=plan,circle_model=model,request_age_s=age,
                timing_budget=dict(request_margin_s=REQUEST_MARGIN_S,settle_per_stage_s=SETTLE_STAGE_BUDGET_S,
                                   gripper_prepare_s=GRIPPER_PREP_BUDGET_S,closing_s=.86),
                mode='TIMED_ONE_SHOT_CLOSE',id16_access=True)
        if not args.run:print('READ ONLY: no motion.');return
        if time.monotonic()-model['reference_s']>2:raise ValueError('Request expired while planning')
        vel=configure(c,limits);acc={i:10 for i in c['ARM']}
        for stage_index,(name,goal,seconds) in enumerate(zip(('transport','predicted_high','predicted_pregrasp'),(c['POSES']['transport'],plan['high_goal'],plan['pregrasp_goal']),plan['seconds'])):
            phase=name
            q=wait_arm_still(r,c)
            descent=name=='predicted_pregrasp'
            c.update(PEAK_SPEED=160. if descent else 220.,PEAK_ACCEL=140. if descent else 180.)
            vel={i:min(20 if descent else 35,limits[i]) for i in c['ARM']}
            acc={i:8 if descent else 10 for i in c['ARM']}
            needed=1.085*c['duration'](q,goal,vel)
            later_seconds=plan['seconds'][stage_index+1:]
            remaining=needed+1.085*sum(later_seconds)+len(later_seconds)*SETTLE_STAGE_BUDGET_S
            if time.monotonic()+remaining>plan['target_s']-.86-GRIPPER_PREP_BUDGET_S:
                raise ValueError('Insufficient time for remaining stages and gripper preparation; NO close')
            r.event('intercept_stage',stage=name,goal=goal)
            move_with_stage_tolerance(r,c,name,q,goal,seconds,acc,vel)
        arrived=time.monotonic()
        close_at=plan['target_s']-.86
        r.event('pregrasp_arrival',target_s=plan['target_s'],close_start_s=close_at,
                arrival_s=arrived,remaining_before_close_s=close_at-arrived)
        if arrived>close_at-.08:
            raise ValueError('Too late to prepare ID16 before closing deadline; NO close')
        phase='prepare_gripper'
        gripper.prepare()
        baseline=r.positions()
        carry_lift=lift_goal(c,baseline)
        r.event('postgrasp_route_prepared',lift_goal=carry_lift,destination=request['color'])
        def held_arm_health():
            check_host()
            base_health()
            q=r.positions()
            if any(abs(q[i]-baseline[i])>(75 if i==14 else 50) for i in c['ARM']):
                raise ValueError('Arm drift during closing')
        phase='waiting_close_time'
        while time.monotonic()<close_at:
            r.health()
            time.sleep(min(.02,max(0,close_at-time.monotonic())))
        phase='closing'
        check_host()
        contact_position=gripper.close_once(plan['target_s'],held_arm_health)
        contact_detected_s=time.monotonic()
        phase='fast_postgrasp_cycle'
        print('\a접촉 후보 감지: 바로 상승·운반합니다.',flush=True)
        run_after_grasp(r,gripper,c,contact_position,request['color'],carry_lift,contact_detected_s)
        if request.get('completion_path'):
            receipt=dict(status='CYCLE_COMPLETE',sequence_id=request['sequence_id'],
                request_id=request['request_id'],color=request['color'],completed_s=time.monotonic())
            Path(request['completion_path']).write_text(json.dumps(receipt))
        r.finished=True;success=True
        print('완료: 색상 통 배출 및 관측 복귀. 목표3000/토크ON 유지. Log:',args.log,flush=True)
    except BaseException as exc:
        r.event('trial_aborted',phase=phase,reason=repr(exc),exception_type=type(exc).__name__,
                gripper_prepared=gripper.prepared,close_started=gripper.started,
                contact_candidate=gripper.holding,traceback=traceback.format_exc())
        raise
    finally:
        try:
            if not success:
                try:gripper.abort()
                except BaseException as exc:
                    r.event('gripper_abort_failed',reason=repr(exc))
        finally:
            r.event('trial_exit',success=success,phase=phase)
            try:r.close()
            finally:
                r.port.closePort()
                for s,h in old_signals.items():signal.signal(s,h)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit(130)
    except Exception as e:raise SystemExit('ERROR: '+str(e))
