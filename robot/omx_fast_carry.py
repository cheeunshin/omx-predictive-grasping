#!/usr/bin/env python3
"""Post-contact lift/carry/release/return in the SAME robot and serial session.
No fixed post-grasp dwell or process handoff. Health monitoring stays active.
Turntable is continuously rotating in the operator's tested setup.
"""
import time
from omx_gripper_once import signed
from omx_carry_to_red import lift_goal,wait_arm_still

def ready_for_next(r,c):
    r.health()
    velocity={i:c['signed'](r.read(i,128,4)) for i in c['ARM']}
    if all(abs(v)<=5 for v in velocity.values()):return r.positions()
    return wait_arm_still(r,c)

def release_once(r,g):
    g.write(102,2,600);began=time.monotonic();anchor_t=began
    anchor=signed(g.read(132,4));stable=None
    g.write(116,4,3000)
    r.event('release_command',goal=3000,current_ceiling_mA=600,torque_on=True)
    while True:
        r.health();now=time.monotonic();position=signed(g.read(132,4))
        r.event('release_sample',position=position,current_mA=signed(g.read(126,2),16),elapsed_s=now-began)
        if position>=2850:
            if stable is None:stable=now
            if now-stable>=.25:return position
        else:stable=None
        if abs(position-anchor)>=15:anchor=position;anchor_t=now
        if position<2850 and now-anchor_t>=1.5:raise RuntimeError('Opening stalled; no retry or return')
        if now-began>6:raise RuntimeError('Opening timeout; no retry or return')
        time.sleep(.08)

def run_after_grasp(r,g,c,contact,destination,high,contact_detected_s):
    if destination not in ('red','blue','green'):raise ValueError('Unsupported destination')
    base_health=r.health;grip_phase='holding';phase='local_lift'
    def health():
        base_health()
        if g.read(64,1)!=1 or g.read(11,1)!=5:raise RuntimeError('ID16 mode/torque changed')
        position=signed(g.read(132,4))
        if grip_phase=='holding':
            if g.read(102,2)!=150 or g.read(116,4)!=contact:raise RuntimeError('Gripper hold settings changed')
            if abs(position-contact)>50:raise RuntimeError('Gripper hold position changed')
        elif grip_phase=='open':
            if position<2850 or g.read(116,4)!=3000 or g.read(102,2)!=600:raise RuntimeError('Open gripper changed during return')
        r.grip_status=dict(position=position,current_mA=signed(g.read(126,2),16),goal_current_mA=g.read(102,2))
    r.health=health
    def move(name,target,slow=False):
        nonlocal phase
        phase=name;q=ready_for_next(r,c)
        limits={i:r.read(i,44,4) for i in c['ARM']}
        previous_lift_seconds=None
        if name=='local_lift':
            c.update(MIN_SECONDS=3.,PEAK_SPEED=160.,PEAK_ACCEL=140.)
            previous_lift_seconds=c['duration'](q,target,{i:min(20,limits[i]) for i in c['ARM']})
        # Accelerate only the already-used 30mm local lift, not other paths.
        c.update(MIN_SECONDS=1.8 if name=='local_lift' else 3.,PEAK_SPEED=220.,PEAK_ACCEL=180.)
        vel={i:min(30 if name=='local_lift' else 35,limits[i]) for i in c['ARM']}
        if min(vel.values())<=0:raise ValueError('Velocity limit zero')
        seconds=c['duration'](q,target,vel)
        r.event('fast_cycle_stage',stage=name,goal=target,planned_seconds=seconds)
        if name=='local_lift':
            r.event('lift_timing_plan',previous_planned_seconds=previous_lift_seconds,planned_seconds=seconds,
                    min_seconds=1.8,profile_acceleration=10,profile_velocity=vel,
                    note='Planned movement time; actual time also depends on communication and arrival settling')
            r.event('contact_to_lift_dispatch',contact_return_s=contact_detected_s,
                    elapsed_s=time.monotonic()-contact_detected_s,
                    note='Dispatch time; physical lift onset requires video or motion samples')
        r.move(q,target,seconds,{i:10 for i in c['ARM']},vel)
    try:
        move('local_lift',high,True)
        move('high_transport',c['POSES']['transport'])
        move(destination+'_bin',c['POSES'][destination])
        phase='opening';grip_phase='opening';r.health()
        position=release_once(r,g);grip_phase='open';g.holding=False
        r.event('release_open_confirmed',position=position,goal=3000,torque_on=True)
        # Preserve the already tested drop interval; this is not a post-grasp pause.
        until=time.monotonic()+.5
        while time.monotonic()<until:r.health();time.sleep(.08)
        move('empty_transport',c['POSES']['transport'])
        move('observation_return',c['POSES']['observe'])
        r.health()
        r.event('fast_cycle_complete',destination=destination,positions=r.positions(),gripper=r.grip_status,
                note='Same-session cycle complete. Verify actual placement. No automatic repeat.')
    except BaseException as exc:
        r.event('fast_cycle_aborted',phase=phase,reason=repr(exc))
        raise
