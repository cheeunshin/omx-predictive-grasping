#!/usr/bin/env python3
"""OMX integrated single-cycle trial v1.5, relocated basket poses.
Fixed taught center, stopped turntable, unchanged layout; NO camera/color/IK link.
Retains v1.3 streamed quintic arm motion and A8/V15. New: controlled ID16
open/close and one coordinated sequence. Default is read-only.
Operator must confirm transport height before basket travel; Ctrl+C requests
best-effort arm hold, NOT emergency stop. Never auto-release on abort.
"""
import argparse
import json
import math
from pathlib import Path
import time

POSES = {
 'test_lift': {11:2050,12:2000,13:2050,14:2800,15:2000},
 'observe': {11:2000,12:1650,13:1700,14:3000,15:2000},
 'grasp': {11:2050,12:2100,13:2050,14:2800,15:2000},
 'transport': {11:2050,12:1800,13:1900,14:2800,15:2000},
 'red': {11:3150,12:1800,13:2100,14:2800,15:2000},
 'blue': {11:2850,12:1800,13:2100,14:2800,15:2000},
 'green': {11:2650,12:2100,13:1700,14:2800,15:2000},
}
ARM = tuple(range(11,16))
BOUNDS = {11:(1850,3250),12:(1500,2200),13:(1600,2300),14:(2700,3100),15:(1900,2100)}
START_TOL, FOLLOW_TOL = 50, 100
# ID14's observed +65 offset is accepted as approximate arrival, not exact tracking.
POSE_TOL = {11:50, 12:50, 13:50, 14:75, 15:50}
START_POSE_TOL = {11:60, 12:60, 13:60, 14:90, 15:60}
PROFILE_ACCEL, PROFILE_VELOCITY = 8, 15
PEAK_SPEED, PEAK_ACCEL, MIN_SECONDS = 140.0, 120.0, 6.0


def signed(v,bits=32):
 return v-(1<<bits) if v >= 1<<(bits-1) else v


def blend(t):
 return 10*t**3-15*t**4+6*t**5


def duration(start,target,velocity_raw):
 delta=max(abs(target[i]-start[i]) for i in ARM)
 speed=min(PEAK_SPEED,0.9*min(velocity_raw.values())*0.229*4096/60)
 return max(MIN_SECONDS,1.875*delta/speed,math.sqrt((10/math.sqrt(3))*delta/PEAK_ACCEL))


def nearest_pose(q):
 candidates=[(max(abs(q[i]-p[i])/START_POSE_TOL[i] for i in ARM),name) for name,p in POSES.items()]
 error,name=min(candidates)
 if error>1:
  raise RuntimeError(f'Unknown start pose; closest={name}, tolerance ratio={error:.2f}. Establish a taught pose in Wizard.')
 return name


def route_ok(source,target):
 return source==target or 'transport' in (source,target)


class Robot:
 def __init__(self,args):
  from dynamixel_sdk import PortHandler,PacketHandler,GroupSyncWrite,COMM_SUCCESS
  self.port=PortHandler(args.port);self.packet=PacketHandler(2.0);self.ok=COMM_SUCCESS
  self.group=GroupSyncWrite(self.port,self.packet,116,4)
  self.active=False;self.complete=False;self.original={};self.log=None
  self.loaded=args.loaded;self.grip_baseline=None;self.grip_status={}
  if not self.port.openPort():raise RuntimeError('Cannot open port')
  if not self.port.setBaudRate(1000000):
   self.port.closePort();raise RuntimeError('Cannot set 1Mbps')
  self.log_path=Path(args.log)

 def read(self,i,addr,size):
  v,result,error=getattr(self.packet,f'read{size}ByteTxRx')(self.port,i,addr)
  if result!=self.ok or error&0x7f:
   raise RuntimeError(f'ID{i} read{addr}: {self.packet.getTxRxResult(result)}, error={error}')
  return v

 def write(self,i,addr,size,value):
  if i not in ARM or addr not in (108,112,116):
   raise RuntimeError('Write blocked: arm RAM profile/position registers only')
  result,error=getattr(self.packet,f'write{size}ByteTxRx')(self.port,i,addr,value)
  if result!=self.ok or error&0x7f:
   raise RuntimeError(f'ID{i} write{addr}: {self.packet.getTxRxResult(result)}, error={error}')

 def event(self,name,**values):
  record=dict(event=name,monotonic_s=time.monotonic(),**values)
  print(json.dumps(record),flush=True)
  if self.log:self.log.write(json.dumps(record)+'\n');self.log.flush()

 def positions(self):return {i:signed(self.read(i,132,4)) for i in ARM}

 def health(self):
  for i in (*ARM,16):
   hw=self.read(i,70,1)
   if hw:raise RuntimeError(f'ID{i} Hardware Error=0x{hw:02X}')
   temp=self.read(i,146,1)
   if temp>=60:raise RuntimeError(f'ID{i} temperature={temp}C')
   volts=self.read(i,144,2)/10
   low,high=(10,13) if i<=13 else (3.7,6)
   if not low<=volts<=high:raise RuntimeError(f'ID{i} voltage={volts}V')
   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f'ID{i} torque OFF; establish arm hold in Wizard')
  position=signed(self.read(16,132,4))
  if self.loaded:
   if self.read(16,11,1)!=5 or self.read(16,64,1)!=1:
    raise RuntimeError('Loaded test requires ID16 mode5 and torque ON; no automatic changes')
   if self.read(16,116,4)!=2100:
    raise RuntimeError('Loaded test requires the manually verified gripper goal2100')
   current_goal=signed(self.read(16,102,2),16)
   if not 0<current_goal<=600 or self.read(16,38,2)>600:
    raise RuntimeError('Loaded test requires positive Goal Current <=600 and Current Limit <=600')
   if not self.read(16,63,1)&0x20:
    raise RuntimeError('ID16 overload shutdown must be enabled')
   if not 2000<=position<=2600:
    raise RuntimeError(f'Gripper position {position} outside expected grasp neighborhood')
   if self.grip_baseline is None:self.grip_baseline=position
   if abs(position-self.grip_baseline)>100:
    raise RuntimeError('Gripper position changed >100 during loaded test; inspect grasp. No automatic release.')
   self.grip_status=dict(position=position,baseline=self.grip_baseline,
                         current_mA=signed(self.read(16,126,2),16),
                         goal_current_mA=current_goal,pwm=signed(self.read(16,124,2),16))
  elif not 2850<=position<=3150:
   raise RuntimeError('Empty gripper must already be OPEN near 3000. No ID16 commands are sent.')

 def inspect(self):
  self.health();q=self.positions();vel={};acc={}
  for i in ARM:
   if self.read(i,11,1)!=4:raise RuntimeError(f'ID{i}: expected mode4')
   if self.read(i,10,1)&12:raise RuntimeError(f'ID{i}: expected velocity-based profile, auto torque-on disabled')
   if self.read(i,98,1):raise RuntimeError(f'ID{i}: watchdog enabled; review before interactive test')
   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f'ID{i} outside taught neighborhood')
   a,v=self.read(i,108,4),self.read(i,112,4)
   self.original[i]=(a,v)
   # Explicit moderate test profile; original RAM values remain logged.
   acc[i]=PROFILE_ACCEL
   vel[i]=PROFILE_VELOCITY
   vel[i]=min(vel[i],self.read(i,44,4))
   if vel[i]<=0:raise RuntimeError(f'ID{i}: velocity limit zero')
  return q,acc,vel

 def send(self,q):
  self.group.clearParam()
  for i in ARM:
   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f'ID{i}: target out of bounds')
   if not self.group.addParam(i,list((q[i]&0xffffffff).to_bytes(4,'little'))):
    raise RuntimeError('Sync write build failed')
  result=self.group.txPacket();self.group.clearParam()
  if result!=self.ok:raise RuntimeError(self.packet.getTxRxResult(result))

 def hold(self):
  # Preserve gravity-supporting torque; do not change the gripper at all.
  for i in ARM:
   try:self.write(i,116,4,signed(self.read(i,132,4)))
   except Exception as exc:print(f'HOLD FAILED ID{i}: {exc}',flush=True)

 def restore_profiles(self):
  """Restore only arm RAM A8/V15, without goal/torque/gripper writes."""
  pending=[]
  for i in ARM:
   if self.read(i,70,1):raise RuntimeError(f'ID{i}: hardware fault; restoration blocked')
   if self.read(i,11,1)!=4 or self.read(i,10,1)&12:
    raise RuntimeError(f'ID{i}: unexpected mode/profile type; no automatic mode change')
   if self.read(i,64,1)!=1:raise RuntimeError(f'ID{i}: establish arm hold first')
   actual=signed(self.read(i,132,4));goal=signed(self.read(i,116,4))
   if not BOUNDS[i][0]<=actual<=BOUNDS[i][1] or not BOUNDS[i][0]<=goal<=BOUNDS[i][1]:
    raise RuntimeError(f'ID{i}: position/goal outside taught bounds; restoration blocked')
   if abs(actual-goal)>100:
    raise RuntimeError(f'ID{i}: goal differs >100; inspect before changing profiles')
   if abs(signed(self.read(i,128,4)))>5:
    raise RuntimeError(f'ID{i}: still moving; wait for stop before restoring profiles')
   old=(self.read(i,108,4),self.read(i,112,4))
   velocity=min(PROFILE_VELOCITY,self.read(i,44,4))
   if velocity<=0:raise RuntimeError(f'ID{i}: velocity limit zero')
   pending.append((i,old,velocity,actual,goal))
  time.sleep(0.3)
  for i,old,velocity,actual,goal in pending:
   if abs(signed(self.read(i,132,4))-actual)>5 or abs(signed(self.read(i,128,4)))>5:
    raise RuntimeError(f'ID{i}: position not stable; restoration blocked')
   if signed(self.read(i,116,4))!=goal:
    raise RuntimeError(f'ID{i}: external goal change; disconnect other controllers')
  for i,old,velocity,actual,goal in pending:
   self.write(i,108,4,PROFILE_ACCEL);self.write(i,112,4,velocity)
   if self.read(i,108,4)!=PROFILE_ACCEL or self.read(i,112,4)!=velocity:
    raise RuntimeError(f'ID{i}: restored profile readback failed')
   self.event('profile_restored',id=i,before=old,after=[PROFILE_ACCEL,velocity],
              actual=actual,unchanged_goal=goal)
  print('PROFILE RESTORE COMPLETE: arm A8/V15 (subject to velocity limit); no goal/torque/ID16 writes.',flush=True)

 def move(self,start,target,seconds,acc,vel):
  # Rollback: v1.3 streamed quintic trajectory, same timings and tolerances.
  self.log_path.parent.mkdir(parents=True,exist_ok=True)
  if self.log is None:self.log=self.log_path.open('a',encoding='utf-8')
  self.event('original_profiles',profiles=self.original)
  self.active=True
  for i in ARM:
   self.write(i,108,4,acc[i]);self.write(i,112,4,vel[i])
   if self.read(i,108,4)!=acc[i] or self.read(i,112,4)!=vel[i]:
    raise RuntimeError(f'ID{i}: profile readback mismatch')
  start=self.positions();seconds=max(seconds,duration(start,target,vel))
  self.event('move_start',method='streamed_quintic_rollback',start=start,target=target,
             seconds=seconds,profile_accel=acc,profile_velocity=vel)
  phase=0.0;last_check=-1.0;next_tick=time.monotonic()
  while phase<seconds:
   time.sleep(max(0,next_tick-time.monotonic()))
   phase=min(seconds,phase+0.05)
   s=blend(phase/seconds)
   command={i:round(start[i]+(target[i]-start[i])*s) for i in ARM}
   self.send(command)
   if phase-last_check>=0.25 or phase>=seconds:
    self.health();q=self.positions()
    for i in ARM:
     if abs(q[i]-command[i])>FOLLOW_TOL:raise RuntimeError(f'ID{i}: following error >{FOLLOW_TOL}')
    self.event('sample',phase_s=phase,positions=q,commanded=command,gripper=self.grip_status)
    last_check=phase
   next_tick=time.monotonic()+0.05
  deadline=time.monotonic()+8
  while True:
   self.health();q=self.positions()
   if all(abs(q[i]-target[i])<=POSE_TOL[i] for i in ARM):break
   if time.monotonic()>deadline:raise RuntimeError(f'Arrival timeout: {q}')
   time.sleep(0.2)
  self.complete=True
  self.event('move_complete',positions=q,errors={i:q[i]-target[i] for i in ARM},gripper=self.grip_status,
             note='v1.3 approximate arrival restored; physical height must be verified before basket travel')

 def close(self):
  if self.active:
   self.hold()
   print('Arm held at measured pose. Slow RAM profiles remain; ID16 unchanged.',flush=True)
  if self.log:self.log.close()
  self.port.closePort()


class CycleRobot(Robot):
 def __init__(self,args):
  args.loaded=False
  super().__init__(args)
  self.phase='open';self.cycle_done=False;self.gripper_saved=None

 def grip_write(self,address,size,value):
  if address not in (64,102,108,112,116):raise RuntimeError('ID16 write address blocked')
  result,error=getattr(self.packet,f'write{size}ByteTxRx')(self.port,16,address,value)
  if result!=self.ok or error&0x7f:raise RuntimeError(f'ID16 write{address}: result={result}, error={error}')

 def health(self):
  for i in (*ARM,16):
   hw=self.read(i,70,1)
   if hw:raise RuntimeError(f'ID{i} Hardware Error=0x{hw:02X}')
   if self.read(i,146,1)>=60:raise RuntimeError(f'ID{i}: temperature >=60C')
   volts=self.read(i,144,2)/10;low,high=(10,13) if i<=13 else (3.7,6)
   if not low<=volts<=high:raise RuntimeError(f'ID{i}: voltage {volts}V')
   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f'ID{i}: arm torque OFF')
  if self.read(16,0,2)!=1200 or self.read(16,11,1)!=5:
   raise RuntimeError('ID16 must be model1200, mode5; no automatic mode change')
  if self.read(16,10,1)&12 or self.read(16,98,1):
   raise RuntimeError('ID16: unexpected profile type/auto torque/watchdog')
  if self.read(16,38,2)!=600 or not self.read(16,63,1)&0x20:
   raise RuntimeError('ID16: Current Limit600 and overload shutdown required')
  p=signed(self.read(16,132,4))
  self.grip_status=dict(position=p,current_mA=signed(self.read(16,126,2),16),
                        goal_current_mA=signed(self.read(16,102,2),16))
  if self.phase=='open' and not 2850<=p<=3150:
   raise RuntimeError('Start/return requires empty open gripper near3000')
  if self.phase=='released' and (self.read(16,64,1)!=0 or not 1900<=p<=3150):
   raise RuntimeError('Released transit requires ID16 torqueOFF and bounded finger position')
  if self.phase in ('holding','closing','opening','releasing') and self.read(16,64,1)!=1:
   raise RuntimeError('ID16 torque OFF during grasp/release')
  if self.phase=='holding':
   if self.read(16,116,4)!=self.grip_baseline or self.read(16,102,2)!=150 or abs(p-self.grip_baseline)>75:
    raise RuntimeError('Hold settings changed or finger position drift >75; operator must inspect')

 def prompt(self,message):
  print('\n'+message,flush=True)
  if input('Enter = continue; anything else = STOP: ').strip():raise KeyboardInterrupt

 def to_pose(self,name):
  self.complete=False
  self.health();q=self.positions()
  if not all(BOUNDS[i][0]<=q[i]<=BOUNDS[i][1] for i in ARM):
   raise RuntimeError('Arm position outside taught neighborhood')
  # The existing motion routine retains its original tracking and arrival checks.
  vel={i:min(15,self.read(i,44,4)) for i in ARM}
  if min(vel.values())<=0:raise RuntimeError('Arm velocity limit0')
  acc={i:8 for i in ARM}
  self.event('stage',pose=name)
  if name=='transport' and self.phase=='holding':
   # This is an approximate joint checkpoint, NEVER automatic clearance proof.
   # Actual height is a mandatory operator gate before basket movement.
   saved=dict(POSE_TOL)
   try:
    POSE_TOL[12]=75;POSE_TOL[13]=75
    self.event('transport_checkpoint_tolerance',tolerance=dict(POSE_TOL),
               note='Only held transport checkpoint; actual height must be confirmed')
    self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)
   finally:
    POSE_TOL.clear();POSE_TOL.update(saved)
   began=time.monotonic();settled=None
   while True:
    time.sleep(0.15);self.health();now=time.monotonic()
    if all(abs(signed(self.read(i,128,4)))<=5 for i in ARM):
     if settled is None:settled=now
     if now-settled>=0.6:break
    else:settled=None
    if now-began>5:raise RuntimeError('Transport did not settle; inspect actual pose')
   self.event('transport_height_check_required',actual=self.positions())
  else:
   self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)

 def gripper(self,target):
  if target not in (2100,3000):raise RuntimeError('Only taught gripper endpoints allowed')
  self.health()
  if self.log is None:
   self.log_path.parent.mkdir(parents=True,exist_ok=True)
   self.log=self.log_path.open('a',encoding='utf-8')
  self.active=True
  start=signed(self.read(16,132,4));arm=self.positions()
  if self.gripper_saved is None:
   self.gripper_saved=[self.read(16,108,4),self.read(16,112,4),self.read(16,102,2)]
   self.event('original_gripper_ram',values=self.gripper_saved)
  self.grip_write(108,4,8);self.grip_write(112,4,min(15,self.read(16,44,4)))
  if self.read(16,112,4)==0:raise RuntimeError('ID16 profile velocity0')
  self.grip_write(102,2,600)
  if not self.read(16,64,1):
   self.grip_write(116,4,start);self.grip_write(64,1,1)
  self.phase='closing' if target==2100 else 'opening'
  self.grip_write(116,4,target)
  self.event('gripper_start',target=target,start=start)
  began=time.monotonic();history=[]
  while True:
   time.sleep(0.1);self.health();now=time.monotonic()
   p=self.grip_status['position'];q=self.positions()
   if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError('Arm drift during gripper movement')
   if self.read(16,116,4)!=target:raise RuntimeError('Gripper target changed externally')
   self.event('gripper_sample',target=target,**self.grip_status)
   if target==3000:
    if 2900<=p<=3150:
     # Release is only called over the supported table or destination bin.
     # Do not keep pressing toward3000 when approximate open was accepted.
     self.grip_write(64,1,0)
     if self.read(16,64,1)!=0:raise RuntimeError('Release torque OFF not confirmed')
     self.grip_write(102,2,150)
     self.phase='open';self.grip_baseline=None
     self.event('release_command_complete',actual=p,torque=0,goal_current=150)
     return
   else:
    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]
    still=len(history)>=4 and history[-1][0]-history[0][0]>=0.45 and max(v for _,v in history)-min(v for _,v in history)<=8
    loaded=abs(self.grip_status['current_mA'])>=40
    if still and loaded and abs(p-start)>=50:
     if not 2140<=p<=2350:raise RuntimeError(f'Unexpected contact position {p}; inspect sponge placement')
     self.grip_write(116,4,p);self.grip_write(102,2,150)
     self.grip_baseline=p;self.phase='holding'
     self.event('contact_candidate',position=p,hold_goal=p,hold_current=150,
                note='Position/current heuristic; operator must assess grasp')
     return
    if abs(p-target)<=25:raise RuntimeError('Closed to target without expected sponge contact')
   if now-began>8:raise RuntimeError('Gripper timeout; no retry/current increase')

 def release_partial(self):
  """Experimental partial release at bin; operator confirms actual drop."""
  self.health()
  if self.phase!='holding':raise RuntimeError('Partial release requires an established grasp at bin')
  start=signed(self.read(16,132,4));arm=self.positions()
  target=min(2650,start+180)
  self.phase='releasing';self.grip_write(102,2,300);self.grip_write(116,4,target)
  self.event('partial_release_start',start=start,target=target,current_ceiling=300)
  began=time.monotonic();history=[]
  try:
   while True:
    time.sleep(0.1);self.health();now=time.monotonic()
    p=self.grip_status['position'];q=self.positions()
    if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError('Arm moved during release')
    self.event('partial_release_sample',**self.grip_status)
    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]
    stable=(len(history)>=4 and history[-1][0]-history[0][0]>=0.4
            and max(v for _,v in history)-min(v for _,v in history)<=8)
    if p-start>=120 or (p-start>=30 and stable):
     self.grip_write(64,1,0)
     if self.read(16,64,1)!=0:raise RuntimeError('Partial release torqueOFF not confirmed')
     self.grip_write(102,2,150);self.phase='released'
     self.event('partial_release_candidate',actual=p,opening_delta=p-start,torque=0,
                reason='travel120' if p-start>=120 else 'partial_travel_then_stopped',
                note='NOT proof of drop; operator must verify before retreat')
     return
    if now-began>1.5 and p-start<15:raise RuntimeError('Partial opening stalled; no force increase')
    if now-began>4:raise RuntimeError('Partial opening timeout; no retry')
  except BaseException:
   try:self.grip_write(64,1,0)
   except Exception as exc:print('Release torqueOFF check needed:',exc,flush=True)
   raise

 def close(self):
  if self.active and not self.cycle_done:
   self.hold()
   print('STOP: arm hold requested; gripper unchanged. Stabilize sponge promptly; no automatic release.',flush=True)
  elif self.cycle_done:
   print('Final taught goals remain active; gripper OPEN; A8/V15 retained.',flush=True)
  if self.log:self.log.close()
  self.port.closePort()


def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--port',default='/dev/ttyACM0')
 p.add_argument('--run',action='store_true')
 p.add_argument('--lift-only',action='store_true',help='At center-grasp pose: close, small12-only lift, hold5s, lower, reopen; no basket travel')
 p.add_argument('--from-grasp',action='store_true',help='Start empty/open at center-grasp pose; close150 hold, transport, mandatory height gate, red bin, return')
 p.add_argument('--bin',choices=('red','blue','green'),default='red',help='Manually select destination; no camera/color inference')
 p.add_argument('--recover-release',action='store_true',help='Block already in bin, gripper torqueOFF after reset: retreat to transport, fully open there, observe')
 p.add_argument('--empty-route',action='store_true',help='Empty open gripper, ID16 torqueOFF: transport -> selected bin -> transport -> observe; no gripper writes')
 p.add_argument('--log',default='/tmp/omx_red_cycle_log.jsonl')
 args=p.parse_args();r=CycleRobot(args)
 try:
  print('OMX red cycle v1.7 - partial stop checkpoint / full open at transport',flush=True)
  if args.recover_release:r.phase='released'
  q,acc,vel=r.inspect();source=nearest_pose(q)
  r.event('preflight',source=source,positions=q,gripper=r.grip_status)
  if args.recover_release:
   if args.empty_route or args.from_grasp or args.lift_only:raise RuntimeError('Use --recover-release by itself')
   if source not in ('red','blue','green','transport'):raise RuntimeError('Recovery starts at a taught bin or transport pose')
   if not args.run:
    print('READ ONLY: released recovery checked; no writes.');return
   r.prompt('RECOVERY: confirm sponge already dropped into bin and gripper is EMPTY, ID16 torqueOFF, fault cleared. Watch partial-open fingers during retreat. Next: transport -> full open -> observe.')
   if source!='transport':r.to_pose('transport')
   r.gripper(3000);r.to_pose('observe');r.cycle_done=True
   r.event('release_recovery_complete');return

  if args.empty_route:
   if args.lift_only or args.from_grasp:raise RuntimeError('Use --empty-route by itself with --bin')
   if r.read(16,64,1)!=0:raise RuntimeError('Empty route requires gripper OPEN with ID16 torqueOFF; do not leave opening force active')
   if not args.run:
    print('READ ONLY: empty-route preflight complete; no writes.');return
   r.prompt(f'NEW LAYOUT empty test to {args.bin}. No sponge held, ID16 torqueOFF. Watch entire path; Ctrl+C requests stop. Transport -> bin -> transport -> observe.')
   if source!='transport':r.to_pose('transport')
   r.to_pose(args.bin);r.to_pose('transport');r.to_pose('observe')
   r.cycle_done=True
   r.event('empty_route_complete',destination=args.bin,note='Operator must verify actual clearance; no grasp/release commands')
   return
  if args.lift_only and args.from_grasp:raise RuntimeError('Choose --lift-only or --from-grasp')
  if args.lift_only:
   if source!='grasp':raise RuntimeError('--lift-only starts at taught center-grasp pose, empty open gripper; no automatic positioning')
   if not args.run:
    print('READ ONLY: lift-only preflight complete, no writes.');return
   r.prompt('Sponge rests on stopped turntable at taught center. Clear hands. Close -> small12-only lift -> hold5s -> lower -> open. No basket travel.')
   r.gripper(2100);r.to_pose('test_lift')
   began=time.monotonic()
   while time.monotonic()-began<5:
    time.sleep(0.15);r.health()
    r.event('lift_hold',gripper=r.grip_status,positions=r.positions())
   r.to_pose('grasp');r.gripper(3000);r.cycle_done=True
   r.event('lift_trial_complete',note='Operator must verify actual lift/no slip; no basket trial')
   return
  if args.from_grasp and source!='grasp':raise RuntimeError('--from-grasp requires the taught grasp pose, empty open gripper')
  if not args.from_grasp and source not in ('red','blue','green','observe','transport'):
   raise RuntimeError('Start empty/open at a taught bin, transport or observation pose')
  if not args.run:
   print('READ ONLY complete. No writes. --run starts one integrated trial.');return
  if args.from_grasp:
   r.prompt(f'Arm already at center-grasp pose. Place ONE sponge on stopped turntable center; manually selected bin={args.bin}; clear hands; Wizard must disconnect. Next: close -> hold150 -> transport.')
  else:
   r.prompt('Clear work area. First return EMPTY to observation via transport. No sponge held; Wizard must disconnect.')
   if source in ('red','blue','green'):r.to_pose('transport')
   if source!='observe':r.to_pose('observe')
   r.prompt(f'Place ONE sponge at center guide of STOPPED turntable; manually selected bin={args.bin}; clear hands. Next: transport -> grasp -> close -> lift.')
   r.to_pose('transport');r.to_pose('grasp')
  r.gripper(2100);r.to_pose('transport')
  r.prompt(f'HEIGHT CHECK: sponge is held and its bottom AND gripper clear basket rim by ~30mm (desk height>=110mm). Enter ONLY if clearance is actually present. Next: {args.bin} basket -> release -> return.')
  r.to_pose(args.bin);r.release_partial()
  r.prompt('DROP CHECK: sponge actually fell inside the selected bin, fingers are clear. Enter ONLY after confirming drop. Next: retreat to transport with gripper torqueOFF, then fully open away from bin.')
  r.to_pose('transport');r.gripper(3000);r.to_pose('observe')
  r.cycle_done=True
  r.event('cycle_complete',destination=args.bin,note='Command sequence complete; operator must verify actual placement; manual bin choice, no camera link')
  print('Log:',args.log,flush=True)
 finally:r.close()


if __name__=='__main__':
 try:main()
 except KeyboardInterrupt:print('\nTrial stopped; no automatic return.',flush=True)
 except Exception as exc:raise SystemExit(f'ERROR: {exc}')
