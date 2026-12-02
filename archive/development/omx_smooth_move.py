#!/usr/bin/env python3
"""OMX-F smooth one-segment taught-pose test. No camera/IK/collision planner.
Default reads and prints a plan only. --run requires an operator Enter.
Default requires an empty open gripper. --loaded requires a visually verified
sponge grasp already established in Wizard at goal2100, mode5, current<=600.
Loaded routes: grasp<->transport and transport<->red only; NO automatic release.
ID16 is READ ONLY: no gripper, torque, current, mode, EEPROM or reboot writes.
Use the unchanged Nov17 layout. Manually verified endpoints do not establish
clearance for the joint-interpolated path. Watch each trial.
Restores the v1.3 streamed quintic motion; loaded lift was not yet validated.
Slow RAM arm profiles remain applied on exit; original values are logged.
Ctrl+C requests arm hold, NOT torque-off or an emergency stop. USB loss may
prevent stopping; a held gravity load can still overload a stopped motor.
"""
import argparse
import json
import math
from pathlib import Path
import time

POSES = {
 'observe': {11:2000,12:1650,13:1700,14:3000,15:2000},
 'grasp': {11:2050,12:2100,13:2050,14:2800,15:2000},
 'transport': {11:2050,12:2000,13:1900,14:2800,15:2000},
 'red': {11:3150,12:1800,13:2200,14:2900,15:2000},
 'blue': {11:2800,12:1850,13:2150,14:2900,15:2000},
 'green': {11:2600,12:2100,13:1800,14:2900,15:2000},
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
  self.log=self.log_path.open('a',encoding='utf-8')
  self.event('original_profiles',profiles=self.original)
  self.active=True
  self.hold()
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


def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--port',default='/dev/ttyACM0')
 p.add_argument('--target',choices=POSES,default='transport')
 p.add_argument('--run',action='store_true')
 p.add_argument('--restore-profiles',action='store_true',help='Only restore arm A8/V15 RAM profiles; no motion-goal/torque/ID16 writes')
 p.add_argument('--loaded',action='store_true',help='Carry an already-grasped sponge; ID16 remains read-only; NO auto-release')
 p.add_argument('--log',default='/tmp/omx_smooth_move_log.jsonl')
 args=p.parse_args();r=Robot(args)
 try:
  print('OMX smooth move v1.7 - rollback / stationary profile restore / no ID16 writes',flush=True)
  if args.restore_profiles:
   if args.run or args.loaded:raise RuntimeError('Use --restore-profiles by itself')
   r.restore_profiles();return
  q,acc,vel=r.inspect()
  r.event('current_pose',positions=q,start_tolerance=START_POSE_TOL,arrival_tolerance=POSE_TOL)
  source=nearest_pose(q)
  if not route_ok(source,args.target):raise RuntimeError('Use transport as the intermediate pose; no direct basket/observe moves')
  if args.loaded and (source,args.target) not in {('grasp','transport'),('transport','grasp'),('transport','red'),('red','transport')}:
   raise RuntimeError('Loaded trial only allows grasp<->transport or transport<->red')
  target=POSES[args.target];seconds=duration(q,target,vel)
  r.event('plan',source=source,target=args.target,current=q,goal=target,minimum_seconds=round(seconds,2),profile_accel=acc,profile_velocity=vel,loaded=args.loaded,gripper=r.grip_status)
  if not args.run:
   print('READ ONLY: no writes. Add --run for one operator-confirmed empty trial.');return
  if source==args.target:raise RuntimeError('Already at target neighborhood; choose a different taught pose')
  print('Wizard/ROS must disconnect; unchanged layout.\nWatch entire path; endpoints alone do not verify this interpolated path. Ctrl+C requests hold.',flush=True)
  if args.loaded:
   print('LOADED: visually verify sponge held before Enter. No automatic opening/torque OFF, including on abort. Hardware shutdown can release grasp. Operator must handle a stopped loaded arm promptly.',flush=True)
  else:print('EMPTY gripper must be open.',flush=True)
  if input('Enter = execute this ONE segment; anything else = cancel: ').strip():return
  q2,acc,vel=r.inspect()
  if max(abs(q2[i]-q[i]) for i in ARM)>15:raise RuntimeError('Pose moved during prompt; inspect before restarting')
  r.move(q2,target,seconds,acc,vel)
 finally:r.close()


if __name__=='__main__':
 try:main()
 except KeyboardInterrupt:print('\nStopped; best-effort arm hold, no automatic return.',flush=True)
 except Exception as exc:raise SystemExit(f'ERROR: {exc}')
