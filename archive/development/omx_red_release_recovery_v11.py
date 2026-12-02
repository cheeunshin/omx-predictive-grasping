#!/usr/bin/env python3
"""OMX-F release recovery v1.1, optional EMPTY gripper-only opening.

Requires MANUAL ID16 reboot completed, hardware error0 and torqueOFF, fingers
near2220, arm holding the existing RED pose. Does not reboot/change EEPROM.
Default read-only. --run opens once toward3000 using profile8/15/current600,
same ceiling as B. Stalled opening is stopped early; no retries/force increase.
After actual drop confirmation: transport -> observation with open torqueON.
This is a RECOVERY after a failed trial, not an error-free full-cycle result.
--empty-open-only: user has removed the sponge. No taught-pose matching and
NO arm writes, including abort/hold writes. Health/stationary checks retained.
Open once and stop at current arm pose; NO transport/observation return.
"""

CONTROLLER_SOURCE = '#!/usr/bin/env python3\n"""OMX integrated single-cycle trial v1.5, relocated basket poses.\nFixed taught center, stopped turntable, unchanged layout; NO camera/color/IK link.\nRetains v1.3 streamed quintic arm motion and A8/V15. New: controlled ID16\nopen/close and one coordinated sequence. Default is read-only.\nOperator must confirm transport height before basket travel; Ctrl+C requests\nbest-effort arm hold, NOT emergency stop. Never auto-release on abort.\n"""\nimport argparse\nimport json\nimport math\nfrom pathlib import Path\nimport time\n\nPOSES = {\n \'test_lift\': {11:2050,12:2000,13:2050,14:2800,15:2000},\n \'observe\': {11:2000,12:1650,13:1700,14:3000,15:2000},\n \'grasp\': {11:2050,12:2100,13:2050,14:2800,15:2000},\n \'transport\': {11:2050,12:1800,13:1900,14:2800,15:2000},\n \'red\': {11:3150,12:1800,13:2100,14:2800,15:2000},\n \'blue\': {11:2850,12:1800,13:2100,14:2800,15:2000},\n \'green\': {11:2650,12:2100,13:1700,14:2800,15:2000},\n}\nARM = tuple(range(11,16))\nBOUNDS = {11:(1850,3250),12:(1500,2200),13:(1600,2300),14:(2700,3100),15:(1900,2100)}\nSTART_TOL, FOLLOW_TOL = 50, 100\n# ID14\'s observed +65 offset is accepted as approximate arrival, not exact tracking.\nPOSE_TOL = {11:50, 12:50, 13:50, 14:75, 15:50}\nSTART_POSE_TOL = {11:60, 12:60, 13:60, 14:90, 15:60}\nPROFILE_ACCEL, PROFILE_VELOCITY = 8, 15\nPEAK_SPEED, PEAK_ACCEL, MIN_SECONDS = 140.0, 120.0, 6.0\n\n\ndef signed(v,bits=32):\n return v-(1<<bits) if v >= 1<<(bits-1) else v\n\n\ndef blend(t):\n return 10*t**3-15*t**4+6*t**5\n\n\ndef duration(start,target,velocity_raw):\n delta=max(abs(target[i]-start[i]) for i in ARM)\n speed=min(PEAK_SPEED,0.9*min(velocity_raw.values())*0.229*4096/60)\n return max(MIN_SECONDS,1.875*delta/speed,math.sqrt((10/math.sqrt(3))*delta/PEAK_ACCEL))\n\n\ndef nearest_pose(q):\n candidates=[(max(abs(q[i]-p[i])/START_POSE_TOL[i] for i in ARM),name) for name,p in POSES.items()]\n error,name=min(candidates)\n if error>1:\n  raise RuntimeError(f\'Unknown start pose; closest={name}, tolerance ratio={error:.2f}. Establish a taught pose in Wizard.\')\n return name\n\n\ndef route_ok(source,target):\n return source==target or \'transport\' in (source,target)\n\n\nclass Robot:\n def __init__(self,args):\n  from dynamixel_sdk import PortHandler,PacketHandler,GroupSyncWrite,COMM_SUCCESS\n  self.port=PortHandler(args.port);self.packet=PacketHandler(2.0);self.ok=COMM_SUCCESS\n  self.group=GroupSyncWrite(self.port,self.packet,116,4)\n  self.active=False;self.complete=False;self.original={};self.log=None\n  self.loaded=args.loaded;self.grip_baseline=None;self.grip_status={}\n  if not self.port.openPort():raise RuntimeError(\'Cannot open port\')\n  if not self.port.setBaudRate(1000000):\n   self.port.closePort();raise RuntimeError(\'Cannot set 1Mbps\')\n  self.log_path=Path(args.log)\n\n def read(self,i,addr,size):\n  v,result,error=getattr(self.packet,f\'read{size}ByteTxRx\')(self.port,i,addr)\n  if result!=self.ok or error&0x7f:\n   raise RuntimeError(f\'ID{i} read{addr}: {self.packet.getTxRxResult(result)}, error={error}\')\n  return v\n\n def write(self,i,addr,size,value):\n  if i not in ARM or addr not in (108,112,116):\n   raise RuntimeError(\'Write blocked: arm RAM profile/position registers only\')\n  result,error=getattr(self.packet,f\'write{size}ByteTxRx\')(self.port,i,addr,value)\n  if result!=self.ok or error&0x7f:\n   raise RuntimeError(f\'ID{i} write{addr}: {self.packet.getTxRxResult(result)}, error={error}\')\n\n def event(self,name,**values):\n  record=dict(event=name,monotonic_s=time.monotonic(),**values)\n  print(json.dumps(record),flush=True)\n  if self.log:self.log.write(json.dumps(record)+\'\\n\');self.log.flush()\n\n def positions(self):return {i:signed(self.read(i,132,4)) for i in ARM}\n\n def health(self):\n  for i in (*ARM,16):\n   hw=self.read(i,70,1)\n   if hw:raise RuntimeError(f\'ID{i} Hardware Error=0x{hw:02X}\')\n   temp=self.read(i,146,1)\n   if temp>=60:raise RuntimeError(f\'ID{i} temperature={temp}C\')\n   volts=self.read(i,144,2)/10\n   low,high=(10,13) if i<=13 else (3.7,6)\n   if not low<=volts<=high:raise RuntimeError(f\'ID{i} voltage={volts}V\')\n   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i} torque OFF; establish arm hold in Wizard\')\n  position=signed(self.read(16,132,4))\n  if self.loaded:\n   if self.read(16,11,1)!=5 or self.read(16,64,1)!=1:\n    raise RuntimeError(\'Loaded test requires ID16 mode5 and torque ON; no automatic changes\')\n   if self.read(16,116,4)!=2100:\n    raise RuntimeError(\'Loaded test requires the manually verified gripper goal2100\')\n   current_goal=signed(self.read(16,102,2),16)\n   if not 0<current_goal<=600 or self.read(16,38,2)>600:\n    raise RuntimeError(\'Loaded test requires positive Goal Current <=600 and Current Limit <=600\')\n   if not self.read(16,63,1)&0x20:\n    raise RuntimeError(\'ID16 overload shutdown must be enabled\')\n   if not 2000<=position<=2600:\n    raise RuntimeError(f\'Gripper position {position} outside expected grasp neighborhood\')\n   if self.grip_baseline is None:self.grip_baseline=position\n   if abs(position-self.grip_baseline)>100:\n    raise RuntimeError(\'Gripper position changed >100 during loaded test; inspect grasp. No automatic release.\')\n   self.grip_status=dict(position=position,baseline=self.grip_baseline,\n                         current_mA=signed(self.read(16,126,2),16),\n                         goal_current_mA=current_goal,pwm=signed(self.read(16,124,2),16))\n  elif not 2850<=position<=3150:\n   raise RuntimeError(\'Empty gripper must already be OPEN near 3000. No ID16 commands are sent.\')\n\n def inspect(self):\n  self.health();q=self.positions();vel={};acc={}\n  for i in ARM:\n   if self.read(i,11,1)!=4:raise RuntimeError(f\'ID{i}: expected mode4\')\n   if self.read(i,10,1)&12:raise RuntimeError(f\'ID{i}: expected velocity-based profile, auto torque-on disabled\')\n   if self.read(i,98,1):raise RuntimeError(f\'ID{i}: watchdog enabled; review before interactive test\')\n   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f\'ID{i} outside taught neighborhood\')\n   a,v=self.read(i,108,4),self.read(i,112,4)\n   self.original[i]=(a,v)\n   # Explicit moderate test profile; original RAM values remain logged.\n   acc[i]=PROFILE_ACCEL\n   vel[i]=PROFILE_VELOCITY\n   vel[i]=min(vel[i],self.read(i,44,4))\n   if vel[i]<=0:raise RuntimeError(f\'ID{i}: velocity limit zero\')\n  return q,acc,vel\n\n def send(self,q):\n  self.group.clearParam()\n  for i in ARM:\n   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f\'ID{i}: target out of bounds\')\n   if not self.group.addParam(i,list((q[i]&0xffffffff).to_bytes(4,\'little\'))):\n    raise RuntimeError(\'Sync write build failed\')\n  result=self.group.txPacket();self.group.clearParam()\n  if result!=self.ok:raise RuntimeError(self.packet.getTxRxResult(result))\n\n def hold(self):\n  # Preserve gravity-supporting torque; do not change the gripper at all.\n  for i in ARM:\n   try:self.write(i,116,4,signed(self.read(i,132,4)))\n   except Exception as exc:print(f\'HOLD FAILED ID{i}: {exc}\',flush=True)\n\n def restore_profiles(self):\n  """Restore only arm RAM A8/V15, without goal/torque/gripper writes."""\n  pending=[]\n  for i in ARM:\n   if self.read(i,70,1):raise RuntimeError(f\'ID{i}: hardware fault; restoration blocked\')\n   if self.read(i,11,1)!=4 or self.read(i,10,1)&12:\n    raise RuntimeError(f\'ID{i}: unexpected mode/profile type; no automatic mode change\')\n   if self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i}: establish arm hold first\')\n   actual=signed(self.read(i,132,4));goal=signed(self.read(i,116,4))\n   if not BOUNDS[i][0]<=actual<=BOUNDS[i][1] or not BOUNDS[i][0]<=goal<=BOUNDS[i][1]:\n    raise RuntimeError(f\'ID{i}: position/goal outside taught bounds; restoration blocked\')\n   if abs(actual-goal)>100:\n    raise RuntimeError(f\'ID{i}: goal differs >100; inspect before changing profiles\')\n   if abs(signed(self.read(i,128,4)))>5:\n    raise RuntimeError(f\'ID{i}: still moving; wait for stop before restoring profiles\')\n   old=(self.read(i,108,4),self.read(i,112,4))\n   velocity=min(PROFILE_VELOCITY,self.read(i,44,4))\n   if velocity<=0:raise RuntimeError(f\'ID{i}: velocity limit zero\')\n   pending.append((i,old,velocity,actual,goal))\n  time.sleep(0.3)\n  for i,old,velocity,actual,goal in pending:\n   if abs(signed(self.read(i,132,4))-actual)>5 or abs(signed(self.read(i,128,4)))>5:\n    raise RuntimeError(f\'ID{i}: position not stable; restoration blocked\')\n   if signed(self.read(i,116,4))!=goal:\n    raise RuntimeError(f\'ID{i}: external goal change; disconnect other controllers\')\n  for i,old,velocity,actual,goal in pending:\n   self.write(i,108,4,PROFILE_ACCEL);self.write(i,112,4,velocity)\n   if self.read(i,108,4)!=PROFILE_ACCEL or self.read(i,112,4)!=velocity:\n    raise RuntimeError(f\'ID{i}: restored profile readback failed\')\n   self.event(\'profile_restored\',id=i,before=old,after=[PROFILE_ACCEL,velocity],\n              actual=actual,unchanged_goal=goal)\n  print(\'PROFILE RESTORE COMPLETE: arm A8/V15 (subject to velocity limit); no goal/torque/ID16 writes.\',flush=True)\n\n def move(self,start,target,seconds,acc,vel):\n  # Rollback: v1.3 streamed quintic trajectory, same timings and tolerances.\n  self.log_path.parent.mkdir(parents=True,exist_ok=True)\n  if self.log is None:self.log=self.log_path.open(\'a\',encoding=\'utf-8\')\n  self.event(\'original_profiles\',profiles=self.original)\n  self.active=True\n  for i in ARM:\n   self.write(i,108,4,acc[i]);self.write(i,112,4,vel[i])\n   if self.read(i,108,4)!=acc[i] or self.read(i,112,4)!=vel[i]:\n    raise RuntimeError(f\'ID{i}: profile readback mismatch\')\n  start=self.positions();seconds=max(seconds,duration(start,target,vel))\n  self.event(\'move_start\',method=\'streamed_quintic_rollback\',start=start,target=target,\n             seconds=seconds,profile_accel=acc,profile_velocity=vel)\n  phase=0.0;last_check=-1.0;next_tick=time.monotonic()\n  while phase<seconds:\n   time.sleep(max(0,next_tick-time.monotonic()))\n   phase=min(seconds,phase+0.05)\n   s=blend(phase/seconds)\n   command={i:round(start[i]+(target[i]-start[i])*s) for i in ARM}\n   self.send(command)\n   if phase-last_check>=0.25 or phase>=seconds:\n    self.health();q=self.positions()\n    for i in ARM:\n     if abs(q[i]-command[i])>FOLLOW_TOL:raise RuntimeError(f\'ID{i}: following error >{FOLLOW_TOL}\')\n    self.event(\'sample\',phase_s=phase,positions=q,commanded=command,gripper=self.grip_status)\n    last_check=phase\n   next_tick=time.monotonic()+0.05\n  deadline=time.monotonic()+8\n  while True:\n   self.health();q=self.positions()\n   if all(abs(q[i]-target[i])<=POSE_TOL[i] for i in ARM):break\n   if time.monotonic()>deadline:raise RuntimeError(f\'Arrival timeout: {q}\')\n   time.sleep(0.2)\n  self.complete=True\n  self.event(\'move_complete\',positions=q,errors={i:q[i]-target[i] for i in ARM},gripper=self.grip_status,\n             note=\'v1.3 approximate arrival restored; physical height must be verified before basket travel\')\n\n def close(self):\n  if self.active:\n   self.hold()\n   print(\'Arm held at measured pose. Slow RAM profiles remain; ID16 unchanged.\',flush=True)\n  if self.log:self.log.close()\n  self.port.closePort()\n\n\nclass CycleRobot(Robot):\n def __init__(self,args):\n  args.loaded=False\n  super().__init__(args)\n  self.phase=\'open\';self.cycle_done=False;self.gripper_saved=None\n\n def grip_write(self,address,size,value):\n  if address not in (64,102,108,112,116):raise RuntimeError(\'ID16 write address blocked\')\n  result,error=getattr(self.packet,f\'write{size}ByteTxRx\')(self.port,16,address,value)\n  if result!=self.ok or error&0x7f:raise RuntimeError(f\'ID16 write{address}: result={result}, error={error}\')\n\n def health(self):\n  for i in (*ARM,16):\n   hw=self.read(i,70,1)\n   if hw:raise RuntimeError(f\'ID{i} Hardware Error=0x{hw:02X}\')\n   if self.read(i,146,1)>=60:raise RuntimeError(f\'ID{i}: temperature >=60C\')\n   volts=self.read(i,144,2)/10;low,high=(10,13) if i<=13 else (3.7,6)\n   if not low<=volts<=high:raise RuntimeError(f\'ID{i}: voltage {volts}V\')\n   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i}: arm torque OFF\')\n  if self.read(16,0,2)!=1200 or self.read(16,11,1)!=5:\n   raise RuntimeError(\'ID16 must be model1200, mode5; no automatic mode change\')\n  if self.read(16,10,1)&12 or self.read(16,98,1):\n   raise RuntimeError(\'ID16: unexpected profile type/auto torque/watchdog\')\n  if self.read(16,38,2)!=600 or not self.read(16,63,1)&0x20:\n   raise RuntimeError(\'ID16: Current Limit600 and overload shutdown required\')\n  p=signed(self.read(16,132,4))\n  self.grip_status=dict(position=p,current_mA=signed(self.read(16,126,2),16),\n                        goal_current_mA=signed(self.read(16,102,2),16),voltage_V=self.read(16,144,2)/10,pwm=signed(self.read(16,124,2),16))\n  if self.phase==\'open\' and not 2850<=p<=3150:\n   raise RuntimeError(\'Start/return requires empty open gripper near3000\')\n  if self.phase==\'released\' and (self.read(16,64,1)!=0 or not 1900<=p<=3150):\n   raise RuntimeError(\'Released transit requires ID16 torqueOFF and bounded finger position\')\n  if self.phase in (\'holding\',\'closing\',\'opening\',\'releasing\') and self.read(16,64,1)!=1:\n   raise RuntimeError(\'ID16 torque OFF during grasp/release\')\n  if self.phase==\'holding\':\n   if self.read(16,116,4)!=self.grip_baseline or self.read(16,102,2)!=150 or abs(p-self.grip_baseline)>75:\n    raise RuntimeError(\'Hold settings changed or finger position drift >75; operator must inspect\')\n\n def prompt(self,message):\n  print(\'\\n\'+message,flush=True)\n  if input(\'Enter = continue; anything else = STOP: \').strip():raise KeyboardInterrupt\n\n def to_pose(self,name):\n  self.complete=False\n  self.health();q=self.positions()\n  if not all(BOUNDS[i][0]<=q[i]<=BOUNDS[i][1] for i in ARM):\n   raise RuntimeError(\'Arm position outside taught neighborhood\')\n  # The existing motion routine retains its original tracking and arrival checks.\n  vel={i:min(15,self.read(i,44,4)) for i in ARM}\n  if min(vel.values())<=0:raise RuntimeError(\'Arm velocity limit0\')\n  acc={i:8 for i in ARM}\n  self.event(\'stage\',pose=name)\n  if name==\'transport\' and self.phase==\'holding\':\n   # This is an approximate joint checkpoint, NEVER automatic clearance proof.\n   # Actual height is a mandatory operator gate before basket movement.\n   saved=dict(POSE_TOL)\n   try:\n    POSE_TOL[12]=75;POSE_TOL[13]=75\n    self.event(\'transport_checkpoint_tolerance\',tolerance=dict(POSE_TOL),\n               note=\'Only held transport checkpoint; actual height must be confirmed\')\n    self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)\n   finally:\n    POSE_TOL.clear();POSE_TOL.update(saved)\n   began=time.monotonic();settled=None\n   while True:\n    time.sleep(0.15);self.health();now=time.monotonic()\n    if all(abs(signed(self.read(i,128,4)))<=5 for i in ARM):\n     if settled is None:settled=now\n     if now-settled>=0.6:break\n    else:settled=None\n    if now-began>5:raise RuntimeError(\'Transport did not settle; inspect actual pose\')\n   self.event(\'transport_height_check_required\',actual=self.positions())\n  else:\n   self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)\n\n def gripper(self,target):\n  if target not in (2100,3000):raise RuntimeError(\'Only taught gripper endpoints allowed\')\n  self.health()\n  if self.log is None:\n   self.log_path.parent.mkdir(parents=True,exist_ok=True)\n   self.log=self.log_path.open(\'a\',encoding=\'utf-8\')\n  self.active=True\n  start=signed(self.read(16,132,4));arm=self.positions()\n  if self.gripper_saved is None:\n   self.gripper_saved=[self.read(16,108,4),self.read(16,112,4),self.read(16,102,2)]\n   self.event(\'original_gripper_ram\',values=self.gripper_saved)\n  self.grip_write(108,4,8);self.grip_write(112,4,min(15,self.read(16,44,4)))\n  if self.read(16,112,4)==0:raise RuntimeError(\'ID16 profile velocity0\')\n  self.grip_write(102,2,600)\n  if not self.read(16,64,1):\n   self.grip_write(116,4,start);self.grip_write(64,1,1)\n  self.phase=\'closing\' if target==2100 else \'opening\'\n  self.grip_write(116,4,target)\n  self.event(\'gripper_start\',target=target,start=start)\n  began=time.monotonic();history=[]\n  while True:\n   time.sleep(0.1);self.health();now=time.monotonic()\n   p=self.grip_status[\'position\'];q=self.positions()\n   if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError(\'Arm drift during gripper movement\')\n   if self.read(16,116,4)!=target:raise RuntimeError(\'Gripper target changed externally\')\n   self.event(\'gripper_sample\',target=target,**self.grip_status)\n   if target==3000:\n    if 2900<=p<=3150:\n     # B trial: retain goal3000 and torqueON, same approximate-open tolerance.\n     self.phase=\'open\';self.grip_baseline=None\n     self.event(\'release_command_complete\',actual=p,target=3000,torque=self.read(16,64,1),\n                goal_current=self.read(16,102,2),variant=\'B_keep_open_on\')\n     return\n   else:\n    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]\n    still=len(history)>=4 and history[-1][0]-history[0][0]>=0.45 and max(v for _,v in history)-min(v for _,v in history)<=8\n    loaded=abs(self.grip_status[\'current_mA\'])>=40\n    if still and loaded and abs(p-start)>=50:\n     if not 2140<=p<=2350:raise RuntimeError(f\'Unexpected contact position {p}; inspect sponge placement\')\n     self.grip_write(116,4,p);self.grip_write(102,2,150)\n     self.grip_baseline=p;self.phase=\'holding\'\n     self.event(\'contact_candidate\',position=p,hold_goal=p,hold_current=150,\n                note=\'Position/current heuristic; operator must assess grasp\')\n     return\n    if abs(p-target)<=25:raise RuntimeError(\'Closed to target without expected sponge contact\')\n   if now-began>8:raise RuntimeError(\'Gripper timeout; no retry/current increase\')\n\n def release_partial(self):\n  """Experimental partial release at bin; operator confirms actual drop."""\n  self.health()\n  if self.phase!=\'holding\':raise RuntimeError(\'Partial release requires an established grasp at bin\')\n  start=signed(self.read(16,132,4));arm=self.positions()\n  target=min(2650,start+180)\n  self.phase=\'releasing\';self.grip_write(102,2,300);self.grip_write(116,4,target)\n  self.event(\'partial_release_start\',start=start,target=target,current_ceiling=300)\n  began=time.monotonic();history=[]\n  try:\n   while True:\n    time.sleep(0.1);self.health();now=time.monotonic()\n    p=self.grip_status[\'position\'];q=self.positions()\n    if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError(\'Arm moved during release\')\n    self.event(\'partial_release_sample\',**self.grip_status)\n    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]\n    stable=(len(history)>=4 and history[-1][0]-history[0][0]>=0.4\n            and max(v for _,v in history)-min(v for _,v in history)<=8)\n    if p-start>=120 or (p-start>=30 and stable):\n     self.grip_write(64,1,0)\n     if self.read(16,64,1)!=0:raise RuntimeError(\'Partial release torqueOFF not confirmed\')\n     self.grip_write(102,2,150);self.phase=\'released\'\n     self.event(\'partial_release_candidate\',actual=p,opening_delta=p-start,torque=0,\n                reason=\'travel120\' if p-start>=120 else \'partial_travel_then_stopped\',\n                note=\'NOT proof of drop; operator must verify before retreat\')\n     return\n    if now-began>1.5 and p-start<15:raise RuntimeError(\'Partial opening stalled; no force increase\')\n    if now-began>4:raise RuntimeError(\'Partial opening timeout; no retry\')\n  except BaseException:\n   try:self.grip_write(64,1,0)\n   except Exception as exc:print(\'Release torqueOFF check needed:\',exc,flush=True)\n   raise\n\n def close(self):\n  if self.active and not self.cycle_done:\n   if self.phase in (\'open\',\'opening\',\'released\',\'releasing\'):\n    try:self.grip_write(64,1,0)\n    except Exception as exc:print(\'ID16 OFF check needed:\',exc,flush=True)\n   self.hold()\n   print(\'STOP: arm hold requested. Open/release-stage ID16 OFF requested; a held sponge still requires operator support.\',flush=True)\n  elif self.cycle_done:\n   print(\'B TRIAL: goal3000/ID16 torqueON retained. Observe motor; switch ID16 OFF manually after the comparison.\',flush=True)\n  if self.log:self.log.close()\n  self.port.closePort()\n\n\ndef main():\n p=argparse.ArgumentParser(description=__doc__)\n p.add_argument(\'--port\',default=\'/dev/ttyACM0\')\n p.add_argument(\'--run\',action=\'store_true\')\n p.add_argument(\'--lift-only\',action=\'store_true\',help=\'At center-grasp pose: close, small12-only lift, hold5s, lower, reopen; no basket travel\')\n p.add_argument(\'--from-grasp\',action=\'store_true\',help=\'Start empty/open at center-grasp pose; close150 hold, transport, mandatory height gate, red bin, return\')\n p.add_argument(\'--bin\',choices=(\'red\',\'blue\',\'green\'),default=\'red\',help=\'Manually select destination; no camera/color inference\')\n p.add_argument(\'--recover-release\',action=\'store_true\',help=\'Block already in bin, gripper torqueOFF after reset: retreat to transport, fully open there, observe\')\n p.add_argument(\'--empty-route\',action=\'store_true\',help=\'Empty open gripper, ID16 torqueOFF: transport -> selected bin -> transport -> observe; no gripper writes\')\n p.add_argument(\'--log\',default=\'/tmp/omx_red_cycle_log.jsonl\')\n args=p.parse_args();r=CycleRobot(args)\n try:\n  print(\'OMX comparison B v1.0 - direct open3000 / KEEP TORQUE ON\',flush=True)\n  if args.recover_release:r.phase=\'released\'\n  q,acc,vel=r.inspect();source=nearest_pose(q)\n  r.event(\'preflight\',source=source,positions=q,gripper=r.grip_status)\n  if source!=\'observe\':raise RuntimeError(\'Vision request requires starting at observation pose; recapture after returning\')\n  if args.recover_release:\n   if args.empty_route or args.from_grasp or args.lift_only:raise RuntimeError(\'Use --recover-release by itself\')\n   if source not in (\'red\',\'blue\',\'green\',\'transport\'):raise RuntimeError(\'Recovery starts at a taught bin or transport pose\')\n   if not args.run:\n    print(\'READ ONLY: released recovery checked; no writes.\');return\n   r.prompt(\'RECOVERY: confirm sponge already dropped into bin and gripper is EMPTY, ID16 torqueOFF, fault cleared. Watch partial-open fingers during retreat. Next: transport -> full open -> observe.\')\n   if source!=\'transport\':r.to_pose(\'transport\')\n   r.gripper(3000);r.to_pose(\'observe\');r.cycle_done=True\n   r.event(\'release_recovery_complete\');return\n\n  if args.empty_route:\n   if args.lift_only or args.from_grasp:raise RuntimeError(\'Use --empty-route by itself with --bin\')\n   if r.read(16,64,1)!=0:raise RuntimeError(\'Empty route requires gripper OPEN with ID16 torqueOFF; do not leave opening force active\')\n   if not args.run:\n    print(\'READ ONLY: empty-route preflight complete; no writes.\');return\n   r.prompt(f\'NEW LAYOUT empty test to {args.bin}. No sponge held, ID16 torqueOFF. Watch entire path; Ctrl+C requests stop. Transport -> bin -> transport -> observe.\')\n   if source!=\'transport\':r.to_pose(\'transport\')\n   r.to_pose(args.bin);r.to_pose(\'transport\');r.to_pose(\'observe\')\n   r.cycle_done=True\n   r.event(\'empty_route_complete\',destination=args.bin,note=\'Operator must verify actual clearance; no grasp/release commands\')\n   return\n  if args.lift_only and args.from_grasp:raise RuntimeError(\'Choose --lift-only or --from-grasp\')\n  if args.lift_only:\n   if source!=\'grasp\':raise RuntimeError(\'--lift-only starts at taught center-grasp pose, empty open gripper; no automatic positioning\')\n   if not args.run:\n    print(\'READ ONLY: lift-only preflight complete, no writes.\');return\n   r.prompt(\'Sponge rests on stopped turntable at taught center. Clear hands. Close -> small12-only lift -> hold5s -> lower -> open. No basket travel.\')\n   r.gripper(2100);r.to_pose(\'test_lift\')\n   began=time.monotonic()\n   while time.monotonic()-began<5:\n    time.sleep(0.15);r.health()\n    r.event(\'lift_hold\',gripper=r.grip_status,positions=r.positions())\n   r.to_pose(\'grasp\');r.gripper(3000);r.cycle_done=True\n   r.event(\'lift_trial_complete\',note=\'Operator must verify actual lift/no slip; no basket trial\')\n   return\n  if args.from_grasp and source!=\'grasp\':raise RuntimeError(\'--from-grasp requires the taught grasp pose, empty open gripper\')\n  if not args.from_grasp and source not in (\'red\',\'blue\',\'green\',\'observe\',\'transport\'):\n   raise RuntimeError(\'Start empty/open at a taught bin, transport or observation pose\')\n  if not args.run:\n   print(\'READ ONLY complete. No writes. --run starts one integrated trial.\');return\n  if args.from_grasp:\n   r.prompt(f\'Arm already at center-grasp pose. Place ONE sponge on stopped turntable center; manually selected bin={args.bin}; clear hands; Wizard must disconnect. Next: close -> hold150 -> transport.\')\n  else:\n   r.prompt(\'Clear work area. First return EMPTY to observation via transport. No sponge held; Wizard must disconnect.\')\n   if source in (\'red\',\'blue\',\'green\'):r.to_pose(\'transport\')\n   if source!=\'observe\':r.to_pose(\'observe\')\n   r.prompt(f\'Place ONE sponge at center guide of STOPPED turntable; manually selected bin={args.bin}; clear hands. Next: transport -> grasp -> close -> lift.\')\n   r.to_pose(\'transport\');r.to_pose(\'grasp\')\n  r.gripper(2100);r.to_pose(\'transport\')\n  r.prompt(f\'HEIGHT CHECK: sponge is held and its bottom AND gripper clear basket rim by ~30mm (desk height>=110mm). Enter ONLY if clearance is actually present. Next: {args.bin} basket -> release -> return.\')\n  r.to_pose(args.bin);r.gripper(3000)\n  r.prompt(\'DROP CHECK: confirm sponge fell inside bin. Goal3000 and ID16 torqueON remain active. Next: transport -> observe with gripper already open.\')\n  r.to_pose(\'transport\');r.to_pose(\'observe\')\n  began=time.monotonic()\n  while time.monotonic()-began<5:\n   time.sleep(0.2);r.health()\n   if r.read(16,64,1)!=1 or r.read(16,116,4)!=3000:raise RuntimeError(\'B-trial open-hold state changed\')\n   r.event(\'open_hold_monitor\',gripper=r.grip_status)\n  r.event(\'comparison_trial_complete\',variant=\'B_keep_open_on\',note=\'Goal3000/torqueON retained on normal exit; operator must switch OFF when observation is finished\')\n  r.cycle_done=True\n  r.event(\'cycle_complete\',destination=args.bin,note=\'Command sequence complete; operator must verify actual placement; manual bin choice, no camera link\')\n  print(\'Log:\',args.log,flush=True)\n finally:r.close()\n\n\nif __name__==\'__main__\':\n try:main()\n except KeyboardInterrupt:print(\'\\nTrial stopped; no automatic return.\',flush=True)\n except Exception as exc:raise SystemExit(f\'ERROR: {exc}\')\n'

import argparse
import time
import uuid


def load_controller():
    ns={'__name__':'_omx_b_control'}
    exec(CONTROLLER_SOURCE,ns)
    return ns


def check_start(robot,control,empty_only=False):
    if empty_only:
        robot.health()
        current=robot.positions()
    else:
        current,_,_=robot.inspect()
        if control['nearest_pose'](current)!='red':
            raise RuntimeError('Recovery starts ONLY above the existing RED bin pose')
    if robot.read(16,64,1)!=0:
        raise RuntimeError('After MANUAL ID16 reboot, leave ID16 torqueOFF; no arm/mode changes')
    p=control['signed'](robot.read(16,132,4))
    if not 2145<=p<=2295:
        raise RuntimeError(f'ID16 position {p} differs from reported2220; inspect actual fingers')
    goals={i:control['signed'](robot.read(i,116,4)) for i in control['ARM']}
    for i in control['ARM']:
        if not empty_only and abs(current[i]-goals[i])>(75 if i==14 else 50):
            raise RuntimeError(f'ID{i}: pending arm movement')
        if abs(control['signed'](robot.read(i,128,4)))>5:
            raise RuntimeError(f'ID{i}: arm still moving')
        if robot.read(i,10,1)&1:
            raise RuntimeError(f'ID{i}: drive direction changed')
    return current,goals


def open_once(robot,control,arm,arm_goals):
    robot.health()
    start=control['signed'](robot.read(16,132,4))
    robot.active=True
    robot.grip_write(108,4,8)
    velocity=min(15,robot.read(16,44,4))
    if velocity<=0:raise RuntimeError('ID16 velocity limit zero')
    robot.grip_write(112,4,velocity)
    robot.grip_write(102,2,600)
    # Start with the measured present position to avoid re-enabling an old goal.
    robot.grip_write(116,4,start)
    robot.grip_write(64,1,1)
    robot.phase='opening'
    robot.health()
    robot.grip_write(116,4,3000)
    robot.event('recovery_open_start',start=start,target=3000,current_ceiling=600,
                note='ONE attempt only; early stall cutoff; no force increase')
    began=time.monotonic()
    history=[]
    while True:
        time.sleep(.1)
        robot.health()
        now=time.monotonic()
        p=robot.grip_status['position']
        actual=robot.positions()
        if any(control['signed'](robot.read(i,116,4))!=arm_goals[i]
               or abs(actual[i]-arm[i])>50 for i in control['ARM']):
            raise RuntimeError('Arm moved/targets changed during opening')
        if robot.read(16,116,4)!=3000:
            raise RuntimeError('ID16 opening target changed externally')
        robot.event('recovery_open_sample',elapsed_s=now-began,**robot.grip_status)
        if 2900<=p<=3150:
            robot.phase='open'
            robot.grip_baseline=None
            robot.event('recovery_open_complete',position=p,target=3000,
                        torque=robot.read(16,64,1))
            return
        history.append((now,p))
        history=[(t,v) for t,v in history if now-t<=1.]
        stalled=(len(history)>=4 and history[-1][0]-history[0][0]>=.65
                 and max(v for _,v in history)-min(v for _,v in history)<8)
        if now-began>=1.5 and stalled:
            raise RuntimeError(f'Opening stalled at {p}; no retry. ID16 OFF will be requested.')
        if now-began>8.:
            raise RuntimeError('Opening timeout; no retry. ID16 OFF will be requested.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true')
    p.add_argument('--empty-open-only',action='store_true',
                   help='EMPTY gripper only: no taught arm-pose check, no arm writes or return')
    p.add_argument('--port',default='/dev/ttyACM0')
    p.add_argument('--log',default='/tmp/omx_red_release_recovery_'+uuid.uuid4().hex+'.jsonl')
    args=p.parse_args()
    control=load_controller()

    class RecoveryRobot(control['CycleRobot']):
        def write(self,*a):
            if args.empty_open_only:
                raise RuntimeError('Arm writes blocked in EMPTY OPEN ONLY mode')
            return super().write(*a)

        def send(self,*a):
            if args.empty_open_only:
                raise RuntimeError('Arm sync writes blocked in EMPTY OPEN ONLY mode')
            return super().send(*a)

        def health(self):
            super().health()
            if self.phase=='recovery_off':
                if self.read(16,64,1)!=0:
                    raise RuntimeError('ID16 must be torqueOFF after manual reboot')
                position=control['signed'](self.read(16,132,4))
                if not 1900<=position<=3150:
                    raise RuntimeError('ID16 finger position outside recovery range')

        def close(self):
            if self.active and not self.cycle_done:
                try:self.grip_write(64,1,0)
                except Exception as exc:print('ID16 torqueOFF check needed:',exc,flush=True)
                if not args.empty_open_only:
                    self.hold()
                print('RECOVERY STOPPED. ID16 OFF requested; no automatic retry.',flush=True)
                if args.empty_open_only:
                    print('EMPTY OPEN ONLY: arm registers entirely untouched.',flush=True)
            elif self.cycle_done:
                if args.empty_open_only:
                    print('EMPTY OPEN complete. Arm untouched, NO return. ID16 open goal3000/torqueON; switch ID16 OFF after observation.',flush=True)
                else:
                    print('RECOVERY complete. Observation goals active; ID16 open goal3000/torqueON. Switch ID16 OFF manually after observation.',flush=True)
            if self.log:self.log.close()
            self.port.closePort()

    args.loaded=False
    robot=RecoveryRobot(args)
    robot.phase='recovery_off'
    try:
        print('OMX release recovery v1.1 - one opening attempt / optional EMPTY OPEN ONLY',flush=True)
        arm,goals=check_start(robot,control,args.empty_open_only)
        robot.event('recovery_preflight',positions=arm,retained_goals=goals,
                    gripper=robot.grip_status)
        if not args.run:
            print('READ ONLY complete. No writes. Manual reboot/error0/torqueOFF verified.',flush=True)
            return
        if args.empty_open_only:
            robot.prompt('EMPTY OPEN ONLY: confirm sponge is ALREADY REMOVED, fingers have free space, hands clear. Arm will NOT move or return. Wizard/ROS disconnected. Next: open ONCE at current arm pose.')
        else:
            robot.prompt('Confirm sponge is over INSIDE of RED bin; catch/support any fall into bin, then clear fingers/hands. Table stopped; Wizard/ROS disconnected. Next: open ONCE at the current bin pose.')
        arm,goals=check_start(robot,control,args.empty_open_only)
        robot.log_path.parent.mkdir(parents=True,exist_ok=True)
        robot.log=robot.log_path.open('a',encoding='utf-8')
        robot.event('recovery_start',positions=arm,retained_goals=goals)
        open_once(robot,control,arm,goals)
        if args.empty_open_only:
            robot.event('empty_open_complete',gripper=robot.grip_status,
                        note='EMPTY gripper opened; no arm writes or return occurred. Not a full-cycle success.')
            robot.cycle_done=True
            print('Log:',args.log,flush=True)
            return
        robot.prompt('DROP CHECK: confirm sponge actually fell INSIDE RED bin. Enter returns EMPTY via transport -> observation; other text stops.')
        robot.to_pose('transport')
        robot.to_pose('observe')
        began=time.monotonic()
        while time.monotonic()-began<5.:
            time.sleep(.2)
            robot.health()
            if robot.read(16,64,1)!=1 or robot.read(16,116,4)!=3000:
                raise RuntimeError('Open-hold state changed externally')
            robot.event('recovery_open_hold',gripper=robot.grip_status)
        robot.event('red_release_recovery_complete',positions=robot.positions(),
                    gripper=robot.grip_status,
                    note='Recovery only; original integrated trial had ID16 overload and remains a failed trial')
        robot.cycle_done=True
        print('Log:',args.log,flush=True)
    finally:
        robot.close()


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('\nStopped; no automatic retry/return.',flush=True)
    except Exception as exc:raise SystemExit(f'ERROR: {exc}')
