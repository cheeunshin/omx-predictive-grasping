#!/usr/bin/env python3
"""OMX-F local left-down replay v1.1, optional saved-target Z+10 margin.

Initial --run: from the logged left-down TABLE+Y10 alignment, raise CURRENT
model Z10mm, stop for physical height confirmation, save the corrected command
and actual pose. Then return via transport -> observe, replay transport ->
approach30mm above the corrected COMMAND endpoint, pause, descend to that same
saved corrected command. Empty/open fingers are the operator's responsibility.
No ID16 reads/writes, grasp, bin movement or global calibration update.
--replay-only --run starts at observe/transport using the saved verified route;
it does NOT add another10mm. The final goal is fixed, so offsets do not accumulate.
Default reads/plans only. Physical repeatability remains to be verified.
--target-up10 --run: increase the SAVED final-command model Z by10mm once,
keeping its model XY/pitch/roll, and replay with that higher fixed target.
Accepts current saved-final pose OR observe/transport. Saves the new route
only after the operator confirms actual height, preserves a backup, and
prevents applying the same10mm saved-target increment again. This is a local
height-margin experiment, not a diagnosed gravity-compensation controller.
"""

CONTROLLER_SOURCE = '#!/usr/bin/env python3\n"""OMX integrated single-cycle trial v1.5, relocated basket poses.\nFixed taught center, stopped turntable, unchanged layout; NO camera/color/IK link.\nRetains v1.3 streamed quintic arm motion and A8/V15. New: controlled ID16\nopen/close and one coordinated sequence. Default is read-only.\nOperator must confirm transport height before basket travel; Ctrl+C requests\nbest-effort arm hold, NOT emergency stop. Never auto-release on abort.\n"""\nimport argparse\nimport json\nimport math\nfrom pathlib import Path\nimport time\n\nPOSES = {\n \'test_lift\': {11:2050,12:2000,13:2050,14:2800,15:2000},\n \'observe\': {11:2000,12:1650,13:1700,14:3000,15:2000},\n \'grasp\': {11:2050,12:2100,13:2050,14:2800,15:2000},\n \'transport\': {11:2050,12:1800,13:1900,14:2800,15:2000},\n \'red\': {11:3150,12:1800,13:2100,14:2800,15:2000},\n \'blue\': {11:2850,12:1800,13:2100,14:2800,15:2000},\n \'green\': {11:2650,12:2100,13:1700,14:2800,15:2000},\n}\nARM = tuple(range(11,16))\nBOUNDS = {11:(1850,3250),12:(1500,2200),13:(1600,2300),14:(2700,3100),15:(1900,2100)}\nSTART_TOL, FOLLOW_TOL = 50, 100\n# ID14\'s observed +65 offset is accepted as approximate arrival, not exact tracking.\nPOSE_TOL = {11:50, 12:50, 13:50, 14:75, 15:50}\nSTART_POSE_TOL = {11:60, 12:60, 13:60, 14:90, 15:60}\nPROFILE_ACCEL, PROFILE_VELOCITY = 8, 15\nPEAK_SPEED, PEAK_ACCEL, MIN_SECONDS = 140.0, 120.0, 6.0\n\n\ndef signed(v,bits=32):\n return v-(1<<bits) if v >= 1<<(bits-1) else v\n\n\ndef blend(t):\n return 10*t**3-15*t**4+6*t**5\n\n\ndef duration(start,target,velocity_raw):\n delta=max(abs(target[i]-start[i]) for i in ARM)\n speed=min(PEAK_SPEED,0.9*min(velocity_raw.values())*0.229*4096/60)\n return max(MIN_SECONDS,1.875*delta/speed,math.sqrt((10/math.sqrt(3))*delta/PEAK_ACCEL))\n\n\ndef nearest_pose(q):\n candidates=[(max(abs(q[i]-p[i])/START_POSE_TOL[i] for i in ARM),name) for name,p in POSES.items()]\n error,name=min(candidates)\n if error>1:\n  raise RuntimeError(f\'Unknown start pose; closest={name}, tolerance ratio={error:.2f}. Establish a taught pose in Wizard.\')\n return name\n\n\ndef route_ok(source,target):\n return source==target or \'transport\' in (source,target)\n\n\nclass Robot:\n def __init__(self,args):\n  from dynamixel_sdk import PortHandler,PacketHandler,GroupSyncWrite,COMM_SUCCESS\n  self.port=PortHandler(args.port);self.packet=PacketHandler(2.0);self.ok=COMM_SUCCESS\n  self.group=GroupSyncWrite(self.port,self.packet,116,4)\n  self.active=False;self.complete=False;self.original={};self.log=None\n  self.loaded=args.loaded;self.grip_baseline=None;self.grip_status={}\n  if not self.port.openPort():raise RuntimeError(\'Cannot open port\')\n  if not self.port.setBaudRate(1000000):\n   self.port.closePort();raise RuntimeError(\'Cannot set 1Mbps\')\n  self.log_path=Path(args.log)\n\n def read(self,i,addr,size):\n  v,result,error=getattr(self.packet,f\'read{size}ByteTxRx\')(self.port,i,addr)\n  if result!=self.ok or error&0x7f:\n   raise RuntimeError(f\'ID{i} read{addr}: {self.packet.getTxRxResult(result)}, error={error}\')\n  return v\n\n def write(self,i,addr,size,value):\n  if i not in ARM or addr not in (108,112,116):\n   raise RuntimeError(\'Write blocked: arm RAM profile/position registers only\')\n  result,error=getattr(self.packet,f\'write{size}ByteTxRx\')(self.port,i,addr,value)\n  if result!=self.ok or error&0x7f:\n   raise RuntimeError(f\'ID{i} write{addr}: {self.packet.getTxRxResult(result)}, error={error}\')\n\n def event(self,name,**values):\n  record=dict(event=name,monotonic_s=time.monotonic(),**values)\n  print(json.dumps(record),flush=True)\n  if self.log:self.log.write(json.dumps(record)+\'\\n\');self.log.flush()\n\n def positions(self):return {i:signed(self.read(i,132,4)) for i in ARM}\n\n def health(self):\n  for i in (*ARM,16):\n   hw=self.read(i,70,1)\n   if hw:raise RuntimeError(f\'ID{i} Hardware Error=0x{hw:02X}\')\n   temp=self.read(i,146,1)\n   if temp>=60:raise RuntimeError(f\'ID{i} temperature={temp}C\')\n   volts=self.read(i,144,2)/10\n   low,high=(10,13) if i<=13 else (3.7,6)\n   if not low<=volts<=high:raise RuntimeError(f\'ID{i} voltage={volts}V\')\n   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i} torque OFF; establish arm hold in Wizard\')\n  position=signed(self.read(16,132,4))\n  if self.loaded:\n   if self.read(16,11,1)!=5 or self.read(16,64,1)!=1:\n    raise RuntimeError(\'Loaded test requires ID16 mode5 and torque ON; no automatic changes\')\n   if self.read(16,116,4)!=2100:\n    raise RuntimeError(\'Loaded test requires the manually verified gripper goal2100\')\n   current_goal=signed(self.read(16,102,2),16)\n   if not 0<current_goal<=600 or self.read(16,38,2)>600:\n    raise RuntimeError(\'Loaded test requires positive Goal Current <=600 and Current Limit <=600\')\n   if not self.read(16,63,1)&0x20:\n    raise RuntimeError(\'ID16 overload shutdown must be enabled\')\n   if not 2000<=position<=2600:\n    raise RuntimeError(f\'Gripper position {position} outside expected grasp neighborhood\')\n   if self.grip_baseline is None:self.grip_baseline=position\n   if abs(position-self.grip_baseline)>100:\n    raise RuntimeError(\'Gripper position changed >100 during loaded test; inspect grasp. No automatic release.\')\n   self.grip_status=dict(position=position,baseline=self.grip_baseline,\n                         current_mA=signed(self.read(16,126,2),16),\n                         goal_current_mA=current_goal,pwm=signed(self.read(16,124,2),16))\n  elif not 2850<=position<=3150:\n   raise RuntimeError(\'Empty gripper must already be OPEN near 3000. No ID16 commands are sent.\')\n\n def inspect(self):\n  self.health();q=self.positions();vel={};acc={}\n  for i in ARM:\n   if self.read(i,11,1)!=4:raise RuntimeError(f\'ID{i}: expected mode4\')\n   if self.read(i,10,1)&12:raise RuntimeError(f\'ID{i}: expected velocity-based profile, auto torque-on disabled\')\n   if self.read(i,98,1):raise RuntimeError(f\'ID{i}: watchdog enabled; review before interactive test\')\n   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f\'ID{i} outside taught neighborhood\')\n   a,v=self.read(i,108,4),self.read(i,112,4)\n   self.original[i]=(a,v)\n   # Explicit moderate test profile; original RAM values remain logged.\n   acc[i]=PROFILE_ACCEL\n   vel[i]=PROFILE_VELOCITY\n   vel[i]=min(vel[i],self.read(i,44,4))\n   if vel[i]<=0:raise RuntimeError(f\'ID{i}: velocity limit zero\')\n  return q,acc,vel\n\n def send(self,q):\n  self.group.clearParam()\n  for i in ARM:\n   if not BOUNDS[i][0]<=q[i]<=BOUNDS[i][1]:raise RuntimeError(f\'ID{i}: target out of bounds\')\n   if not self.group.addParam(i,list((q[i]&0xffffffff).to_bytes(4,\'little\'))):\n    raise RuntimeError(\'Sync write build failed\')\n  result=self.group.txPacket();self.group.clearParam()\n  if result!=self.ok:raise RuntimeError(self.packet.getTxRxResult(result))\n\n def hold(self):\n  # Preserve gravity-supporting torque; do not change the gripper at all.\n  for i in ARM:\n   try:self.write(i,116,4,signed(self.read(i,132,4)))\n   except Exception as exc:print(f\'HOLD FAILED ID{i}: {exc}\',flush=True)\n\n def restore_profiles(self):\n  """Restore only arm RAM A8/V15, without goal/torque/gripper writes."""\n  pending=[]\n  for i in ARM:\n   if self.read(i,70,1):raise RuntimeError(f\'ID{i}: hardware fault; restoration blocked\')\n   if self.read(i,11,1)!=4 or self.read(i,10,1)&12:\n    raise RuntimeError(f\'ID{i}: unexpected mode/profile type; no automatic mode change\')\n   if self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i}: establish arm hold first\')\n   actual=signed(self.read(i,132,4));goal=signed(self.read(i,116,4))\n   if not BOUNDS[i][0]<=actual<=BOUNDS[i][1] or not BOUNDS[i][0]<=goal<=BOUNDS[i][1]:\n    raise RuntimeError(f\'ID{i}: position/goal outside taught bounds; restoration blocked\')\n   if abs(actual-goal)>100:\n    raise RuntimeError(f\'ID{i}: goal differs >100; inspect before changing profiles\')\n   if abs(signed(self.read(i,128,4)))>5:\n    raise RuntimeError(f\'ID{i}: still moving; wait for stop before restoring profiles\')\n   old=(self.read(i,108,4),self.read(i,112,4))\n   velocity=min(PROFILE_VELOCITY,self.read(i,44,4))\n   if velocity<=0:raise RuntimeError(f\'ID{i}: velocity limit zero\')\n   pending.append((i,old,velocity,actual,goal))\n  time.sleep(0.3)\n  for i,old,velocity,actual,goal in pending:\n   if abs(signed(self.read(i,132,4))-actual)>5 or abs(signed(self.read(i,128,4)))>5:\n    raise RuntimeError(f\'ID{i}: position not stable; restoration blocked\')\n   if signed(self.read(i,116,4))!=goal:\n    raise RuntimeError(f\'ID{i}: external goal change; disconnect other controllers\')\n  for i,old,velocity,actual,goal in pending:\n   self.write(i,108,4,PROFILE_ACCEL);self.write(i,112,4,velocity)\n   if self.read(i,108,4)!=PROFILE_ACCEL or self.read(i,112,4)!=velocity:\n    raise RuntimeError(f\'ID{i}: restored profile readback failed\')\n   self.event(\'profile_restored\',id=i,before=old,after=[PROFILE_ACCEL,velocity],\n              actual=actual,unchanged_goal=goal)\n  print(\'PROFILE RESTORE COMPLETE: arm A8/V15 (subject to velocity limit); no goal/torque/ID16 writes.\',flush=True)\n\n def move(self,start,target,seconds,acc,vel):\n  # Rollback: v1.3 streamed quintic trajectory, same timings and tolerances.\n  self.log_path.parent.mkdir(parents=True,exist_ok=True)\n  if self.log is None:self.log=self.log_path.open(\'a\',encoding=\'utf-8\')\n  self.event(\'original_profiles\',profiles=self.original)\n  self.active=True\n  for i in ARM:\n   self.write(i,108,4,acc[i]);self.write(i,112,4,vel[i])\n   if self.read(i,108,4)!=acc[i] or self.read(i,112,4)!=vel[i]:\n    raise RuntimeError(f\'ID{i}: profile readback mismatch\')\n  start=self.positions();seconds=max(seconds,duration(start,target,vel))\n  self.event(\'move_start\',method=\'streamed_quintic_rollback\',start=start,target=target,\n             seconds=seconds,profile_accel=acc,profile_velocity=vel)\n  phase=0.0;last_check=-1.0;next_tick=time.monotonic()\n  while phase<seconds:\n   time.sleep(max(0,next_tick-time.monotonic()))\n   phase=min(seconds,phase+0.05)\n   s=blend(phase/seconds)\n   command={i:round(start[i]+(target[i]-start[i])*s) for i in ARM}\n   self.send(command)\n   if phase-last_check>=0.25 or phase>=seconds:\n    self.health();q=self.positions()\n    for i in ARM:\n     if abs(q[i]-command[i])>FOLLOW_TOL:raise RuntimeError(f\'ID{i}: following error >{FOLLOW_TOL}\')\n    self.event(\'sample\',phase_s=phase,positions=q,commanded=command,gripper=self.grip_status)\n    last_check=phase\n   next_tick=time.monotonic()+0.05\n  deadline=time.monotonic()+8\n  while True:\n   self.health();q=self.positions()\n   if all(abs(q[i]-target[i])<=POSE_TOL[i] for i in ARM):break\n   if time.monotonic()>deadline:raise RuntimeError(f\'Arrival timeout: {q}\')\n   time.sleep(0.2)\n  self.complete=True\n  self.event(\'move_complete\',positions=q,errors={i:q[i]-target[i] for i in ARM},gripper=self.grip_status,\n             note=\'v1.3 approximate arrival restored; physical height must be verified before basket travel\')\n\n def close(self):\n  if self.active:\n   self.hold()\n   print(\'Arm held at measured pose. Slow RAM profiles remain; ID16 unchanged.\',flush=True)\n  if self.log:self.log.close()\n  self.port.closePort()\n\n\nclass CycleRobot(Robot):\n def __init__(self,args):\n  args.loaded=False\n  super().__init__(args)\n  self.phase=\'open\';self.cycle_done=False;self.gripper_saved=None\n\n def grip_write(self,address,size,value):\n  if address not in (64,102,108,112,116):raise RuntimeError(\'ID16 write address blocked\')\n  result,error=getattr(self.packet,f\'write{size}ByteTxRx\')(self.port,16,address,value)\n  if result!=self.ok or error&0x7f:raise RuntimeError(f\'ID16 write{address}: result={result}, error={error}\')\n\n def health(self):\n  for i in (*ARM,16):\n   hw=self.read(i,70,1)\n   if hw:raise RuntimeError(f\'ID{i} Hardware Error=0x{hw:02X}\')\n   if self.read(i,146,1)>=60:raise RuntimeError(f\'ID{i}: temperature >=60C\')\n   volts=self.read(i,144,2)/10;low,high=(10,13) if i<=13 else (3.7,6)\n   if not low<=volts<=high:raise RuntimeError(f\'ID{i}: voltage {volts}V\')\n   if i in ARM and self.read(i,64,1)!=1:raise RuntimeError(f\'ID{i}: arm torque OFF\')\n  if self.read(16,0,2)!=1200 or self.read(16,11,1)!=5:\n   raise RuntimeError(\'ID16 must be model1200, mode5; no automatic mode change\')\n  if self.read(16,10,1)&12 or self.read(16,98,1):\n   raise RuntimeError(\'ID16: unexpected profile type/auto torque/watchdog\')\n  if self.read(16,38,2)!=600 or not self.read(16,63,1)&0x20:\n   raise RuntimeError(\'ID16: Current Limit600 and overload shutdown required\')\n  p=signed(self.read(16,132,4))\n  self.grip_status=dict(position=p,current_mA=signed(self.read(16,126,2),16),\n                        goal_current_mA=signed(self.read(16,102,2),16),voltage_V=self.read(16,144,2)/10,pwm=signed(self.read(16,124,2),16))\n  if self.phase==\'open\' and not 2850<=p<=3150:\n   raise RuntimeError(\'Start/return requires empty open gripper near3000\')\n  if self.phase==\'released\' and (self.read(16,64,1)!=0 or not 1900<=p<=3150):\n   raise RuntimeError(\'Released transit requires ID16 torqueOFF and bounded finger position\')\n  if self.phase in (\'holding\',\'closing\',\'opening\',\'releasing\') and self.read(16,64,1)!=1:\n   raise RuntimeError(\'ID16 torque OFF during grasp/release\')\n  if self.phase==\'holding\':\n   if self.read(16,116,4)!=self.grip_baseline or self.read(16,102,2)!=150 or abs(p-self.grip_baseline)>75:\n    raise RuntimeError(\'Hold settings changed or finger position drift >75; operator must inspect\')\n\n def prompt(self,message):\n  print(\'\\n\'+message,flush=True)\n  if input(\'Enter = continue; anything else = STOP: \').strip():raise KeyboardInterrupt\n\n def to_pose(self,name):\n  self.complete=False\n  self.health();q=self.positions()\n  if not all(BOUNDS[i][0]<=q[i]<=BOUNDS[i][1] for i in ARM):\n   raise RuntimeError(\'Arm position outside taught neighborhood\')\n  # The existing motion routine retains its original tracking and arrival checks.\n  vel={i:min(15,self.read(i,44,4)) for i in ARM}\n  if min(vel.values())<=0:raise RuntimeError(\'Arm velocity limit0\')\n  acc={i:8 for i in ARM}\n  self.event(\'stage\',pose=name)\n  if name==\'transport\' and self.phase==\'holding\':\n   # This is an approximate joint checkpoint, NEVER automatic clearance proof.\n   # Actual height is a mandatory operator gate before basket movement.\n   saved=dict(POSE_TOL)\n   try:\n    POSE_TOL[12]=75;POSE_TOL[13]=75\n    self.event(\'transport_checkpoint_tolerance\',tolerance=dict(POSE_TOL),\n               note=\'Only held transport checkpoint; actual height must be confirmed\')\n    self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)\n   finally:\n    POSE_TOL.clear();POSE_TOL.update(saved)\n   began=time.monotonic();settled=None\n   while True:\n    time.sleep(0.15);self.health();now=time.monotonic()\n    if all(abs(signed(self.read(i,128,4)))<=5 for i in ARM):\n     if settled is None:settled=now\n     if now-settled>=0.6:break\n    else:settled=None\n    if now-began>5:raise RuntimeError(\'Transport did not settle; inspect actual pose\')\n   self.event(\'transport_height_check_required\',actual=self.positions())\n  else:\n   self.move(q,POSES[name],duration(q,POSES[name],vel),acc,vel)\n\n def gripper(self,target):\n  if target not in (2100,3000):raise RuntimeError(\'Only taught gripper endpoints allowed\')\n  self.health()\n  if self.log is None:\n   self.log_path.parent.mkdir(parents=True,exist_ok=True)\n   self.log=self.log_path.open(\'a\',encoding=\'utf-8\')\n  self.active=True\n  start=signed(self.read(16,132,4));arm=self.positions()\n  if self.gripper_saved is None:\n   self.gripper_saved=[self.read(16,108,4),self.read(16,112,4),self.read(16,102,2)]\n   self.event(\'original_gripper_ram\',values=self.gripper_saved)\n  self.grip_write(108,4,8);self.grip_write(112,4,min(15,self.read(16,44,4)))\n  if self.read(16,112,4)==0:raise RuntimeError(\'ID16 profile velocity0\')\n  self.grip_write(102,2,600)\n  if not self.read(16,64,1):\n   self.grip_write(116,4,start);self.grip_write(64,1,1)\n  self.phase=\'closing\' if target==2100 else \'opening\'\n  self.grip_write(116,4,target)\n  self.event(\'gripper_start\',target=target,start=start)\n  began=time.monotonic();history=[]\n  while True:\n   time.sleep(0.1);self.health();now=time.monotonic()\n   p=self.grip_status[\'position\'];q=self.positions()\n   if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError(\'Arm drift during gripper movement\')\n   if self.read(16,116,4)!=target:raise RuntimeError(\'Gripper target changed externally\')\n   self.event(\'gripper_sample\',target=target,**self.grip_status)\n   if target==3000:\n    if 2900<=p<=3150:\n     # B trial: retain goal3000 and torqueON, same approximate-open tolerance.\n     self.phase=\'open\';self.grip_baseline=None\n     self.event(\'release_command_complete\',actual=p,target=3000,torque=self.read(16,64,1),\n                goal_current=self.read(16,102,2),variant=\'B_keep_open_on\')\n     return\n   else:\n    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]\n    still=len(history)>=4 and history[-1][0]-history[0][0]>=0.45 and max(v for _,v in history)-min(v for _,v in history)<=8\n    loaded=abs(self.grip_status[\'current_mA\'])>=40\n    if still and loaded and abs(p-start)>=50:\n     if not 2140<=p<=2350:raise RuntimeError(f\'Unexpected contact position {p}; inspect sponge placement\')\n     self.grip_write(116,4,p);self.grip_write(102,2,150)\n     self.grip_baseline=p;self.phase=\'holding\'\n     self.event(\'contact_candidate\',position=p,hold_goal=p,hold_current=150,\n                note=\'Position/current heuristic; operator must assess grasp\')\n     return\n    if abs(p-target)<=25:raise RuntimeError(\'Closed to target without expected sponge contact\')\n   if now-began>8:raise RuntimeError(\'Gripper timeout; no retry/current increase\')\n\n def release_partial(self):\n  """Experimental partial release at bin; operator confirms actual drop."""\n  self.health()\n  if self.phase!=\'holding\':raise RuntimeError(\'Partial release requires an established grasp at bin\')\n  start=signed(self.read(16,132,4));arm=self.positions()\n  target=min(2650,start+180)\n  self.phase=\'releasing\';self.grip_write(102,2,300);self.grip_write(116,4,target)\n  self.event(\'partial_release_start\',start=start,target=target,current_ceiling=300)\n  began=time.monotonic();history=[]\n  try:\n   while True:\n    time.sleep(0.1);self.health();now=time.monotonic()\n    p=self.grip_status[\'position\'];q=self.positions()\n    if any(abs(q[i]-arm[i])>50 for i in ARM):raise RuntimeError(\'Arm moved during release\')\n    self.event(\'partial_release_sample\',**self.grip_status)\n    history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.7]\n    stable=(len(history)>=4 and history[-1][0]-history[0][0]>=0.4\n            and max(v for _,v in history)-min(v for _,v in history)<=8)\n    if p-start>=120 or (p-start>=30 and stable):\n     self.grip_write(64,1,0)\n     if self.read(16,64,1)!=0:raise RuntimeError(\'Partial release torqueOFF not confirmed\')\n     self.grip_write(102,2,150);self.phase=\'released\'\n     self.event(\'partial_release_candidate\',actual=p,opening_delta=p-start,torque=0,\n                reason=\'travel120\' if p-start>=120 else \'partial_travel_then_stopped\',\n                note=\'NOT proof of drop; operator must verify before retreat\')\n     return\n    if now-began>1.5 and p-start<15:raise RuntimeError(\'Partial opening stalled; no force increase\')\n    if now-began>4:raise RuntimeError(\'Partial opening timeout; no retry\')\n  except BaseException:\n   try:self.grip_write(64,1,0)\n   except Exception as exc:print(\'Release torqueOFF check needed:\',exc,flush=True)\n   raise\n\n def close(self):\n  if self.active and not self.cycle_done:\n   if self.phase in (\'open\',\'opening\',\'released\',\'releasing\'):\n    try:self.grip_write(64,1,0)\n    except Exception as exc:print(\'ID16 OFF check needed:\',exc,flush=True)\n   self.hold()\n   print(\'STOP: arm hold requested. Open/release-stage ID16 OFF requested; a held sponge still requires operator support.\',flush=True)\n  elif self.cycle_done:\n   print(\'B TRIAL: goal3000/ID16 torqueON retained. Observe motor; switch ID16 OFF manually after the comparison.\',flush=True)\n  if self.log:self.log.close()\n  self.port.closePort()\n\n\ndef main():\n p=argparse.ArgumentParser(description=__doc__)\n p.add_argument(\'--port\',default=\'/dev/ttyACM0\')\n p.add_argument(\'--run\',action=\'store_true\')\n p.add_argument(\'--lift-only\',action=\'store_true\',help=\'At center-grasp pose: close, small12-only lift, hold5s, lower, reopen; no basket travel\')\n p.add_argument(\'--from-grasp\',action=\'store_true\',help=\'Start empty/open at center-grasp pose; close150 hold, transport, mandatory height gate, red bin, return\')\n p.add_argument(\'--bin\',choices=(\'red\',\'blue\',\'green\'),default=\'red\',help=\'Manually select destination; no camera/color inference\')\n p.add_argument(\'--recover-release\',action=\'store_true\',help=\'Block already in bin, gripper torqueOFF after reset: retreat to transport, fully open there, observe\')\n p.add_argument(\'--empty-route\',action=\'store_true\',help=\'Empty open gripper, ID16 torqueOFF: transport -> selected bin -> transport -> observe; no gripper writes\')\n p.add_argument(\'--log\',default=\'/tmp/omx_red_cycle_log.jsonl\')\n args=p.parse_args();r=CycleRobot(args)\n try:\n  print(\'OMX comparison B v1.0 - direct open3000 / KEEP TORQUE ON\',flush=True)\n  if args.recover_release:r.phase=\'released\'\n  q,acc,vel=r.inspect();source=nearest_pose(q)\n  r.event(\'preflight\',source=source,positions=q,gripper=r.grip_status)\n  if source!=\'observe\':raise RuntimeError(\'Vision request requires starting at observation pose; recapture after returning\')\n  if args.recover_release:\n   if args.empty_route or args.from_grasp or args.lift_only:raise RuntimeError(\'Use --recover-release by itself\')\n   if source not in (\'red\',\'blue\',\'green\',\'transport\'):raise RuntimeError(\'Recovery starts at a taught bin or transport pose\')\n   if not args.run:\n    print(\'READ ONLY: released recovery checked; no writes.\');return\n   r.prompt(\'RECOVERY: confirm sponge already dropped into bin and gripper is EMPTY, ID16 torqueOFF, fault cleared. Watch partial-open fingers during retreat. Next: transport -> full open -> observe.\')\n   if source!=\'transport\':r.to_pose(\'transport\')\n   r.gripper(3000);r.to_pose(\'observe\');r.cycle_done=True\n   r.event(\'release_recovery_complete\');return\n\n  if args.empty_route:\n   if args.lift_only or args.from_grasp:raise RuntimeError(\'Use --empty-route by itself with --bin\')\n   if r.read(16,64,1)!=0:raise RuntimeError(\'Empty route requires gripper OPEN with ID16 torqueOFF; do not leave opening force active\')\n   if not args.run:\n    print(\'READ ONLY: empty-route preflight complete; no writes.\');return\n   r.prompt(f\'NEW LAYOUT empty test to {args.bin}. No sponge held, ID16 torqueOFF. Watch entire path; Ctrl+C requests stop. Transport -> bin -> transport -> observe.\')\n   if source!=\'transport\':r.to_pose(\'transport\')\n   r.to_pose(args.bin);r.to_pose(\'transport\');r.to_pose(\'observe\')\n   r.cycle_done=True\n   r.event(\'empty_route_complete\',destination=args.bin,note=\'Operator must verify actual clearance; no grasp/release commands\')\n   return\n  if args.lift_only and args.from_grasp:raise RuntimeError(\'Choose --lift-only or --from-grasp\')\n  if args.lift_only:\n   if source!=\'grasp\':raise RuntimeError(\'--lift-only starts at taught center-grasp pose, empty open gripper; no automatic positioning\')\n   if not args.run:\n    print(\'READ ONLY: lift-only preflight complete, no writes.\');return\n   r.prompt(\'Sponge rests on stopped turntable at taught center. Clear hands. Close -> small12-only lift -> hold5s -> lower -> open. No basket travel.\')\n   r.gripper(2100);r.to_pose(\'test_lift\')\n   began=time.monotonic()\n   while time.monotonic()-began<5:\n    time.sleep(0.15);r.health()\n    r.event(\'lift_hold\',gripper=r.grip_status,positions=r.positions())\n   r.to_pose(\'grasp\');r.gripper(3000);r.cycle_done=True\n   r.event(\'lift_trial_complete\',note=\'Operator must verify actual lift/no slip; no basket trial\')\n   return\n  if args.from_grasp and source!=\'grasp\':raise RuntimeError(\'--from-grasp requires the taught grasp pose, empty open gripper\')\n  if not args.from_grasp and source not in (\'red\',\'blue\',\'green\',\'observe\',\'transport\'):\n   raise RuntimeError(\'Start empty/open at a taught bin, transport or observation pose\')\n  if not args.run:\n   print(\'READ ONLY complete. No writes. --run starts one integrated trial.\');return\n  if args.from_grasp:\n   r.prompt(f\'Arm already at center-grasp pose. Place ONE sponge on stopped turntable center; manually selected bin={args.bin}; clear hands; Wizard must disconnect. Next: close -> hold150 -> transport.\')\n  else:\n   r.prompt(\'Clear work area. First return EMPTY to observation via transport. No sponge held; Wizard must disconnect.\')\n   if source in (\'red\',\'blue\',\'green\'):r.to_pose(\'transport\')\n   if source!=\'observe\':r.to_pose(\'observe\')\n   r.prompt(f\'Place ONE sponge at center guide of STOPPED turntable; manually selected bin={args.bin}; clear hands. Next: transport -> grasp -> close -> lift.\')\n   r.to_pose(\'transport\');r.to_pose(\'grasp\')\n  r.gripper(2100);r.to_pose(\'transport\')\n  r.prompt(f\'HEIGHT CHECK: sponge is held and its bottom AND gripper clear basket rim by ~30mm (desk height>=110mm). Enter ONLY if clearance is actually present. Next: {args.bin} basket -> release -> return.\')\n  r.to_pose(args.bin);r.gripper(3000)\n  r.prompt(\'DROP CHECK: confirm sponge fell inside bin. Goal3000 and ID16 torqueON remain active. Next: transport -> observe with gripper already open.\')\n  r.to_pose(\'transport\');r.to_pose(\'observe\')\n  began=time.monotonic()\n  while time.monotonic()-began<5:\n   time.sleep(0.2);r.health()\n   if r.read(16,64,1)!=1 or r.read(16,116,4)!=3000:raise RuntimeError(\'B-trial open-hold state changed\')\n   r.event(\'open_hold_monitor\',gripper=r.grip_status)\n  r.event(\'comparison_trial_complete\',variant=\'B_keep_open_on\',note=\'Goal3000/torqueON retained on normal exit; operator must switch OFF when observation is finished\')\n  r.cycle_done=True\n  r.event(\'cycle_complete\',destination=args.bin,note=\'Command sequence complete; operator must verify actual placement; manual bin choice, no camera link\')\n  print(\'Log:\',args.log,flush=True)\n finally:r.close()\n\n\nif __name__==\'__main__\':\n try:main()\n except KeyboardInterrupt:print(\'\\nTrial stopped; no automatic return.\',flush=True)\n except Exception as exc:raise SystemExit(f\'ERROR: {exc}\')\n'
KINEMATICS_SOURCE = '#!/usr/bin/env python3\n"""OMX-F OFFLINE kinematics check, 2026-11-18.\n\nStandard library only. NO camera, SDK, serial, ROS launch or motor commands.\nUses the URDF geometry and raw-angle conversion supplied from the user\'s\ninstalled files. Fits a provisional XY rigid transform to the MODEL end point,\nnot a calibrated physical grasp TCP. Variable taught grasp heights/orientations,\nassembly offsets and joint tracking errors remain unresolved.\n\nDefault example is table (+20,+20) mm, inside the five-point convex hull.\nReports an IK candidate at the center\'s MODEL end-point height, and another\n30 mm higher. Neither is an approved executable grasp or collision-free path.\n--urdf verifies the local installed geometry without loading controllers.\n"""\n\nimport argparse\nimport json\nimport math\nfrom pathlib import Path\nimport xml.etree.ElementTree as ET\n\nARM = (11, 12, 13, 14, 15)\nORIGINS_MM = ((-11.25, 0., 34.), (0., 0., 63.5),\n              (41.5, 0., 113.15), (162., 0., 0.), (28.7, 0., 0.))\nAXES = (\'z\', \'y\', \'y\', \'y\', \'x\')\nTIP_MM = (91.93, -1.6, 0.)\nSAMPLES = (\n    {\'name\': \'center\', \'xy_mm\': (0., 0.), \'vision_xy_mm\': None,\n     \'uv\': None, \'raw\': (2050, 2100, 2050, 2800, 2000)},\n    {\'name\': \'right\', \'xy_mm\': (60., 0.), \'vision_xy_mm\': (58.3, -0.2),\n     \'uv\': (202, 230), \'raw\': (1900, 2100, 2050, 2800, 2000)},\n    {\'name\': \'left\', \'xy_mm\': (-60., 0.), \'vision_xy_mm\': (-61.9, -2.1),\n     \'uv\': (424, 224), \'raw\': (2250, 2100, 2050, 2800, 2000)},\n    {\'name\': \'up\', \'xy_mm\': (0., 60.), \'vision_xy_mm\': (-3.7, 60.9),\n     \'uv\': (317, 333), \'raw\': (2050, 2400, 1500, 2950, 2000)},\n    {\'name\': \'down\', \'xy_mm\': (0., -60.), \'vision_xy_mm\': (-1.3, -61.8),\n     \'uv\': (311, 114), \'raw\': (2050, 1800, 2450, 2700, 2000)},\n)\n\n\ndef angles(raw):\n    return [(v - 2048.) * math.tau / 4096. for v in raw]\n\n\ndef mm(a, b):\n    return [[sum(a[i][k] * b[k][j] for k in range(4))\n             for j in range(4)] for i in range(4)]\n\n\ndef translation(x, y, z):\n    return [[1., 0., 0., x], [0., 1., 0., y],\n            [0., 0., 1., z], [0., 0., 0., 1.]]\n\n\ndef rotation(axis, q):\n    c, s = math.cos(q), math.sin(q)\n    if axis == \'z\':\n        return [[c,-s,0.,0.], [s,c,0.,0.], [0.,0.,1.,0.], [0.,0.,0.,1.]]\n    if axis == \'y\':\n        return [[c,0.,s,0.], [0.,1.,0.,0.], [-s,0.,c,0.], [0.,0.,0.,1.]]\n    return [[1.,0.,0.,0.], [0.,c,-s,0.], [0.,s,c,0.], [0.,0.,0.,1.]]\n\n\ndef fk(raw):\n    t = translation(0., 0., 0.)\n    for origin, axis, q in zip(ORIGINS_MM, AXES, angles(raw)):\n        t = mm(mm(t, translation(*origin)), rotation(axis, q))\n    return mm(t, translation(*TIP_MM))\n\n\ndef position(raw):\n    t = fk(raw)\n    return [t[i][3] for i in range(3)]\n\n\ndef fit_xy(samples):\n    """Least-squares proper 2-D rigid transform; no scale/shear/warping."""\n    x = [s[\'xy_mm\'] for s in samples]\n    y = [position(s[\'raw\'])[:2] for s in samples]\n    mx = [sum(p[i] for p in x)/len(x) for i in range(2)]\n    my = [sum(p[i] for p in y)/len(y) for i in range(2)]\n    dot = cross = 0.\n    for a, b in zip(x, y):\n        ax, ay = a[0]-mx[0], a[1]-mx[1]\n        bx, by = b[0]-my[0], b[1]-my[1]\n        dot += ax*bx + ay*by\n        cross += ax*by - ay*bx\n    if math.hypot(dot, cross) < 1e-9:\n        raise ValueError(\'Degenerate reference positions\')\n    theta = math.atan2(cross, dot)\n    c, s = math.cos(theta), math.sin(theta)\n    t = (my[0]-c*mx[0]+s*mx[1], my[1]-s*mx[0]-c*mx[1])\n    return theta, t\n\n\ndef map_xy(xy, transform):\n    theta, t = transform\n    c, s = math.cos(theta), math.sin(theta)\n    return [c*xy[0]-s*xy[1]+t[0], s*xy[0]+c*xy[1]+t[1]]\n\n\ndef verify_urdf(path):\n    root = ET.parse(path).getroot()\n    for idx, (origin, axis) in enumerate(zip(ORIGINS_MM, AXES), 1):\n        joint = root.find(f"joint[@name=\'joint{idx}\']")\n        if joint is None or joint.get(\'type\') != \'revolute\':\n            raise ValueError(f\'URDF joint{idx} missing or wrong type\')\n        expected_parent = f\'link{idx-1}\'\n        if (joint.find(\'parent\').get(\'link\') != expected_parent or\n                joint.find(\'child\').get(\'link\') != f\'link{idx}\'):\n            raise ValueError(\'URDF chain differs from supplied geometry\')\n        node = joint.find(\'origin\')\n        xyz = [float(v)*1000 for v in node.get(\'xyz\', \'0 0 0\').split()]\n        rpy = [float(v) for v in node.get(\'rpy\', \'0 0 0\').split()]\n        axis_xyz = [float(v) for v in joint.find(\'axis\').get(\'xyz\').split()]\n        expected_axis = {\'x\': [1.,0.,0.], \'y\': [0.,1.,0.], \'z\': [0.,0.,1.]}[axis]\n        if (max(abs(a-b) for a,b in zip(xyz, origin)) > 1e-6 or\n                max(abs(v) for v in rpy) > 1e-9 or axis_xyz != expected_axis):\n            raise ValueError(f\'URDF joint{idx} geometry differs\')\n    joint = root.find("joint[@name=\'end_effector_joint\']")\n    if joint is None or joint.get(\'type\') != \'fixed\':\n        raise ValueError(\'Missing fixed end_effector_joint\')\n    if (joint.find(\'parent\').get(\'link\') != \'link5\' or\n            joint.find(\'child\').get(\'link\') != \'end_effector_link\'):\n        raise ValueError(\'Unexpected end-effector chain\')\n    xyz = [float(v)*1000 for v in joint.find(\'origin\').get(\'xyz\').split()]\n    rpy = [float(v) for v in joint.find(\'origin\').get(\'rpy\', \'0 0 0\').split()]\n    if (max(abs(a-b) for a,b in zip(xyz, TIP_MM)) > 1e-6 or\n            max(abs(v) for v in rpy) > 1e-9):\n        raise ValueError(\'End-effector geometry differs\')\n    world = root.find("joint[@name=\'world_fixed\']")\n    if world is not None:\n        origin = world.find(\'origin\')\n        if origin is not None:\n            vals = [float(v) for key in (\'xyz\', \'rpy\')\n                    for v in origin.get(key, \'0 0 0\').split()]\n            if max(abs(v) for v in vals) > 1e-9:\n                raise ValueError(\'Nonzero world transform is not supported\')\n\n\ndef ik_candidates(xyz, pitch, roll):\n    """Analytic IK for supplied z-y-y-y-x chain; preserves pitch sum/roll.\n\n    Base yaw follows position, so this does NOT maintain arbitrary full 3-D\n    orientation or a separately requested sponge yaw. No collision checking.\n    """\n    x, y, z = xyz\n    px, py = x+11.25, y\n    lateral = -1.6*math.cos(roll)\n    radial_sq = px*px + py*py - lateral*lateral\n    if radial_sq <= 0:\n        return []\n    radial = math.sqrt(radial_sq)\n    q1 = math.atan2(py, px) - math.atan2(lateral, radial)\n    tip_z = -1.6*math.sin(roll)\n    tip_x = 28.7+91.93\n    r = radial - (math.cos(pitch)*tip_x + math.sin(pitch)*tip_z)\n    h = z-97.5 - (-math.sin(pitch)*tip_x + math.cos(pitch)*tip_z)\n    l1, l2 = math.hypot(41.5, 113.15), 162.\n    alpha = math.atan2(113.15, 41.5)\n    cosine = (r*r+h*h-l1*l1-l2*l2)/(2*l1*l2)\n    if not -1.-1e-10 <= cosine <= 1.+1e-10:\n        return []\n    beta = math.acos(max(-1., min(1., cosine)))\n    results = []\n    for elbow in (beta, -beta):\n        q2 = alpha-math.atan2(h, r)+math.atan2(l2*math.sin(elbow), l1+l2*math.cos(elbow))\n        q3 = -elbow-alpha\n        q4 = pitch-q2-q3\n        qs = (q1, q2, q3, q4, roll)\n        if any(not -math.tau <= q <= math.tau for q in qs):\n            continue\n        results.append([2048.+q*4096./math.tau for q in qs])\n    return results\n\n\ndef candidate(xy, transform, z_offset):\n    center = SAMPLES[0][\'raw\']\n    q = angles(center)\n    xy_robot = map_xy(xy, transform)\n    target = xy_robot + [position(center)[2]+z_offset]\n    sols = ik_candidates(target, sum(q[1:4]), q[4])\n    # Taught min/max is only a data envelope, NOT a collision or hardware limit.\n    low = [min(s[\'raw\'][i] for s in SAMPLES) for i in range(5)]\n    high = [max(s[\'raw\'][i] for s in SAMPLES) for i in range(5)]\n    sols = [r for r in sols if all(low[i] <= r[i] <= high[i] for i in range(5))]\n    if not sols:\n        return {\'status\': \'NO_IK_INSIDE_TAUGHT_DATA_ENVELOPE\',\n                \'target_model_endpoint_mm\': target, \'height_offset_mm\': z_offset}\n    raw = min(sols, key=lambda r: sum((a-b)**2 for a,b in zip(r, center)))\n    rounded = [round(v) for v in raw]\n    return {\'status\': \'MODEL_ONLY_UNVALIDATED_NOT_FOR_AUTOMATIC_EXECUTION\',\n            \'target_model_endpoint_mm\': target, \'height_offset_mm\': z_offset,\n            \'raw_11_to_15\': rounded,\n            \'model_roundtrip_error_mm\': math.dist(position(rounded), target),\n            \'orientation\': \'center pitch-sum and roll; yaw follows target\',\n            \'grasp_tcp_and_path_verified\': False}\n\n\ndef self_test():\n    for sample in SAMPLES:\n        raw = sample[\'raw\']\n        q = angles(raw)\n        target = position(raw)\n        sols = ik_candidates(target, sum(q[1:4]), q[4])\n        assert sols and min(math.dist(r, raw) for r in sols) < 1e-7\n        assert all(math.dist(position(r), target) < 1e-7 for r in sols)\n    # A known rigid planar transform must be recovered without scale or shear.\n    theta, trans = fit_xy(SAMPLES)\n    assert -math.pi <= theta <= math.pi and all(math.isfinite(v) for v in trans)\n    assert abs(position((2048,)*5)[0]-312.88) < 1e-6\n    assert abs(position((2048,)*5)[2]-210.65) < 1e-6\n    assert ik_candidates((10000.,0.,0.), 0., 0.) == []\n    print(\'SELF TEST PASSED: FK/IK round trips for five measured poses; unreachable target rejected.\')\n\n\ndef main():\n    p = argparse.ArgumentParser(description=__doc__)\n    p.add_argument(\'--x\', type=float, default=20., help=\'Table +X mm (taught right)\')\n    p.add_argument(\'--y\', type=float, default=20., help=\'Table +Y mm (taught up)\')\n    p.add_argument(\'--urdf\', type=Path, help=\'Read and verify installed OMX-F URDF\')\n    p.add_argument(\'--self-test\', action=\'store_true\')\n    args = p.parse_args()\n    if args.self_test:\n        self_test()\n        return\n    if not all(math.isfinite(v) for v in (args.x, args.y)):\n        p.error(\'Coordinates must be finite\')\n    if abs(args.x)+abs(args.y) > 60.+1e-9:\n        p.error(\'Outside five-point convex hull; extrapolation is disabled\')\n    if args.urdf:\n        verify_urdf(args.urdf)\n    transform = fit_xy(SAMPLES)\n    center_z = position(SAMPLES[0][\'raw\'])[2]\n    rows = []\n    for i, sample in enumerate(SAMPLES):\n        point = position(sample[\'raw\'])\n        estimated = map_xy(sample[\'xy_mm\'], transform)\n        held_out = fit_xy([s for j,s in enumerate(SAMPLES) if i != j])\n        rows.append(dict(sample, model_endpoint_mm=point,\n                         model_endpoint_z_delta_mm=point[2]-center_z,\n                         xy_fit_residual_mm=math.dist(estimated, point[:2]),\n                         leave_one_out_xy_residual_mm=math.dist(\n                             map_xy(sample[\'xy_mm\'], held_out), point[:2])))\n    rms = math.sqrt(sum(r[\'xy_fit_residual_mm\']**2 for r in rows)/len(rows))\n    report = {\n        \'version\': \'OMX offline kinematics check v1.0\',\n        \'motor_commands\': False,\n        \'physical_calibration_complete\': False,\n        \'coordinates_used_for_fit\': \'nominal measured placements, not camera-estimated XY\',\n        \'raw_to_radians\': \'(raw-2048)*2*pi/4096\',\n        \'urdf_checked\': str(args.urdf) if args.urdf else None,\n        \'samples\': rows,\n        \'provisional_xy_transform\': {\n            \'yaw_deg\': math.degrees(transform[0]),\n            \'translation_mm\': transform[1],\n            \'fit_rms_mm\': rms,\n            \'maximum_fit_residual_mm\': max(r[\'xy_fit_residual_mm\'] for r in rows),\n            \'meaning\': \'table nominal XY -> URDF end_effector_link XY; no grasp TCP fit\'},\n        \'validation_point_table_mm\': [args.x, args.y],\n        \'same_center_model_height_candidate\': candidate((args.x,args.y), transform, 0.),\n        \'higher_model_height_candidate\': candidate((args.x,args.y), transform, 30.),\n        \'limitations\': [\n            \'Residuals describe model/reference consistency, NOT measured physical positioning accuracy.\',\n            \'The center was taught; its actual marker coordinate was not remeasured in this five-point set.\',\n            \'No common physical TCP or constant grasp-depth fit has been established.\',\n            \'Stable manual grasps can use different contact depths and orientations.\',\n            \'Higher candidate is relative to model end point, not verified finger/table clearance.\',\n            \'Taught data envelope is NOT a verified motion envelope; existing controller bounds remain unchanged.\',\n            \'No collision/path validation, no moving-target prediction, no hardware execution.\',\n            \'No conclusion about the whole 200mm disk follows from these five points.\'],\n    }\n    print(json.dumps(report, ensure_ascii=False, indent=2))\n\n\nif __name__ == \'__main__\':\n    main()\n'

import argparse
import json
import math
from pathlib import Path
import time
import uuid

XY=(-20.,-20.)


def load_modules():
    c={'__name__':'_arm_control'}
    g={'__name__':'_arm_geometry'}
    exec(CONTROLLER_SOURCE,c)
    exec(KINEMATICS_SOURCE,g)
    c['BOUNDS'][12]=(c['BOUNDS'][12][0],2260)
    return c,g


def solve(c,g,target,pitch,roll,reference,max_step=None):
    candidates=g['ik_candidates'](target,pitch,roll)
    candidates=[r for r in candidates if all(c['BOUNDS'][i][0]<=r[n]<=c['BOUNDS'][i][1]
                                           for n,i in enumerate(c['ARM']))]
    if not candidates:raise RuntimeError('No IK inside local software command bounds')
    raw=list(map(round,min(candidates,key=lambda r:math.dist(r,reference))))
    if max_step is not None and max(abs(a-b) for a,b in zip(raw,reference))>max_step:
        raise RuntimeError('Small height adjustment would exceed100raw on a joint')
    if math.dist(g['position'](raw),target)>.5:
        raise RuntimeError('Rounded IK fails model consistency check')
    return dict(zip(c['ARM'],raw))


def raise_plan(c,g,current):
    raw=[current[i] for i in c['ARM']]
    q=g['angles'](raw)
    target=g['position'](raw)
    target[2]+=10.
    goal=solve(c,g,target,sum(q[1:4]),q[4],raw,100)
    start=g['position'](raw)
    for n in range(1,101):
        intermediate=[round(current[i]+(goal[i]-current[i])*n/100.) for i in c['ARM']]
        point=g['position'](intermediate)
        if point[2]<start[2]-.5 or math.dist(point[:2],start[:2])>1.:
            raise RuntimeError('Model height-adjustment path deviates outside small vertical step')
    return goal,target


def approach_plan(c,g,final):
    raw=[final[i] for i in c['ARM']]
    q=g['angles'](raw)
    target=g['position'](raw)
    target[2]+=30.
    return solve(c,g,target,sum(q[1:4]),q[4],raw),target


def saved_target_up10(c,g,final):
    raw=[final[i] for i in c['ARM']]
    q=g['angles'](raw)
    target=g['position'](raw)
    target[2]+=10.
    return solve(c,g,target,sum(q[1:4]),q[4],raw,100),target


def latest_y_alignment(directory=Path('/tmp')):
    files=list(directory.glob('omx_xy_arm_trial_*.jsonl'))
    for path in sorted(files,key=lambda p:p.stat().st_mtime,reverse=True):
        found=None
        try:
            with path.open() as f:
                for line in f:
                    if not line.strip():continue
                    row=json.loads(line)
                    if row.get('event')=='xy_alignment_complete' and math.dist(row.get('table_xy_mm',[1e9,1e9]),XY)<1e-6:
                        found=row
        except (OSError,ValueError):continue
        if found is not None:
            if found.get('operation')!='table_y_shift' or found.get('manual_table_shift_mm')!=[0.,10.]:
                raise RuntimeError('Latest point is already corrected/changed; do not repeat height adjustment')
            return {'path':str(path),
                    'positions':{int(i):int(v) for i,v in found['positions'].items()},
                    'goals':{int(i):int(v) for i,v in found['goals'].items()}}
    raise RuntimeError('No completed left-down TABLE+Y10 alignment log found')


def check_reference(r,c,current,reference):
    for i in c['ARM']:
        if c['signed'](r.read(i,116,4))!=reference['goals'][i]:
            raise RuntimeError(f'ID{i}: goals differ from logged alignment; no motion')
        if abs(current[i]-reference['positions'][i])>(75 if i==14 else 50):
            raise RuntimeError(f'ID{i}: pose differs from logged alignment; no motion')


def known_pose(c,current):
    matches=[]
    for name in ('observe','transport'):
        ratio=max(abs(current[i]-c['POSES'][name][i])/c['START_POSE_TOL'][i] for i in c['ARM'])
        if ratio<=1.:matches.append((ratio,name))
    return min(matches)[1] if matches else None


def target_from_json(c,value):
    if not isinstance(value,dict):raise RuntimeError('Invalid route target')
    goal={int(i):v for i,v in value.items()}
    if set(goal)!=set(c['ARM']):raise RuntimeError('Route must contain IDs11..15 only')
    if any(type(v) is not int or not c['BOUNDS'][i][0]<=v<=c['BOUNDS'][i][1] for i,v in goal.items()):
        raise RuntimeError('Route target outside local software command bounds')
    return goal


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true')
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--replay-only',action='store_true')
    mode.add_argument('--target-up10',action='store_true',help='Raise SAVED replay target model Z10mm once; preserve model XY/pitch/roll')
    p.add_argument('--port',default='/dev/ttyACM0')
    p.add_argument('--route',type=Path,default=Path('/tmp/omx_left_down_corrected_route.json'))
    p.add_argument('--urdf',type=Path,default=Path(
        '/root/ros2_ws/src/open_manipulator/open_manipulator_description/urdf/omx_f/omx_f.urdf'))
    p.add_argument('--log',default='/tmp/omx_xy_arm_trial_left_down_replay_'+uuid.uuid4().hex+'.jsonl')
    args=p.parse_args()
    c,g=load_modules()
    g['verify_urdf'](args.urdf)

    class ArmRobot(c['Robot']):
        finished=False

        def read(self,i,*a):
            if i not in c['ARM']:raise RuntimeError('ARM ONLY: non-arm access blocked')
            return super().read(i,*a)

        def health(self):
            for i in c['ARM']:
                hw=self.read(i,70,1)
                if hw:raise RuntimeError(f'ID{i}: Hardware Error=0x{hw:02X}')
                if self.read(i,146,1)>=60:raise RuntimeError(f'ID{i}: temperature>=60C')
                voltage=self.read(i,144,2)/10
                low,high=(10.,13.) if i<=13 else (3.7,6.)
                if not low<=voltage<=high:raise RuntimeError(f'ID{i}: voltage={voltage}V')
                if self.read(i,64,1)!=1:raise RuntimeError(f'ID{i}: arm torqueOFF')

        def close(self):
            if self.active and not self.finished:
                self.hold()
                print('STOP: best-effort ARM hold requested; ID16 not accessed.',flush=True)
            if self.log:self.log.close()
            self.port.closePort()

    args.loaded=False
    r=ArmRobot(args)
    try:
        print('OMX left-down corrected replay v1.1 - ARM11..15 ONLY / saved-target Z+10 option',flush=True)
        current,_,_=r.inspect()

        def open_log():
            if r.log is None:
                r.log_path.parent.mkdir(parents=True,exist_ok=True)
                r.log=r.log_path.open('a',encoding='utf-8')

        def pause(message):
            print('\n'+message,flush=True)
            if input('Enter = continue; other text = stop: ').strip():raise KeyboardInterrupt

        def segment(name,goal,expected=None):
            current,acc,vel=r.inspect()
            if any(abs(c['signed'](r.read(i,128,4)))>5 or r.read(i,10,1)&1 for i in c['ARM']):
                raise RuntimeError('Arm moving or drive direction changed')
            if expected is not None and any(c['signed'](r.read(i,116,4))!=expected[i] for i in c['ARM']):
                raise RuntimeError('Arm goals changed externally')
            target_from_json(c,goal)
            open_log()
            r.event('corrected_replay_stage',stage=name,positions=current,goal=goal)
            r.complete=False
            r.move(current,goal,c['duration'](current,goal,vel),acc,vel)
            # Let the profile settle before the next planned segment.
            deadline=time.monotonic()+4.
            while True:
                r.health()
                if all(abs(c['signed'](r.read(i,128,4)))<=5 for i in c['ARM']):break
                if time.monotonic()>deadline:raise RuntimeError('Arm did not settle')
                time.sleep(.2)
            return dict(goal)

        if args.target_up10:
            route=json.loads(args.route.read_text())
            if route.get('table_xy_mm')!=list(XY) or route.get('operator_verified_height') is not True:
                raise RuntimeError('No verified local route found')
            if route.get('saved_target_z_margin_mm',0.)!=0.:
                raise RuntimeError('Saved-target Z+10 already applied. Use --replay-only; do not accumulate another offset.')
            old_final=target_from_json(c,route['final_command_goals'])
            new_final,new_xyz=saved_target_up10(c,g,old_final)
            new_approach,above_xyz=approach_plan(c,g,new_final)
            source=known_pose(c,current)
            at_saved_final=(all(c['signed'](r.read(i,116,4))==old_final[i]
                                and abs(current[i]-old_final[i])<=c['START_POSE_TOL'][i]
                                for i in c['ARM']))
            if source not in ('observe','transport') and not at_saved_final:
                raise RuntimeError(f'Start at current SAVED final pose or observe/transport. Actual={current}')
            r.event('saved_target_up10_preview',old_final_goals=old_final,new_final_goals=new_final,
                    new_target_model_mm=new_xyz,table_xy_mm=list(XY),source=source or 'saved_final',
                    note='Saved COMMAND endpoint Z+10; target model XY/pitch/roll preserved. No torque toggles.')
            if not args.run:
                print('READ ONLY: saved target Z+10 planned. No route or motor changes.',flush=True)
                return

            def commit_new_height():
                r.health()
                if any(c['signed'](r.read(i,116,4))!=new_final[i] for i in c['ARM']):
                    raise RuntimeError('New target goals changed before height confirmation')
                updated=dict(route)
                updated.update(version=2,previous_final_command_goals=old_final,
                               final_command_goals=new_final,
                               approach_command_goals=new_approach,
                               approach_model_endpoint_mm=above_xyz,
                               verified_actual_positions=r.positions(),
                               saved_target_z_margin_mm=10.,operator_verified_height=True)
                backup=args.route.with_name(args.route.stem+'.before_target_up10.json')
                if not backup.exists():
                    with backup.open('x',encoding='utf-8') as f:json.dump(route,f,ensure_ascii=False,indent=2)
                temporary=args.route.with_name(args.route.name+'.pending')
                with temporary.open('w',encoding='utf-8') as f:json.dump(updated,f,ensure_ascii=False,indent=2)
                temporary.replace(args.route)
                open_log()
                r.event('saved_target_z_margin_committed',route_path=str(args.route),backup_path=str(backup),
                        saved_target_z_margin_mm=10.,final_goals=new_final,actual_positions=r.positions())

            committed=False
            if at_saved_final and source not in ('observe','transport'):
                pause('Fingers EMPTY/OPEN; Wizard/ROS disconnected. Increase the SAVED final target model height10mm, with target XY/pitch/roll preserved. Enter executes this one adjustment, then STOP for height check.')
                segment('raise_saved_target_Z10',new_final,old_final)
                pause('HEIGHT CHECK: actual height and XY now good. Enter saves the higher target, returns transport -> observe, then replays transport -> above higher target. Stops before final descent.')
                commit_new_height()
                committed=True
                previous=segment('return_transport',c['POSES']['transport'],new_final)
                previous=segment('return_observe',c['POSES']['observe'],previous)
                r.event('observation_checkpoint',positions=r.positions())
                time.sleep(2.)
                r.health()
                source='observe'
            else:
                pause('Fingers EMPTY/OPEN; Wizard/ROS disconnected. Replay from this known pose to ABOVE the proposed10mm-higher saved target, then STOP before descent. No ID16 access.')
            previous={i:c['signed'](r.read(i,116,4)) for i in c['ARM']}
            if source=='observe':previous=segment('replay_transport',c['POSES']['transport'],previous)
            previous=segment('replay_above_higher_target',new_approach,previous)
            pause('DESCENT CHECK: actual alignment/clearance good. Enter approaches the proposed SAVED target with Z+10 margin. No additional relative offset is added.')
            previous=segment('replay_higher_final',new_final,previous)
            if not committed:
                pause('HEIGHT CHECK: actual final height and XY good. Enter commits this new fixed higher route; other text stops without replacing the saved route.')
                commit_new_height()
            began=time.monotonic()
            while time.monotonic()-began<2.:
                time.sleep(.2)
                r.health()
            r.event('xy_alignment_complete',table_xy_mm=list(XY),positions=r.positions(),goals=new_final,
                    checked_ids=list(c['ARM']),operation='saved_height_margin_replay',
                    manual_table_shift_mm=[0.,10.],saved_target_z_margin_mm=10.,
                    route_path=str(args.route),
                    note='One-time saved-target model Z+10 margin replay; actual physical height must be assessed. ID16 not accessed.')
            r.finished=True
            print('HIGHER SAVED TARGET replay complete. Future --replay-only uses the same fixed goal, no cumulative offset.',flush=True)
            print('Route:',args.route,'Log:',args.log,flush=True)
            return

        if args.replay_only:
            route=json.loads(args.route.read_text())
            if route.get('table_xy_mm')!=list(XY) or route.get('operator_verified_height') is not True:
                raise RuntimeError('Route lacks the verified local point/height')
            final=target_from_json(c,route['final_command_goals'])
            approach=target_from_json(c,route['approach_command_goals'])
            source=known_pose(c,current)
            if source not in ('observe','transport'):raise RuntimeError('Replay-only starts at observe/transport')
            if not args.run:
                print('READ ONLY: saved route verified. No motor writes.',flush=True)
                return
            pause('Fingers EMPTY/OPEN, table STOPPED, Wizard/ROS disconnected. Replay to saved above-target approach, then STOP before descent.')
        else:
            if args.route.exists():
                raise RuntimeError('Verified route already exists. Use --replay-only from observe/transport; no repeat Z10 adjustment.')
            reference=latest_y_alignment()
            check_reference(r,c,current,reference)
            raised,model_target=raise_plan(c,g,current)
            r.event('raise10_preview',positions=current,goal=raised,target_model_endpoint_mm=model_target,
                    nominal_table_xy_mm=list(XY),table_y_correction_mm=10.,vertical_adjustment_mm=10.)
            if not args.run:
                print('READ ONLY: one relative Z+10 planned. No writes.',flush=True)
                return
            pause('Current XY alignment stays. Raise model Z10mm ONLY, then STOP for height check. Fingers EMPTY/OPEN; Wizard/ROS disconnected.')
            fresh,_,_=r.inspect()
            check_reference(r,c,fresh,reference)
            raised,model_target=raise_plan(c,g,fresh)
            segment('raise_current_Z10',raised,reference['goals'])
            open_log()
            r.event('height_adjustment_complete',positions=r.positions(),goals=raised,
                    commanded_vertical_mm=10.,nominal_table_xy_mm=list(XY))
            pause('HEIGHT CHECK: actual grasp height and XY alignment now good, fingers clear of turntable. Enter saves this VERIFIED local target, returns transport -> observe, then replays transport -> above-target approach. It stops before final descent.')
            r.health()
            if any(c['signed'](r.read(i,116,4))!=raised[i] for i in c['ARM']):
                raise RuntimeError('Corrected goals changed before capture')
            final=dict(raised)
            approach,approach_xyz=approach_plan(c,g,final)
            route={'version':1,'table_xy_mm':list(XY),'table_y_correction_mm':10.,
                   'vertical_adjustment_mm':10.,'operator_verified_height':True,
                   'final_command_goals':final,'verified_actual_positions':r.positions(),
                   'approach_command_goals':approach,'approach_model_endpoint_mm':approach_xyz,
                   'source_alignment_log':reference['path'],
                   'scope':'LOCAL repeatability test only; not whole-disk/TCP calibration',
                   'checked_ids':list(c['ARM'])}
            args.route.parent.mkdir(parents=True,exist_ok=True)
            with args.route.open('x',encoding='utf-8') as f:json.dump(route,f,ensure_ascii=False,indent=2)
            r.event('corrected_route_saved',route_path=str(args.route),route=route)
            previous=segment('return_transport',c['POSES']['transport'],final)
            previous=segment('return_observe',c['POSES']['observe'],previous)
            r.event('observation_checkpoint',positions=r.positions())
            time.sleep(2.)
            r.health()
            source='observe'

        previous={i:c['signed'](r.read(i,116,4)) for i in c['ARM']}
        if source=='observe':previous=segment('replay_transport',c['POSES']['transport'],previous)
        previous=segment('replay_above_corrected_target',approach,previous)
        pause('DESCENT CHECK: actual above-target XY alignment and clearance are good. Enter moves to the SAVED corrected final command. No relative offsets are added again; no grasp.')
        previous=segment('replay_corrected_final',final,previous)
        began=time.monotonic()
        while time.monotonic()-began<2.:
            time.sleep(.2)
            r.health()
        actual=r.positions()
        r.event('xy_alignment_complete',table_xy_mm=list(XY),positions=actual,goals=final,
                checked_ids=list(c['ARM']),operation='local_corrected_pose_replay',
                manual_table_shift_mm=[0.,10.],verified_vertical_correction_mm=10.,
                route_path=str(args.route),
                note='Saved local target replay complete; operator must compare physical height/alignment. No ID16 access or grasp.')
        r.finished=True
        print('CORRECTED TARGET replay complete. Verify actual position/height. ID16 not accessed.',flush=True)
        print('Route:',args.route,'Log:',args.log,flush=True)
    finally:r.close()


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('\nStopped; no automatic retry/return.',flush=True)
    except Exception as exc:raise SystemExit(f'ERROR: {exc}')
