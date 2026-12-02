#!/usr/bin/env python3
"""OMX ID16 supported-sponge hold test v1.0. No arm writes, no lift.
Sponge must rest on the stopped turntable in the taught center-grasp pose.
Default read-only. --run: open, close with current ceiling600, stop at contact
candidate, hold measured contact position at current ceiling150 for5s, reopen.
Does not validate grasp force/success. Never bypass overload shutdown.
"""
import argparse
import json
from pathlib import Path
import time

APPROACH={11:2050,12:2100,13:2050,14:2800,15:2000}
TOL={11:60,12:60,13:60,14:90,15:60}


def signed(v,bits=32):return v-(1<<bits) if v>=1<<(bits-1) else v


class Test:
 def __init__(self,args):
  from dynamixel_sdk import PortHandler,PacketHandler,COMM_SUCCESS
  self.port=PortHandler(args.port);self.packet=PacketHandler(2.0);self.ok=COMM_SUCCESS
  self.active=False;self.log=None;self.old=None
  if not self.port.openPort():raise RuntimeError('Port open failed')
  if not self.port.setBaudRate(1000000):self.port.closePort();raise RuntimeError('Baud setup failed')
  self.log_path=Path(args.log)

 def read(self,i,a,n):
  v,res,err=getattr(self.packet,f'read{n}ByteTxRx')(self.port,i,a)
  if res!=self.ok or err&0x7f:raise RuntimeError(f'ID{i} read{a}: result={res}, error={err}')
  return v

 def write(self,a,n,v):
  if a not in (64,102,108,112,116):raise RuntimeError('Gripper register write blocked')
  res,err=getattr(self.packet,f'write{n}ByteTxRx')(self.port,16,a,v)
  if res!=self.ok or err&0x7f:raise RuntimeError(f'ID16 write{a}: result={res}, error={err}')

 def event(self,event,**data):
  row=dict(event=event,monotonic_s=time.monotonic(),**data)
  print(json.dumps(row),flush=True)
  if self.log:self.log.write(json.dumps(row)+'\n');self.log.flush()

 def health(self):
  for i in (*APPROACH,16):
   hw=self.read(i,70,1)
   if hw:raise RuntimeError(f'ID{i} Hardware Error=0x{hw:02X}')
   if self.read(i,146,1)>=60:raise RuntimeError(f'ID{i}: temperature>=60C')
   v=self.read(i,144,2)/10;lo,hi=(10,13) if i<=13 else (3.7,6)
   if not lo<=v<=hi:raise RuntimeError(f'ID{i}: voltage {v}')
   if i!=16:
    if self.read(i,11,1)!=4 or self.read(i,64,1)!=1:raise RuntimeError(f'ID{i}: establish arm hold in mode4')
    if abs(signed(self.read(i,132,4))-self.arm[i])>TOL[i]:raise RuntimeError(f'ID{i}: arm position changed')

 def sample(self,event):
  self.health()
  if self.read(16,64,1)!=1:raise RuntimeError('ID16 torque OFF during test')
  p=signed(self.read(16,132,4));c=signed(self.read(16,126,2),16)
  self.event(event,position=p,current_mA=c,goal=signed(self.read(16,116,4)),goal_current=self.read(16,102,2))
  return p,c

 def inspect(self):
  self.arm={i:signed(self.read(i,132,4)) for i in APPROACH}
  self.health()
  for i in APPROACH:
   if abs(self.arm[i]-APPROACH[i])>TOL[i]:raise RuntimeError('Use the taught center-grasp arm pose, with sponge supported on turntable')
   if abs(signed(self.read(i,128,4)))>5:raise RuntimeError('Wait until arm stops')
  if self.read(16,0,2)!=1200 or self.read(16,11,1)!=5:raise RuntimeError('ID16 model1200/mode5 required')
  if self.read(16,10,1)&12 or self.read(16,98,1):raise RuntimeError('Unexpected ID16 drive/watchdog configuration')
  if self.read(16,38,2)!=600 or not self.read(16,63,1)&0x20:raise RuntimeError('Current Limit600 and overload shutdown required')
  self.event('preflight',arm=self.arm,gripper=signed(self.read(16,132,4)),torque=self.read(16,64,1))

 def open(self):
  self.write(102,2,600);self.write(116,4,3000)
  began=time.monotonic()
  while True:
   time.sleep(0.1);p,c=self.sample('opening')
   if 2900<=p<=3150:
    self.event('open_accepted',actual=p,target=3000,note='approximate open; operator verifies physical clearance')
    return
   if time.monotonic()-began>8:raise RuntimeError('Opening timeout; no retry')

 def close_contact(self):
  start=signed(self.read(16,132,4))
  self.write(102,2,600);self.write(116,4,2100)
  began=time.monotonic();history=[]
  while True:
   time.sleep(0.1);p,c=self.sample('closing');now=time.monotonic()
   history.append((now,p));history=[(t,v) for t,v in history if now-t<=0.65]
   still=len(history)>=4 and history[-1][0]-history[0][0]>=0.35 and max(v for _,v in history)-min(v for _,v in history)<=8
   if still and abs(c)>=40 and abs(p-start)>=50:
    if not 2140<=p<=2500:raise RuntimeError(f'Unexpected contact at{p}')
    # Stop seeking2100 immediately; retain only a low-current position hold.
    self.write(116,4,p);self.write(102,2,150)
    self.event('contact_stop',hold_goal=p,hold_current=150,note='contact candidate only')
    return p
   if abs(p-2100)<=25:raise RuntimeError('No expected sponge contact before closed target')
   if now-began>7:raise RuntimeError('Closing timeout')

 def run(self):
  self.inspect()
  print('Sponge MUST rest on turntable. No arm commands. Clear hands; contact hold150 for5s, then reopen.',flush=True)
  if input('Enter = one trial; anything else = cancel: ').strip():return
  self.inspect()
  self.log_path.parent.mkdir(parents=True,exist_ok=True);self.log=self.log_path.open('a',encoding='utf-8')
  self.old=(self.read(16,108,4),self.read(16,112,4),self.read(16,102,2))
  self.active=True
  self.write(108,4,8);v=min(15,self.read(16,44,4))
  if v<=0:raise RuntimeError('Velocity limit0')
  self.write(112,4,v)
  if not self.read(16,64,1):
   self.write(116,4,signed(self.read(16,132,4)));self.write(102,2,600);self.write(64,1,1)
  self.open();contact=self.close_contact()
  began=time.monotonic()
  while time.monotonic()-began<5:
   time.sleep(0.1);p,c=self.sample('holding150')
   if self.read(16,116,4)!=contact or self.read(16,102,2)!=150:raise RuntimeError('Hold settings changed externally')
   if abs(p-contact)>75:raise RuntimeError('Finger position drift>75; inspect grip')
  self.event('hold_test_complete',note='5s electrical/motion check only; operator assesses grip, NO lift')
  self.open();self.event('trial_complete')

 def cleanup(self):
  if self.active:
   try:self.write(64,1,0);print('ID16 torque OFF. Arm untouched.',flush=True)
   except Exception as exc:print('Torque OFF check needed:',exc,flush=True)
   # Leave the lower hold-current setting; never restore600 automatically after a fault.
   if self.old:
    try:self.write(108,4,self.old[0]);self.write(112,4,self.old[1])
    except Exception as exc:print('Profile restore check needed:',exc,flush=True)
  if self.log:self.log.close()
  self.port.closePort()


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',default='/dev/ttyACM0')
 p.add_argument('--run',action='store_true');p.add_argument('--log',default='/tmp/omx_grip_hold_log.jsonl')
 args=p.parse_args();r=Test(args)
 try:
  print('OMX grip hold v1.1 - open2900+ / supported sponge / no arm writes',flush=True)
  if args.run:r.run()
  else:r.inspect();print('READ ONLY complete; no writes.')
 finally:r.cleanup()


if __name__=='__main__':
 try:main()
 except KeyboardInterrupt:print('Stopped; no arm motion, gripper OFF requested.')
 except Exception as exc:raise SystemExit(f'ERROR: {exc}')
