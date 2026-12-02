#!/usr/bin/env python3
"""Dedicated ID16 one-shot closure. Mode5, measured profiles A0/V0 required.
No arm accesses; no mode/EEPROM/profile writes; no opening/reboot/retry.
"""
from collections import deque
import time

def signed(v,bits=32):return v-(1<<bits) if v>=(1<<(bits-1)) else v

class Gripper:
    def __init__(self,robot):
        self.robot=robot;self.prepared=False;self.holding=False;self.started=False

    def read(self,address,size):
        for attempt in range(3):
            value,result,error=getattr(self.robot.packet,f'read{size}ByteTxRx')(self.robot.port,16,address)
            if result==self.robot.ok:
                if error&0x7f:raise RuntimeError(f'ID16 read{address}: error={error}')
                return value
            if result!=-3002 or attempt==2:
                raise RuntimeError(f'ID16 read{address}: result={result}, error={error}')
            self.robot.event('id16_read_retry',address=address,attempt=attempt+1,result=result)
            self.robot.port.clearPort()
            time.sleep(.01)

    def write(self,address,size,value):
        if (address,size) not in ((64,1),(102,2),(116,4)):
            raise RuntimeError('ID16 write blocked')
        result,error=getattr(self.robot.packet,f'write{size}ByteTxRx')(self.robot.port,16,address,value)
        if result==-3002:
            # A corrupted acknowledgement does not prove the write failed.
            # Read back state; NEVER retransmit a closing/torque command here.
            self.robot.port.clearPort();time.sleep(.01)
            actual=self.read(address,size)
            if actual!=value:raise RuntimeError(f'ID16 write{address}: acknowledgement corrupt; readback={actual}, expected={value}')
            self.robot.event('id16_write_ack_recovered',address=address,value=actual)
        elif result!=self.robot.ok or error&0x7f:
            raise RuntimeError(f'ID16 write{address}: result={result}, error={error}')

    def health(self):
        error=self.read(70,1)
        if error:raise RuntimeError(f'ID16 Hardware Error=0x{error:02X}')
        if not self.read(63,1)&1:
            raise RuntimeError('ID16 hardware input-voltage shutdown must remain enabled')
        if not getattr(self,'_voltage_protection_checked',False):
            low_limit,high_limit=self.read(34,2),self.read(32,2)
            if not 35<=low_limit<high_limit<=70:
                raise RuntimeError('ID16 unexpected hardware voltage limits; no automatic changes')
            self._voltage_protection_checked=True
        voltage=self.read(144,2)/10
        if not 3.<=voltage<=7.:raise RuntimeError(f'ID16 voltage={voltage}V')
        if not 3.7<=voltage<=6. and time.monotonic()-getattr(self,'_voltage_warning_at',-1e9)>=1:
            self.robot.event('voltage_monitor_warning',id=16,voltage_V=voltage,software_bounds_V=[3.,7.],normal_operating_V=[3.7,6.],hardware_shutdown_unchanged=True)
            self._voltage_warning_at=time.monotonic()
        if self.read(146,1)>=60:raise RuntimeError('ID16 temperature>=60C')

    def preflight(self):
        self.health()
        if self.read(11,1)!=5:raise RuntimeError('ID16 must already be mode5')
        if not self.read(63,1)&0x20:raise RuntimeError('ID16 overload shutdown must remain enabled')
        if self.read(38,2)!=600:raise RuntimeError('ID16 Current Limit must match measured600mA')
        if (self.read(108,4),self.read(112,4))!=(0,0):
            raise RuntimeError('ID16 A/V differ from measured0/0; closing delay0.86s is not applicable')
        p=signed(self.read(132,4))
        if not 2850<=p<=3100:raise RuntimeError(f'ID16 must start EMPTY/OPEN near3000; actual={p}')
        if abs(signed(self.read(128,4)))>5:raise RuntimeError('ID16 still moving')
        self.robot.event('id16_preflight',position=p,torque=self.read(64,1),mode=5,
                         current_limit=600,profile_accel=0,profile_velocity=0)

    def prepare(self):
        self.preflight()
        p=signed(self.read(132,4))
        self.write(102,2,600)
        # Position hold at current opening; never force goal3000 against a stop.
        self.write(116,4,p)
        self.prepared=True
        if self.read(64,1)==0:self.write(64,1,1)
        self.robot.event('id16_prepared',opening_position=p)

    def close_once(self,target_time,arm_health):
        arm_health()
        self.health()
        if not self.prepared:raise RuntimeError('ID16 not prepared')
        if time.monotonic()>target_time-.86+.05:raise RuntimeError('Closing start deadline missed; no close')
        start=signed(self.read(132,4));self.started=True
        if time.monotonic()>target_time-.86+.05:raise RuntimeError('Closing start deadline missed after read; no close')
        before=time.monotonic();self.write(116,4,2100);began=time.monotonic()
        self.robot.event('close_command',goal=2100,command_before_s=before,command_done_s=began,
                         expected_contact_s=target_time,late_by_s=began-(target_time-.86))
        history=deque();next_report=0.;next_arm=0.;next_health=0.
        while True:
            now=time.monotonic()
            if now>=next_arm:
                arm_health();next_arm=now+.25
            if now>=next_health:
                self.health()
                if self.read(64,1)!=1:raise RuntimeError('ID16 torque becameOFF while closing')
                if self.read(116,4)!=2100:raise RuntimeError('ID16 goal changed externally')
                next_health=now+.1
            p=signed(self.read(132,4));current=signed(self.read(126,2),16)
            history.append((now,p))
            while history and now-history[0][0]>.4:history.popleft()
            if now>=next_report:
                self.robot.event('close_sample',position=p,current_mA=current,
                                 elapsed_s=now-began,pwm=signed(self.read(124,2),16))
                next_report=now+.1
            # A candidate, not proof of object contact; operator must verify.
            stable=len(history)>=4 and history[-1][0]-history[0][0]>=.18 and max(v for _,v in history)-min(v for _,v in history)<=8
            if stable and abs(current)>=40 and start-p>=50:
                if not 2140<=p<=2500:raise RuntimeError(f'Unexpected contact candidate at{p}')
                self.write(102,2,150);self.write(116,4,p);self.holding=True
                self.robot.event('contact_candidate',position=p,hold_current_mA=150,
                                 candidate_s=time.monotonic(),expected_contact_s=target_time,
                                 note='Position/current heuristic, not measured physical contact time')
                return p
            if p<=2125:raise RuntimeError('Closed without expected block contact; no retry')
            if now-began>2.5:raise RuntimeError('Closing timeout; no retry')
            time.sleep(.04)

    def abort(self):
        if self.holding:
            try:
                if self.read(70,1):
                    self.write(64,1,0)
                    print('ID16 fault: torqueOFF requested.',flush=True)
                else:
                    print('ID16 settings retained (readback):',dict(torque=self.read(64,1),goal_current_mA=self.read(102,2),goal_position=self.read(116,4),position=self.read(132,4)),flush=True)
            except Exception as e:print('ID16 hold-state check failed:',e,flush=True)
        elif self.prepared:
            try:
                self.write(64,1,0)
                if self.read(64,1)!=0:raise RuntimeError('TorqueOFF readback failed')
                print('ID16 torqueOFF confirmed; no reopening/retry.',flush=True)
            except Exception as e:print('ID16 torqueOFF failed:',e,flush=True)
