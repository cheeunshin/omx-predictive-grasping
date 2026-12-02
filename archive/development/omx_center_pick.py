#!/usr/bin/env python3
"""OMX-F taught-center grasp trial, v1.5. No vision/IK/lift.

Default: read-only preflight. --run: operator-stepped single cycle.
Run ONLY at the unchanged, taught table/turntable arrangement.
Joint interpolation is not collision detection or a certified Cartesian path.
Wizard/ROS/other serial controllers must disconnect before running.
Arm torque must already be ON, holding a pose inside the taught neighborhood.
No mode/EEPROM changes. Temporary RAM profiles are restored on exit.
Ctrl+C requests best-effort position hold; it is NOT a hardware emergency stop.
"""
import argparse
import json
import math
from pathlib import Path
import time

OBSERVE = {11: 2000, 12: 1650, 13: 1700, 14: 3000, 15: 2000}
APPROACH = {11: 2000, 12: 2100, 13: 2000, 14: 2800, 15: 2000}
# Latest operator-confirmed actual pose: full gripper sweep clears the turntable.
GRIP_POSE_TOL = 15
GRIP_START_TOL = 50
ENVELOPE = {11: (1800, 2200), 12: (1500, 2250), 13: (1550, 2150),
            14: (2650, 3150), 15: (1800, 2200), 16: (1850, 3150)}
OPEN, CLOSE = 3000, 2000
IDS = tuple(range(11, 17))
# ID 14's 36-pulse offset was observed at an operator-verified approach pose.
ARRIVAL_TOL = {11: 35, 12: 35, 13: 35, 14: 45, 15: 35, 16: 35}


def signed(value, bits):
    return value - (1 << bits) if value >= (1 << (bits - 1)) else value


def trajectory(start, target, seconds, hz=25):
    steps = max(1, math.ceil(seconds * hz))
    for index in range(1, steps + 1):
        t = index / steps
        blend = 10*t**3 - 15*t**4 + 6*t**5
        yield seconds * t, {
            i: round(start[i] + (target[i] - start[i])*blend) for i in target
        }


class Robot:
    def __init__(self, args):
        from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncWrite, COMM_SUCCESS
        self.ok = COMM_SUCCESS
        self.port = PortHandler(args.port)
        self.packet = PacketHandler(2.0)
        self.group = GroupSyncWrite(self.port, self.packet, 116, 4)
        self.log_path = Path(args.log)
        self.log = None
        self.saved_profiles = {}
        self.active = False
        self.grip_touched = False
        self.complete = False
        self.grip_only = args.grip_only
        if not self.port.openPort():
            raise RuntimeError('Cannot open port')
        if not self.port.setBaudRate(1000000):
            self.port.closePort()
            raise RuntimeError('Cannot set baudrate')

    def read(self, i, address, size):
        value, result, error = getattr(self.packet, f'read{size}ByteTxRx')(self.port, i, address)
        if result != self.ok or error & 0x7F:
            raise RuntimeError(f'ID {i}, read {address}: {self.packet.getTxRxResult(result)}, error={error}')
        return value

    def write(self, i, address, size, value):
        result, error = getattr(self.packet, f'write{size}ByteTxRx')(self.port, i, address, value)
        if result != self.ok or error & 0x7F:
            raise RuntimeError(f'ID {i}, write {address}: {self.packet.getTxRxResult(result)}, error={error}')

    def positions(self):
        return {i: signed(self.read(i, 132, 4), 32) for i in IDS}

    def event(self, name, **data):
        record = dict(event=name, wall_time=time.time(), monotonic_s=time.monotonic(), **data)
        if self.log:
            self.log.write(json.dumps(record) + '\n')
            self.log.flush()
        print(name, data, flush=True)

    def check(self, require_arm_on=True):
        for i in IDS:
            hw = self.read(i, 70, 1)
            if hw:
                raise RuntimeError(f'ID {i}: Hardware Error=0x{hw:02X}; motion blocked')
            expected = 4 if i != 16 else 5
            if self.read(i, 11, 1) != expected:
                raise RuntimeError(f'ID {i}: expected operating mode {expected}; no automatic mode changes')
            if self.read(i, 10, 1) & 12:
                raise RuntimeError(f'ID {i}: time-based profile or auto torque-on is enabled; configuration needs review')
            if self.read(i, 98, 1) != 0:
                raise RuntimeError(f'ID {i}: Bus Watchdog is enabled; operator pauses require configuration review')
            if self.read(i, 146, 1) >= 60:
                raise RuntimeError(f'ID {i}: temperature >= 60 C')
            volts = self.read(i, 144, 2) / 10
            lower, upper = (10.0, 13.0) if i <= 13 else (3.7, 6.0)
            if not lower <= volts <= upper:
                raise RuntimeError(f'ID {i}: input voltage {volts}V outside trial bounds')
            if require_arm_on and i != 16 and self.read(i, 64, 1) != 1:
                raise RuntimeError(f'ID {i}: arm torque is OFF. Support arm and establish taught hold in Wizard first.')

    def preflight(self, moving):
        self.check(require_arm_on=moving)
        q = self.positions()
        for i in IDS:
            self.event('motor', id=i, position=q[i], mode=self.read(i, 11, 1),
                       torque=self.read(i, 64, 1), voltage_V=self.read(i, 144, 2)/10)
            lo, hi = ENVELOPE[i]
            if moving and not lo <= q[i] <= hi:
                raise RuntimeError(f'ID {i}: position {q[i]} outside taught trial neighborhood {lo}..{hi}')
        if self.read(16, 38, 2) < 600:
            raise RuntimeError('Gripper Current Limit is below 600; not changing EEPROM')
        if not self.read(16,63,1) & 0x20:
            raise RuntimeError('Gripper overload shutdown is disabled; review protection before motion')
        if self.read(16, 52, 4) > CLOSE or self.read(16, 48, 4) < OPEN:
            raise RuntimeError('Gripper position limits exclude 2000..3000')
        return q

    def prepare(self):
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log = self.log_path.open('a', encoding='utf-8')
        self.active = True
        # Hold current arm targets before altering RAM profiles.
        q = self.positions()
        if not self.grip_only:
            for i in range(11, 16):
                self.write(i, 116, 4, q[i])
        for i in ((16,) if self.grip_only else IDS):
            self.saved_profiles[i] = (self.read(i, 108, 4), self.read(i, 112, 4))
            self.write(i, 108, 4, 10)
            self.write(i, 112, 4, min(20, self.read(i, 44, 4)))
            if self.read(i, 112, 4) == 0:
                raise RuntimeError(f'ID {i}: zero profile velocity; aborting')
        self.grip_touched = True
        self.write(16, 102, 2, 600)
        self.write(16, 116, 4, q[16])
        self.write(16, 64, 1, 1)

    def move(self, target, seconds, contact=False):
        if set(target) == {16}:
            return self.move_gripper(target[16], seconds, contact)
        self.check()
        start = self.positions()
        self.event('move_start', target=target, seconds=seconds, contact_allowed=contact)
        t0 = time.monotonic()
        last_check = -1.0
        for elapsed, command in trajectory(start, target, seconds):
            time.sleep(max(0, t0 + elapsed - time.monotonic()))
            self.group.clearParam()
            for i, value in command.items():
                if not ENVELOPE[i][0] <= value <= ENVELOPE[i][1]:
                    raise RuntimeError(f'ID {i}: target outside trial bounds')
                if not self.group.addParam(i, list((value & 0xffffffff).to_bytes(4, 'little'))):
                    raise RuntimeError('Cannot build sync write')
            result = self.group.txPacket()
            self.group.clearParam()
            if result != self.ok:
                raise RuntimeError(self.packet.getTxRxResult(result))
            if elapsed - last_check >= 0.25:
                self.check()
                actual = self.positions()
                self.event('sample', positions=actual, commanded=command,
                           gripper_current_mA=signed(self.read(16, 126, 2), 16))
                for i in command:
                    if not (contact and i == 16) and abs(actual[i]-command[i]) > 150:
                        raise RuntimeError(f'ID {i}: excessive following error')
                last_check = elapsed
        deadline = time.monotonic() + (0.5 if contact else 3.0)
        while True:
            actual = self.positions()
            self.check()
            if contact or all(abs(actual[i]-target[i]) <= ARRIVAL_TOL[i] for i in target):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Arrival timeout: {actual}')
            time.sleep(0.1)
        self.event('move_end', positions=actual)

    def move_gripper(self, target, seconds, contact):
        """One goal write; internal velocity-based profile handles the move.

        Closing may stop against the sponge. Opening must reach the open pose.
        There is no automatic retry or current increase after a fault/stall.
        """
        self.check()
        if not CLOSE <= target <= OPEN:
            raise RuntimeError('Gripper target outside taught 2000..3000 range')
        start = self.positions()[16]
        self.write(16, 102, 2, 600)
        self.event('gripper_single_goal', start=start, target=target, contact_allowed=contact)
        self.write(16, 116, 4, target)
        began = time.monotonic()
        checkpoint_time, checkpoint_pos = began, start
        history = []
        while True:
            time.sleep(0.1)
            self.check()
            q = self.positions()
            actual = q[16]
            self.event('gripper_sample', target=target, positions=q,
                       gripper_current_mA=signed(self.read(16, 126, 2), 16),
                       gripper_pwm=signed(self.read(16, 124, 2), 16),
                       gripper_voltage_V=self.read(16, 144, 2)/10)
            if self.read(16, 64, 1) != 1 or self.read(16, 116, 4) != target:
                raise RuntimeError('Gripper torque/goal changed unexpectedly')
            if any(abs(q[i] - self.grip_arm_hold[i]) > GRIP_POSE_TOL for i in range(11,16)):
                raise RuntimeError('Arm drift during gripper motion')
            now = time.monotonic()
            if contact:
                history.append((now, actual))
                history = [(t,p) for t,p in history if now-t <= 0.65]
                still = (len(history) >= 3 and history[-1][0]-history[0][0] >= 0.35
                         and max(p for _,p in history)-min(p for _,p in history) <= 8)
                loaded = abs(signed(self.read(16,126,2),16)) >= 60
                # A stall is only a contact candidate; operator judges grasp success.
                if abs(actual-target) <= ARRIVAL_TOL[16] or (still and loaded and abs(actual-start) >= 50):
                    self.write(16, 102, 2, 200)
                    self.write(16, 116, 4, actual)
                    self.event('close_stop', reason='contact_candidate' if abs(actual-target)>35 else 'target_reached',
                               actual=actual, note='not proof of grasp; reopening next, no timed squeeze')
                    break
                if still and now-began >= 2 and abs(actual-start) < 50:
                    raise RuntimeError('Closing did not start reliably; contact not confirmed')
                if now-began >= max(5.0,seconds):
                    raise RuntimeError('Closing timeout; no prolonged squeeze')
            else:
                if abs(actual-target) <= ARRIVAL_TOL[16]:
                    break
                if now - checkpoint_time >= 2.0:
                    if abs(actual-checkpoint_pos) < 8:
                        raise RuntimeError('Gripper opening stalled for 2s; no current increase/retry')
                    checkpoint_time, checkpoint_pos = now, actual
                if now - began >= max(8.0, seconds):
                    raise RuntimeError(f'Gripper opening timeout: target={target}, actual={actual}')
        self.event('gripper_end', positions=q, contact_allowed=contact)

    def prompt(self, message):
        print('\n' + message, flush=True)
        if input('Enter = continue; anything else = stop: ').strip():
            raise KeyboardInterrupt

    def cleanup(self):
        if self.active:
            # Never remove gravity-supporting arm torque. Best-effort hold only.
            for i in (() if self.grip_only else range(11, 16)):
                try:
                    self.write(i, 116, 4, signed(self.read(i, 132, 4), 32))
                except Exception as exc:
                    print(f'HOLD FAILED ID {i}: {exc}', flush=True)
            if self.grip_touched and not self.complete:
                try:
                    self.write(16, 64, 1, 0)
                    print('Gripper torque OFF; this trial does not lift the sponge.')
                except Exception as exc:
                    print('Gripper torque OFF failed:', exc)
            for i, (accel, velocity) in self.saved_profiles.items():
                try:
                    if i == 16:
                        self.write(i, 116, 4, signed(self.read(i, 132, 4), 32))
                    self.write(i, 108, 4, accel)
                    self.write(i, 112, 4, velocity)
                except Exception as exc:
                    print(f'Profile restore failed ID {i}: {exc}')
        if self.log:
            self.log.close()
        self.port.closePort()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='/dev/ttyACM0')
    p.add_argument('--run', action='store_true', help='Enable operator-stepped physical motion')
    p.add_argument('--reset-gripper', action='store_true',
                   help='With sponge supported: torque OFF and reboot ONLY ID16; no arm commands')
    p.add_argument('--grip-only', action='store_true',
                   help='At the verified approach pose: open, close briefly, reopen; no arm trajectory')
    p.add_argument('--log', default='/tmp/omx_center_pick_log.jsonl')
    args = p.parse_args()
    robot = Robot(args)
    try:
        print('OMX center pick v1.5 - start tolerance +/-50 / immediate release', flush=True)
        if args.reset_gripper:
            if args.run or args.grip_only:
                raise RuntimeError('Use --reset-gripper by itself')
            if robot.read(16,0,2) != 1200:
                raise RuntimeError('Unexpected gripper model')
            hw = robot.read(16,70,1)
            if hw & ~0x20:
                raise RuntimeError(f'Other hardware fault 0x{hw:02X}; inspect before reset')
            robot.write(16,64,1,0)
            if robot.read(16,64,1) != 0:
                raise RuntimeError('Gripper torque OFF not confirmed')
            result,error = robot.packet.reboot(robot.port,16)
            if result != robot.ok or error & 0x7F:
                raise RuntimeError(f'Reboot response error: {result}, {error}')
            time.sleep(1.5)
            hw = robot.read(16,70,1)
            print(f'ID16 Hardware=0x{hw:02X}, Torque={robot.read(16,64,1)}, Position={robot.read(16,132,4)}')
            if hw:
                raise RuntimeError('Fault persists after reboot; do not run')
            print('Gripper reset complete. Arm untouched; gripper torque remains OFF.')
            return
        current = robot.preflight(args.run)
        if not args.run:
            print('READ-ONLY CHECK COMPLETE. No settings changed. Use --run for motion.')
            return
        if args.grip_only:
            accepted = all(abs(current[i]-APPROACH[i]) <= GRIP_START_TOL for i in APPROACH)
            if not accepted:
                raise RuntimeError('Current arm pose is not within the verified approach neighborhood; no motion')
            robot.prompt('GRIP-ONLY: no arm register writes; keep existing arm hold. Full finger sweep must clear turntable. Sponge must rest on turntable. Clear hands. Open -> close -> reopen; NO LIFT.')
            robot.prepare()
            robot.grip_arm_hold = {i: robot.positions()[i] for i in range(11,16)}
            robot.move({16: OPEN}, 5.0)
            robot.move({16: CLOSE}, 4.0, contact=True)
            robot.move({16: OPEN}, 5.0)
            robot.complete = True
            robot.event('grip_only_complete', result='Gripper sequence finished; operator must assess actual grasp')
            print('Arm held at current approach pose; gripper OPEN. No observation return. Log:', args.log)
            return
        robot.prompt('Clear work area. Sponge must NOT be held. Stage 1: open gripper, then move to OBSERVE in 6s.')
        robot.prepare()
        robot.grip_arm_hold = {i: robot.positions()[i] for i in range(11,16)}
        robot.move({16: OPEN}, 5.0)
        robot.move(OBSERVE, 6.0)
        robot.prompt('Place sponge at taught center; remove hands. Stage 2: move to APPROACH in 6s. Watch entire path.')
        robot.move(APPROACH, 6.0)
        robot.grip_arm_hold = {i: robot.positions()[i] for i in range(11,16)}
        robot.prompt('Stage 3: close toward 2000, stop on contact candidate, immediately reopen. NO LIFT. Clear fingers.')
        robot.move({16: CLOSE}, 4.0, contact=True)
        robot.move({16: OPEN}, 5.0)
        robot.prompt('Confirm sponge released. Stage 4: return to OBSERVE in 6s.')
        robot.move(OBSERVE, 6.0)
        robot.complete = True
        robot.event('cycle_complete', result='Motion sequence finished; operator must assess grasp success')
        print('Arm stays torque-ON at observation pose; gripper stays OPEN. Log:', args.log)
    finally:
        robot.cleanup()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nSTOP requested. Review pose before restarting. No automatic return.')
    except Exception as exc:
        raise SystemExit(f'ERROR: {exc}')
