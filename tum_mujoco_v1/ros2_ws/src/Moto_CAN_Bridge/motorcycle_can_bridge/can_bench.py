"""Interactive CAN bench utility. Uses the same exclusive adapter transport as ROS."""
import argparse
import math
import shlex
import struct
import threading
import time

from .can_transport import Transport, decode_brake_status
from .speed_protocol import decode_speed_frame
from .supportwheel_protocol import decode_support_wheel_frame
from .cubemars_protocol import (
    STEERING_DEFAULT_ACCELERATION_ERPM_S2, STEERING_DEFAULT_SPEED_ERPM,
    STEERING_ZERO_DEG, decode_state, motor_to_steering,
    position_velocity_command, steering_to_motor,
)

HELP = '''Commands:
  speed status | speed stop | speed set <km/h>
  wheel position | wheel status | wheel stop | wheel extend | wheel retract
  brake apply | brake release
  steering status <id> | steering move <id> <degrees>
  help | quit
Motion commands require --enable-motion. Steering motion additionally requires
--steering-min-deg and --steering-max-deg. CubeMars ID must be verified.\n'''


def standard_frame(identifier, payload):
    if not 0 <= identifier <= 0x7ff or len(payload) > 8:
        raise ValueError('Invalid standard frame')
    return bytes((0xaa, 0xc0 | len(payload))) + struct.pack('<H', identifier) + payload + b'\x55'


def build_command(words, enable_motion=False, speed_max=None, steering_limits=None):
    """Return (serial packet, description); do not touch hardware."""
    if len(words) == 2 and words[0] == 'speed' and words[1] in ('status', 'stop'):
        code = {'status': 2, 'stop': 0}[words[1]]
        return standard_frame(0x200, struct.pack('<BH', code, 0)), f'speed {words[1]}'
    if words == ['wheel', 'position'] or words == ['wheel', 'status']:
        code = 4 if words[1] == 'position' else 5
        return standard_frame(0x100, struct.pack('<BH', code, 0)), f'wheel {words[1]}'
    if words == ['wheel', 'stop']:
        return standard_frame(0x100, struct.pack('<BH', 0, 0)), 'wheel stop'
    if words[0:2] == ['steering', 'status'] and len(words) == 3:
        ident = int(words[2], 0)
        if not 0 <= ident <= 255: raise ValueError('device ID must be 0..255')
        return None, f'Listening for CubeMars feedback from device {ident}'
    if not enable_motion:
        raise ValueError('Motion disabled; restart with --enable-motion')
    if words[0:2] == ['speed', 'set'] and len(words) == 3:
        speed = float(words[2])
        if speed_max is None or not math.isfinite(speed) or not 0 < speed <= speed_max:
            raise ValueError('Set a positive speed no higher than --max-speed-kmh')
        value = math.floor(speed * 10 + 0.5)
        if not 1 <= value <= 700: raise ValueError('speed is outside firmware encoding/range')
        return standard_frame(0x200, struct.pack('<BH', 1, value)), f'speed target {value / 10:g} km/h'
    if len(words) == 2 and words[0] == 'wheel' and words[1] in ('extend', 'retract'):
        code = {'extend': 2, 'retract': 3}[words[1]]
        return standard_frame(0x100, struct.pack('<BH', code, 0)), f'wheel {words[1]}'
    if len(words) == 2 and words[0] == 'brake' and words[1] in ('apply', 'release'):
        value = {'apply': 1, 'release': 0}[words[1]]
        return standard_frame(0x300, bytes([value])), f'brake {words[1]}'
    if words[0:2] == ['steering', 'move'] and len(words) == 4:
        ident, degrees = int(words[2], 0), float(words[3])
        if steering_limits is None or not math.isfinite(degrees) or not steering_limits[0] <= degrees <= steering_limits[1]:
            raise ValueError('Steering target outside explicitly supplied limits')
        motor_position = steering_to_motor(math.radians(degrees))
        motor_degrees = math.degrees(motor_position)
        can_id, payload = position_velocity_command(
            ident, motor_position, STEERING_DEFAULT_SPEED_ERPM,
            STEERING_DEFAULT_ACCELERATION_ERPM_S2)
        return (bytes((0xaa, 0xe0 | len(payload))) + struct.pack('<I', can_id)
                + payload + b'\x55',
                f'steering {degrees:g} deg relative; motor target {motor_degrees:g} deg; '
                f'speed {STEERING_DEFAULT_SPEED_ERPM:g} ERPM; '
                f'accel {STEERING_DEFAULT_ACCELERATION_ERPM_S2:g} ERPM/s^2')
    raise ValueError('Unknown command; type help')


def describe_frame(frame, device_id=None):
    ident, payload = frame[:2]
    extended = len(frame) == 3
    header = f"{'EXT' if extended else 'STD'} ID=0x{ident:X} DLC={len(payload)} DATA={payload.hex(' ')}"
    try:
        if extended and device_id is not None:
            state = decode_state(ident, payload, device_id)
            if state is not None:
                relative = math.degrees(motor_to_steering(state.position_rad))
                return header + f' | CubeMars {state} | steering_relative_deg={relative:.2f}'
        elif not extended and ident == 0x201:
            return header + f' | speed {decode_speed_frame(ident, payload)}'
        elif not extended and ident == 0x101:
            return header + f' | support {decode_support_wheel_frame(ident, payload)}'
        elif not extended and ident == 0x301:
            return header + f' | brake commanded_state={decode_brake_status(ident, payload)} (not physical confirmation)'
    except ValueError as exc:
        return header + f' | invalid frame: {exc}'
    return header


def main():
    ap = argparse.ArgumentParser(description='Independent Waveshare USB-CAN-A interactive bench tool; no ROS nodes')
    ap.add_argument('--port', required=True, help='adapter serial path')
    ap.add_argument('--bitrate', type=int, default=500000)
    ap.add_argument('--baud', type=int, default=2000000)
    ap.add_argument('--enable-motion', action='store_true')
    ap.add_argument('--max-speed-kmh', type=float)
    ap.add_argument('--steering-min-deg', type=float)
    ap.add_argument('--steering-max-deg', type=float)
    ap.add_argument('--steering-id', type=lambda x:int(x,0), help='verified CubeMars ID for feedback decoding')
    args = ap.parse_args()
    if args.max_speed_kmh is not None and (not math.isfinite(args.max_speed_kmh) or not 0 < args.max_speed_kmh <= 70): ap.error('max speed must be in (0, 70]')
    low, high = args.steering_min_deg, args.steering_max_deg
    if (low is None) != (high is None) or (low is not None and (not all(math.isfinite(x) for x in (low, high)) or low >= high)):
        ap.error('provide finite, ordered steering min/max together')
    if args.steering_id is not None and not 0 <= args.steering_id <= 255: ap.error('steering ID must be 0..255')
    print('BENCH ONLY: close ROS bridge and other adapter users. Adapter setup is transmitted on connection.')
    print('Commands are single frames; no heartbeat/watchdog or automatic stop on exit. STOP is not braking.')
    print('CubeMars position-velocity mode is enabled for steering; do not use on an uncontrolled vehicle.')
    print(f'Steering zero: {STEERING_ZERO_DEG:g} deg motor coordinates; limits and targets are relative.')
    print(f'Steering motion defaults: {STEERING_DEFAULT_SPEED_ERPM:g} ERPM, '
          f'{STEERING_DEFAULT_ACCELERATION_ERPM_S2:g} ERPM/s^2.')
    try:
        transport = Transport(args.port, args.baud, args.bitrate)
    except (OSError, ValueError) as exc:
        ap.exit(1, f'Adapter open/config failed: {exc}\n')
    done = threading.Event()
    def listen():
        while not done.is_set():
            try:
                for frame in transport.receive():
                    print('\nRX ' + describe_frame(frame, args.steering_id), flush=True)
                done.wait(.02)
            except OSError as exc:
                print(f'\nCAN adapter read failed: {exc}', flush=True); done.set()
    thread = threading.Thread(target=listen, daemon=True); thread.start()
    print(HELP)
    try:
        while not done.is_set():
            try: words = shlex.split(input('can> ').strip().lower())
            except (EOFError, KeyboardInterrupt): print(); break
            if not words: continue
            if words == ['quit'] or words == ['exit']: break
            if words == ['help']: print(HELP); continue
            try:
                packet, description = build_command(words, args.enable_motion, args.max_speed_kmh, None if low is None else (low, high))
                if packet is None:
                    args.steering_id = int(words[2], 0)
                    print(description); continue
                transport.write(packet)
                print(f'TX {description}; serial write only, delivery/execution not confirmed')
            except (ValueError, OSError) as exc:
                print(f'Command failed: {exc}')
                if isinstance(exc, OSError): break
    finally:
        done.set(); thread.join(timeout=1); transport.close()
        print('Closed; no automatic stop or release was sent.')

if __name__ == '__main__': main()
