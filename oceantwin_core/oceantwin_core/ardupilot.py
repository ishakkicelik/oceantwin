"""ArduPilot steers a vehicle of OceanTwin (software in the loop).

ArduPilot runs as a program of its own and computes the pulses for the thrusters, as on the real boat. OceanTwin sends it the motion of
the vehicle and gets the pulses back. Both step together, so the speed of the computer changes no result. In a scenario:

    vehicles:
      - name: boat
        model: otter
        controller: {code: "oceantwin_core.ardupilot:ArduPilot"}

`oceantwin ardupilot my_scenario.yaml` prints the command that starts ArduPilot, and the parameters that fit the vehicle.

The messages follow libraries/SITL/examples/JSON/readme.md of ArduPilot (interface "JSON"): ArduPilot sends the pulses of 16 or 32
servos to the UDP port 9002, and OceanTwin answers with a line of JSON: time, turn rate, acceleration without gravity (as an
accelerometer shows it), position, attitude and velocity in north, east, down. This file was written from that description. It
contains no code of ArduPilot.
"""
import json
import socket
import struct
import time

import numpy as np

from .frames import euler_from_rotation

FORMATS = {18458: struct.Struct('<HHI16H'), 29569: struct.Struct('<HHI32H')}
# Pulses in us for full astern, stop and full ahead
PULSES = (1100.0, 1500.0, 1900.0)
# How the outputs of ArduPilot belong to the actuators: function in the parameters of ArduPilot for each servo.
# 73, 74: throttle left and right, 26: steering, 70: throttle, 33 to 40: motor 1 to 8
SKID = {1: ('port', 73), 3: ('starboard', 74)}
STEER = {1: ('rudder or drives', 26), 3: ('propeller', 70)}
# ArduSub counts the thrusters of the BlueROV2 like we do. The sign says if a pulse above 1500 pushes along our direction
# (AP_Motors6DOF.cpp, frame vectored with six degrees of freedom).
HEAVY = (-1, -1, -1, -1, 1, 1, 1, 1)


def share(pulse, pulses=PULSES):
    """-1 to 1 for a pulse. 0 us, the output of a servo that is off, means stop."""
    low, middle, high = pulses
    pulse = np.asarray(pulse, float)
    x = np.where(pulse >= middle, (pulse - middle) / (high - middle), (pulse - middle) / (middle - low))
    return np.where(pulse <= 0.0, 0.0, np.clip(x, -1.0, 1.0))


class ArduPilot:
    """Controller for own.py. port: UDP port, wait: time in s that the program waits for ArduPilot, on: address to listen on."""

    period = 0.02   # s between two commands

    def __init__(self, vehicle, port=9002, wait=300.0, on='127.0.0.1', pulses=PULSES):
        self.vehicle, self.wait, self.pulses = vehicle, float(wait), tuple(map(float, pulses))
        self.kind = 'heavy' if vehicle.kind == 'rov' else 'skid' if vehicle.command_names == ('port_rad_s', 'starboard_rad_s') \
            else 'steer' if vehicle.command_names == ('rudder_rad', 'propeller_rpm') \
            else 'rudders' if vehicle.command_names[-1] == 'rudder_rad' else 'drives' if any(n.endswith('_angle_rad') for n in vehicle.command_names) else None
        if self.kind is None or self.kind == 'heavy' and vehicle.command.size != 8:
            raise ValueError(f'{vehicle.name} has no connection to ArduPilot yet. Available: bluerov2_heavy, bluerov2_heavy_benzon, '
                             'otter, vehicles with rudders, and vehicles with drives that turn')
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind((on, int(port)))
        self.port = self.socket.getsockname()[1]
        self.sim = self.peer = self.before = self.frame = None
        self.reply, self.rate, self.pwm = b'', 50, np.zeros(16)

    def attach(self, sim):
        self.sim = sim

    def close(self):
        self.socket.close()

    # Pulses to commands of the vehicle

    def command(self, pwm):
        v = self.vehicle
        if self.kind == 'heavy':
            x = np.where(pwm[:8] > 0, pwm[:8] - self.pulses[1], 0.0) * np.array(HEAVY)
            return v.polarity * v.share * v.curve.force_at(v.curve.neutral + v.polarity * x)
        first, second = share(pwm[0], self.pulses), share(pwm[2], self.pulses)
        if self.kind == 'skid':
            # The speed controller of the motor turns the share of the throttle into the same share of the shaft speed
            return np.array([x * (v.n_max if x > 0 else -v.n_min) for x in (first, second)])
        if self.kind == 'drives':
            # All drives behind the middle turn together like an outboard engine. Tunnel thrusters stay off.
            behind = np.array([a and x['position'][0] < 0.0 for a, x in zip(v.azimuth, v.cfg['thrusters'])])
            most = [np.radians(min(x.get('max_angle_deg', 35.0), 35.0)) for x in v.cfg['thrusters'] if x['type'] == 'azimuth']
            return np.concatenate([np.where(behind, second * v.max_rpm, 0.0), np.where(behind[v.azimuth], -first * np.array(most), 0.0)])
        if self.kind == 'rudders':  # all propellers get the same share
            return np.append(second * v.max_rpm, first * v.largest)
        return np.array([first * v.max_rudder, second * v.max_rpm])

    # Exchange with ArduPilot

    def receive(self):
        """Wait for the next pulses. ArduPilot sends the same ones again if an answer was lost."""
        end = time.monotonic() + self.wait
        if self.peer is None:
            print(f'OceanTwin waits for ArduPilot on UDP port {self.port}', flush=True)
        while True:
            self.socket.settimeout(min(1.0, max(end - time.monotonic(), 0.01)))
            try:
                data, peer = self.socket.recvfrom(256)
            except (socket.timeout, ConnectionResetError):
                if time.monotonic() > end:
                    raise TimeoutError(f'no message from ArduPilot on UDP port {self.port} for {self.wait:g} s') from None
                continue
            shape = FORMATS.get(struct.unpack_from('<H', data)[0]) if len(data) >= 2 else None
            if shape is None or len(data) != shape.size:
                continue
            _, rate, frame, *pwm = shape.unpack(data)
            if peer == self.peer and frame == self.frame and self.reply:
                self.socket.sendto(self.reply, peer)
                continue
            self.peer, self.frame, self.rate, self.pwm = peer, frame, max(rate, 1), np.array(pwm, float)
            return

    def send(self, t, position, R, velocity, turn, force):
        q = lambda a: [round(float(x), 9) for x in a]
        message = {'timestamp': round(t, 9), 'imu': {'gyro': q(turn), 'accel_body': q(force)}, 'position': q(position),
                   'attitude': q(euler_from_rotation(R)), 'velocity': q(velocity)}
        message.update(self.extra)
        # Without spaces, because ArduPilot looks for the exact text
        self.reply = ('\n' + json.dumps(message, separators=(',', ':')) + '\n').encode()
        self.socket.sendto(self.reply, self.peer)

    @property
    def extra(self):
        """Wind relative to the boat (0: from ahead, clockwise) and the depth below the transducer."""
        s = self.sim
        if s is None:
            return {}
        x, y = s.position[:2]
        wind = np.asarray(s.ocean.wind.at(x, y), float)[:2] - (s.R @ s.nu[:3])[:2]
        c, d = np.array([s.R[0, 0], s.R[1, 0]]) / max(np.hypot(s.R[0, 0], s.R[1, 0]), 1e-9), s.ocean.depth_at(x, y) - s.position[2]
        ahead, side = c @ wind, c[0] * wind[1] - c[1] * wind[0]
        out = {'windvane': {'direction': round(float(np.arctan2(-side, -ahead) % (2.0 * np.pi)), 5), 'speed': round(float(np.hypot(ahead, side)), 4)}}
        if np.isfinite(d):
            out['rng_1'] = round(float(max(d, 0.0)), 3)
        return out

    def update(self, state, dt, measurements):
        now = (self.sim.t if self.sim is not None else 0.0, np.array(state.position, float), np.array(state.R, float), np.array(state.nu, float))
        down = np.array([0.0, 0.0, self.vehicle.g])
        if self.before is None:
            self.receive()
            t, p, R, nu = now
            self.send(t, p, R, R @ nu[:3], nu[3:], -R.T @ down)
        else:
            # ArduPilot works with more steps than we do. Between our two states the acceleration is constant.
            (t0, p0, R0, nu0), (t1, p1, R1, nu1) = self.before, now
            T, v0, v1 = t1 - t0, R0 @ nu0[:3], R1 @ nu1[:3]
            n = max(1, round(T * self.rate))
            turn = _turn(R0.T @ R1)
            for i in range(1, n + 1):
                self.receive()
                s = i / n
                R = R0 @ _rotation(s * turn)
                p = p0 + T * (s * v0 + 0.5 * s * s * (v1 - v0)) + s * s * (3.0 - 2.0 * s) * (p1 - p0 - 0.5 * T * (v0 + v1))
                self.send(t0 + s * T, p, R, v0 + s * (v1 - v0), nu0[3:] + s * (nu1[3:] - nu0[3:]), R.T @ ((v1 - v0) / T - down))
        self.before = now
        return self.command(self.pwm)


def _turn(R):
    """Axis times angle of a rotation."""
    c = np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0)
    a, v = np.arccos(c), np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return 0.5 * v if a < 1e-6 else v * a / (2.0 * np.sin(a))


def _rotation(v):
    a = float(np.linalg.norm(v))
    K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + K + 0.5 * K @ K if a < 1e-6 else np.eye(3) + np.sin(a) / a * K + (1.0 - np.cos(a)) / a ** 2 * K @ K


def parameters(vehicle):
    """Parameters of ArduPilot that fit the vehicle, as text for a .parm file, and the name of its program."""
    link = ArduPilot(vehicle, port=0)
    link.close()
    if link.kind == 'heavy':
        # The simulated barometers of ArduPilot have a noise of 0.2 m. The pressure sensor of our ROV has about 1 cm (100 Pa).
        rows = [('FRAME_CONFIG', 2), *((f'SERVO{i}_FUNCTION', 32 + i) for i in range(1, 9)), ('SIM_BARO_RND', 0.01), ('SIM_BAR2_RND', 0.01)]
        return 'ardusub', 'vectored_6dof', rows
    used = SKID if link.kind == 'skid' else STEER
    rows = [('FRAME_CLASS', 2)]
    for i, (_, function) in used.items():
        rows += [(f'SERVO{i}_FUNCTION', function), (f'SERVO{i}_MIN', PULSES[0]), (f'SERVO{i}_TRIM', PULSES[1]), (f'SERVO{i}_MAX', PULSES[2])]
    return 'ardurover', 'rover', rows


def explain(scenario):
    """What to type to start ArduPilot for the vehicles of a scenario that have this controller."""
    from .scenario import build_scenario, load_scenario
    from .vehicles import load_vehicle
    cfg = load_scenario(scenario)
    found = [v for v in cfg['vehicles'] if 'ardupilot:ArduPilot' in str((v.get('controller') or {}).get('code', ''))]
    if not found:
        raise ValueError(f'no vehicle in {scenario} has the entry controller: {{code: "oceantwin_core.ardupilot:ArduPilot"}}')
    for v in cfg['vehicles']:
        v.pop('controller', None)
    world = build_scenario(cfg)[1]
    # Without a measured map the sea lies in Monterey Bay. ArduPilot does not accept the place 0, 0.
    place = getattr(getattr(world, 'ground', None), 'place', None) or (36.75, -122.10)
    out = []
    for i, v in enumerate(found):
        program, frame, rows = parameters(load_vehicle(v['model']))
        name = v.get('name', v['model'])
        out.append((name, f'{name}.parm', ''.join(f'{k} {x:g}\n' for k, x in rows),
                    f'{program} --model JSON:127.0.0.1 --home {place[0]:.6f},{place[1]:.6f},0,{v.get("heading", 0.0):g} --defaults {name}.parm -I{i}'))
    return out
