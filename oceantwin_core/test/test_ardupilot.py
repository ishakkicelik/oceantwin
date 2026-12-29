"""The connection to ArduPilot, tested with a small program that speaks like ArduPilot."""
import json
import socket
import struct
import threading

import numpy as np
import pytest

from oceantwin_core.ardupilot import ArduPilot, parameters, share
from oceantwin_core.scenario import run_scenario
from oceantwin_core.vehicles import load_vehicle

# Motors of the frame vectored with six degrees of freedom of ArduSub: roll, pitch, yaw, throttle (up), forward, lateral
FRAME = np.array([[0, 0, 1, 0, -1, 1], [0, 0, -1, 0, -1, -1], [0, 0, -1, 0, 1, 1], [0, 0, 1, 0, 1, -1],
                  [1, -1, 0, -1, 0, 0], [-1, -1, 0, -1, 0, 0], [1, 1, 0, -1, 0, 0], [-1, 1, 0, -1, 0, 0]])


class Pilot(threading.Thread):
    """Sends pulses like ArduPilot and steers with the answers."""

    def __init__(self, port, steer, rate=200):
        super().__init__(daemon=True)
        self.port, self.steer, self.rate, self.seen, self.stop = port, steer, rate, [], False

    def run(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.3)
        frame, pwm = 0, [1500] * 16
        while not self.stop:
            s.sendto(struct.pack('<HHI16H', 18458, self.rate, frame, *pwm), ('127.0.0.1', self.port))
            if frame == 7:  # a message that arrives twice must not move the time
                s.sendto(struct.pack('<HHI16H', 18458, self.rate, frame, *pwm), ('127.0.0.1', self.port))
            try:
                text = s.recv(65000).decode()
            except (socket.timeout, ConnectionResetError):
                continue
            if frame == 7:
                s.recv(65000)
            assert text[0] == text[-1] == '\n' and text.count('\n') == 2 and ' ' not in text
            m = json.loads(text)
            self.seen.append(m)
            pwm, frame = self.steer(m), frame + 1
        s.close()


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def scenario(model, port, **more):
    return {'name': 'link', 'duration': 30, 'ocean': {'seabed_depth': 40, 'wind': {'speed': 4, 'direction_from': 90}},
            'vehicles': [{'name': 'v', 'model': model, 'controller': {'code': 'oceantwin_core.ardupilot:ArduPilot', 'port': port, 'wait': 10}, **more}]}


def drive(model, steer, duration=30, rate=200, **more):
    port = free_port()
    pilot = Pilot(port, steer, rate)
    pilot.start()
    result = run_scenario({**scenario(model, port, **more), 'duration': duration})
    pilot.stop = True
    pilot.join()
    return result.vehicles['v'], pilot.seen


def test_pulses():
    assert share([1100, 1500, 1900, 1000, 2000, 1700, 1300, 0]) == pytest.approx([-1, 0, 1, -1, 1, 0.5, -0.5, 0])


def test_boat_keeps_a_heading_with_pulses():
    def steer(m):
        e = (1.0 - m['attitude'][2] + np.pi) % (2 * np.pi) - np.pi
        turn = np.clip(400 * e - 300 * m['imu']['gyro'][2], -200, 200)
        return [int(1650 + turn), 1500, int(1650 - turn)] + [1500] * 13

    v, seen = drive('otter', steer)
    assert v['euler'][-1, 2] == pytest.approx(1.0, abs=0.03) and v['nu'][-1, 0] > 0.3
    t = np.array([m['timestamp'] for m in seen])
    assert np.allclose(np.diff(t), 0.005)  # 200 steps per second for ArduPilot, 50 for OceanTwin
    # The messages agree with each other: position and velocity are the integrals of what the inertial sensor shows
    speed, place = (np.array([m[k] for m in seen]) for k in ('velocity', 'position'))
    assert np.abs(np.diff(place, axis=0) / 0.005 - 0.5 * (speed[1:] + speed[:-1])).max() < 0.02
    force = np.array([m['imu']['accel_body'] for m in seen])
    down = np.array([_down(m['attitude']) for m in seen])
    assert np.abs(np.einsum('ij,ij->i', force, down)[50:] + 9.81).max() < 2.5  # weight, and heave in the waves
    assert 0.0 <= seen[-1]['windvane']['direction'] < 2 * np.pi and seen[-1]['rng_1'] == pytest.approx(40.0, abs=1.0)


def _down(a):
    r, p, _ = a
    return [-np.sin(p), np.cos(p) * np.sin(r), np.cos(p) * np.cos(r)]


@pytest.mark.parametrize('model', ['survey_boat', 'container_ship', 'artemis'])
def test_pulse_above_the_middle_turns_to_starboard(model):
    v, _ = drive(model, lambda m: [1560, 1500, 1800] + [1500] * 13, 20, 50)
    turned = np.unwrap(v['euler'][:, 2])
    assert turned[-1] > turned[0] + 0.01 and v['nu'][-1, 0] > 0.3


@pytest.mark.parametrize('model', ['bluerov2_heavy', 'bluerov2_heavy_benzon'])
def test_thrusters_of_the_rov_push_like_the_frame_of_ardusub(model):
    vehicle = load_vehicle(model)
    link = ArduPilot(vehicle, port=0)
    for i in range(8):
        pwm = np.full(16, 1500.0)
        pwm[i] = 1700.0
        force = link.command(pwm)
        assert np.count_nonzero(np.abs(force) > 1e-9) == 1
        x, y, z, k, m, n = vehicle.K @ (vehicle.polarity * 0 + force)
        wrench = np.array([k, m, n, -z, x, y])
        used = FRAME[i] != 0
        assert np.all(np.sign(wrench[used]) == FRAME[i][used]), (i, wrench)
    link.close()


def test_rov_dives():
    # Throttle down: motors 5 to 8 above the middle
    v, seen = drive('bluerov2_heavy', lambda m: [1500] * 4 + [1600] * 4 + [1500] * 8, 6, 400, start=[0, 0, 3])
    assert v['position'][-1, 2] > 4.0 and np.allclose(np.diff([m['timestamp'] for m in seen]), 0.0025)


def test_clear_errors():
    with pytest.raises(ValueError, match='no connection to ArduPilot'):
        ArduPilot(load_vehicle('remus100'), port=0)
    with pytest.raises(TimeoutError, match='no message from ArduPilot'):
        run_scenario({**scenario('otter', free_port()), 'vehicles': [{'name': 'v', 'model': 'otter', 'controller': {
            'code': 'oceantwin_core.ardupilot:ArduPilot', 'port': free_port(), 'wait': 0.2}}]})
    program, frame, rows = parameters(load_vehicle('otter'))
    assert program == 'ardurover' and ('SERVO1_FUNCTION', 73) in rows and ('SERVO3_FUNCTION', 74) in rows
    program, frame, rows = parameters(load_vehicle('bluerov2_heavy'))
    assert program == 'ardusub' and ('SERVO8_FUNCTION', 40) in rows and ('SIM_BARO_RND', 0.01) in rows
