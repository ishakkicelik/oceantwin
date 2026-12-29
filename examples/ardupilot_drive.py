"""Try the connection to ArduPilot without a ground station: arm and drive a boat to three points, or dive with an ROV.

    python ardupilot_drive.py boat      # with examples/ardupilot_boat.yaml and ardurover
    python ardupilot_drive.py rov       # with examples/ardupilot_rov.yaml and ardusub

It needs no other package. The few MAVLink messages here follow the public definitions in common.xml. For real work use QGroundControl,
MAVProxy or pymavlink, they connect to the same port.
"""
import argparse
import socket
import struct
import time
from math import cos, degrees, hypot, radians

# Number: (last byte of the checksum, fields in their order on the wire)
MESSAGES = {'heartbeat': (0, 50, '<IBBBBB'), 'attitude': (30, 39, '<Iffffff'), 'position': (33, 104, '<IiiiihhhH'), 'pressure': (29, 115, '<Iffh'),
            'streams': (66, 148, '<HBBBB'), 'sticks': (69, 243, '<hhhhHB'), 'command': (76, 152, '<7fHBBB'), 'answer': (77, 143, '<HB'),
            'target': (86, 5, '<Iii9fHBBB'), 'text': (253, 83, '<B50s')}
NAMES = {number: (name, extra, struct.Struct(fields)) for name, (number, extra, fields) in MESSAGES.items()}
MODES = {'boat': {'hold': 4, 'guided': 15}, 'rov': {'hold depth': 2, 'manual': 19}}
METER = 111319.49  # of latitude, in 1/degree


def checksum(data):
    c = 0xFFFF
    for b in data:
        x = (b ^ c) & 0xFF
        x = (x ^ (x << 4)) & 0xFF
        c = ((c >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4)) & 0xFFFF
    return c


class Link:
    """The connection. seen has the last message of every kind, time is the one of ArduPilot in s."""

    def __init__(self, kind, address, wait=120.0):
        self.kind, self.seen, self.count, self.beat, self.buffer = kind, {}, 0, 0.0, b''
        self.sticks, self.moved = None, 0.0
        end = time.monotonic() + wait
        while True:
            try:
                self.socket = socket.create_connection(address, 2.0)
                break
            except OSError:
                if time.monotonic() > end:
                    raise SystemExit(f'no ArduPilot at {address[0]}:{address[1]}') from None
                time.sleep(0.3)
        self.socket.settimeout(0.05)

    @property
    def time(self):
        return self.seen['attitude'][0] / 1e3 if 'attitude' in self.seen else 0.0

    def send(self, name, *values):
        number, extra, fields = MESSAGES[name]
        body = struct.pack(fields, *values)
        head = struct.pack('<BBBBBBHB', len(body), 0, 0, self.count & 255, 255, 190, number & 0xFFFF, number >> 16)
        self.count += 1
        self.socket.sendall(b'\xfd' + head + body + struct.pack('<H', checksum(head + body + bytes([extra]))))

    def listen(self):
        """Read what has arrived. Tell ArduPilot twice per second that we are still here, and where the sticks are."""
        if time.monotonic() - self.beat > 0.5:
            self.beat = time.monotonic()
            self.send('heartbeat', 0, 6, 8, 0, 4, 3)
        if self.sticks and time.monotonic() - self.moved > 0.05:
            self.moved = time.monotonic()
            self.send('sticks', *self.sticks, 0, 1)
        try:
            data = self.socket.recv(65536)
        except (socket.timeout, TimeoutError):
            return
        if not data:
            raise SystemExit('ArduPilot has closed the connection')
        b = self.buffer + data
        while len(b) >= 12:
            if b[0] not in (0xFD, 0xFE):  # version 2 or 1
                b = b[1:]
                continue
            two = b[0] == 0xFD
            start = 10 if two else 6
            end = start + b[1]
            size = end + 2 + (13 if two and b[2] & 1 else 0)
            if len(b) < size:
                break
            number = int.from_bytes(b[7:10], 'little') if two else b[5]
            if number in NAMES:
                name, extra, fields = NAMES[number]
                if checksum(b[1:end] + bytes([extra])) != int.from_bytes(b[end:end + 2], 'little'):
                    b = b[1:]
                    continue
                self.seen[name] = fields.unpack(b[start:end][:fields.size].ljust(fields.size, b'\0'))
                if name == 'text':
                    self.say('ArduPilot: ' + self.seen[name][1].split(b'\0')[0].decode(errors='replace'))
            b = b[size:]
        self.buffer = b

    def wait(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            self.listen()
        return until()

    def say(self, text):
        print(f'{self.time:7.1f}  {text}', flush=True)

    def command(self, number, *values):
        self.send('command', *(list(values) + [0.0] * (7 - len(values))), number, 1, 1, 0)

    def mode(self, name, wait=300.0):
        """ArduPilot refuses some modes until its navigation filter is ready, so ask again."""
        number, end = MODES[self.kind][name], time.monotonic() + wait
        while self.seen.get('heartbeat', [None])[0] != number:
            if time.monotonic() > end:
                raise SystemExit(f'ArduPilot did not change to {name}')
            self.command(176, 1.0, float(number))
            self.wait(2.0, lambda: self.seen['heartbeat'][0] == number)
        self.say('mode: ' + name)

    def armed(self):
        return bool(self.seen.get('heartbeat', [0] * 6)[3] & 128)

    def arm(self, wait=600.0):
        """ArduPilot arms when its navigation filter is ready. This takes about a minute of simulated time."""
        end = time.monotonic() + wait
        while not self.armed():
            if time.monotonic() > end:
                raise SystemExit('ArduPilot did not arm')
            self.command(400, 1.0)
            self.wait(3.0, self.armed)
        self.say('armed')


def drive_boat(link):
    link.wait(300.0, lambda: link.seen.get('position', [0, 0])[1] != 0)
    link.mode('guided')
    link.arm()
    _, lat, lon, *_ = link.seen['position']
    home, wide = (lat / 1e7, lon / 1e7), METER * cos(radians(lat / 1e7))
    for north, east in ((60, 0), (60, 50), (0, 50)):
        place = home[0] + north / METER, home[1] + east / wide

        def left():
            return hypot((link.seen['position'][1] / 1e7 - place[0]) * METER, (link.seen['position'][2] / 1e7 - place[1]) * wide)
        start = link.time
        while left() > 3.0 and link.time - start < 200.0:
            # 6: height relative to home, the mask leaves only the position
            link.send('target', 0, int(place[0] * 1e7), int(place[1] * 1e7), *[0.0] * 9, 0b110111111000, 1, 1, 6)
            link.wait(1.0, lambda: left() < 3.0)
        link.say(f'{north} m north, {east} m east: {left():.1f} m left after {link.time - start:.0f} s')
    link.mode('hold')


def drive_rov(link):
    # ArduSub switches the motors off when it does not hear from the sticks, so they are sent from the beginning.
    # In this message 500 is the middle for up and down.
    middle = 0, 0, 500, 0
    link.sticks = middle
    link.mode('hold depth')
    link.arm()

    def sticks(seconds, what, ahead=0, starboard=0, up=0, turn=0):
        """Sticks from -1000 to 1000."""
        end = link.time + seconds
        link.sticks = ahead, starboard, 500 + up // 2, turn
        while link.time < end:
            link.wait(0.05)
        if not link.armed():
            raise SystemExit('ArduSub has switched the motors off')
        depth = (link.seen['pressure'][1] - surface) / 100.5 if 'pressure' in link.seen else float('nan')  # hPa per m of sea water
        link.say(f'{what}: depth {depth:.2f} m, heading {degrees(link.seen["attitude"][3]) % 360:.0f} deg')
    ready = link.time + 10.0  # after arming, ArduSub changes to its better navigation filter
    while link.time < ready:
        link.wait(0.05)
    surface = link.seen['pressure'][1] if 'pressure' in link.seen else 0.0
    sticks(8, 'down for 8 s', up=-1000)
    sticks(8, 'no stick for 8 s')
    sticks(8, 'ahead for 8 s', ahead=500)
    sticks(5, 'turn to starboard for 5 s', turn=300)
    sticks(10, 'no stick for 10 s')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('vehicle', choices=('boat', 'rov'))
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=5760)
    a = p.parse_args()
    link = Link(a.vehicle, (a.host, a.port))
    link.wait(60.0, lambda: 'heartbeat' in link.seen)
    link.send('streams', 10, 1, 1, 0, 1)
    {'boat': drive_boat, 'rov': drive_rov}[a.vehicle](link)
