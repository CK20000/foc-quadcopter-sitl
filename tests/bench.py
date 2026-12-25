"""Exercise the Betaflight SITL over UDP, without any link to hardware."""
import contextlib
import math
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
HOST = '127.0.0.1'
BF = ROOT / 'sitl/bin/betaflight_2026.6.0-alpha_SITL'


def guard_ports():
    for port in (9002, 9003, 9004, 5761):
        kind = socket.SOCK_STREAM if port == 5761 else socket.SOCK_DGRAM
        with socket.socket(socket.AF_INET, kind) as s:
            if kind == socket.SOCK_STREAM:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind((HOST, port))
                if kind == socket.SOCK_STREAM:
                    s.listen(1)
            except OSError as error:
                raise RuntimeError(f'Port {port} busy. Stop the other SITL first.') from error


@contextlib.contextmanager
def betaflight(work, cpus=None):
    guard_ports()
    work.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(ROOT / 'eeprom.bin', work / 'eeprom.bin')
    with (work / 'bf.log').open('w') as log:
        prefix = ['taskset', '-c', ','.join(map(str, cpus))] if cpus else []
        child = subprocess.Popen(prefix + ['stdbuf', '-oL', str(BF)], cwd=work,
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            due = time.monotonic() + 5.0
            while 'bind port 5761' not in (work / 'bf.log').read_text(errors='ignore'):
                if child.poll() is not None or time.monotonic() > due:
                    raise RuntimeError(f'Betaflight did not start: see {work}/bf.log')
                time.sleep(0.03)
            yield child
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(1.5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


class Bench:
    def __init__(self, udp, uart):
        self.udp = udp
        self.uart = uart
        self.udp.bind((HOST, 9002))
        self.udp.setblocking(False)
        self.uart.setblocking(False)
        self.t0 = time.monotonic()
        self.next_rc = 0
        self.rc = [1500, 1500, 1000, 1500, 1000, 1000] + [1000] * 10
        self.gyro = (0., 0., 0.)
        self.acc = (0., 0., -9.80665)
        self.q = (1., 0., 0., 0.)
        self.pos = self.vel = (0., 0., 0.)

    def pump(self, duration, cmd=None):
        data = bytearray()
        pwm = []
        if cmd is not None:
            self.uart.sendall(b'$M<\0' + bytes([cmd, cmd]))
        until = time.monotonic() + duration
        while time.monotonic() < until:
            t = time.monotonic() - self.t0
            if t >= self.next_rc:
                self.udp.sendto(struct.pack('<d16H', t, *self.rc), (HOST, 9004))
                self.next_rc = t + 0.004
            self.udp.sendto(struct.pack('<18d', t, *self.gyro, *self.acc, *self.q,
                                       *self.vel, *self.pos, 101325.), (HOST, 9003))
            try:
                while True:
                    pwm.append(struct.unpack('<4f', self.udp.recv(1000)))
            except BlockingIOError:
                pass
            if cmd is not None:
                try:
                    data.extend(self.uart.recv(1000))
                except BlockingIOError:
                    pass
                k = data.find(b'$M>')
                if k >= 0 and len(data) >= k + 6 + data[k+3] and data[k+4] == cmd:
                    size = data[k+3]
                    checksum = 0
                    for v in data[k+3:k+size+6]:
                        checksum ^= v
                    if checksum != 0:
                        raise RuntimeError('Bad MSP checksum')
                    return data[k+5:k+5+size]
            time.sleep(0.0004)
        if cmd is not None:
            raise RuntimeError(f'No MSP reply on {cmd}: {data!r}')
        if not pwm:
            raise RuntimeError('No UDP motor output from Betaflight')
        return [round(sum(values) / len(pwm), 6) for values in zip(*pwm)]

    def msp(self, cmd, fmt):
        return struct.unpack_from('<' + fmt, self.pump(0.8, cmd))


MIX = [(-1, -1, 1, 1), (1, -1, 1, -1), (1, -1, -1, 1)]


def check(value, label):
    if not value:
        raise RuntimeError('FAIL: ' + label)


def verify_betaflight(work):
    # This is a closed bench: the test socket is the only 9002 receiver and
    # discards all motor packets. It never connects to the flight server.
    data = (work / 'packets.bin').read_bytes()
    probes = list(struct.iter_unpack('<18d', data))
    check(len(probes) == 6, 'signed sensor fixture count')
    with (betaflight(work) as child,
          socket.socket(type=socket.SOCK_DGRAM) as udp,
          socket.create_connection((HOST, 5761), 1.0) as uart):
        b = Bench(udp, uart)
        check(max(b.pump(1.6)) == 0, 'SITL boot must be disarmed')
        check(b.msp(108, '3h') == (0, 0, 90), 'east heading')
        check(b.msp(102, '6h') == (0, 0, 256, 0, 0, 0), 'rest accel and gyro')
        for index, packet in enumerate(probes):
            axis = index // 2
            sign = 1 - 2 * (index % 2)
            b.gyro = packet[1:4]
            b.acc = packet[4:7]
            b.q = packet[7:11]
            b.vel = packet[11:14]
            b.pos = packet[14:17]
            b.pump(0.35)  # allow the BF accelerometer filter to settle
            att = b.msp(108, '3h')
            raw = b.msp(102, '6h')
            target = [0, 0, 90]
            target[axis] += sign * (80, 80, -8)[axis]
            check(max(abs(x - y) for x, y in zip(att, target)) <= 1,
                  f'axis {axis} Euler readback {att} vs {target}')
            for i in range(3):
                s = sign if i == axis else 0
                check(abs(raw[i] - s * 256) <= 2 and abs(raw[i+3] - s * 469) <= 2,
                      f'axis {axis} sensor signs {raw}')
                check(b.vel[i] == 3 * s, 'ENU velocity order')
                scale = 1 if i == 2 else -180 / math.pi / 6378137
                check(abs(b.pos[i] - 10 * s * scale) < 1e-9, 'lon,lat,up fields')
        b.gyro = b.vel = b.pos = (0., 0., 0.)
        b.acc = (0., 0., -9.80665)
        b.q = (1., 0., 0., 0.)
        b.pump(3.5)
        b.rc[4] = 1800
        b.pump(0.5)
        b.rc[2] = 1300
        level = b.pump(0.25)
        check(min(level) > .07, f'bench mixer did not arm: {level}; see {work}/bf.log')
        responses = []
        for axis in range(3):
            moments = []
            for side in range(2):
                b.gyro = probes[axis*2 + side][1:4]
                pwm = b.pump(0.060)
                moments.append(sum(x * y for x, y in zip(MIX[axis], pwm)))
            responses.append(round(moments[0] - moments[1], 4))
            b.gyro = (0., 0., 0.)
            b.pump(0.08)
        check(max(responses) < -0.04, f'positive gyro feedback: {responses}')
        b.rc[5] = 1800  # AUX2: ANGLE, on this EEPROM
        b.pump(0.15)
        check(b.msp(101, '3HIB')[3] & 2, 'ANGLE inactive')
        for axis in range(2):
            moments = []
            for side in range(2):
                b.q = probes[axis*2 + side][7:11]
                pwm = b.pump(0.08)
                moments.append(sum(x * y for x, y in zip(MIX[axis], pwm)))
            check(moments[0] - moments[1] < -0.04, f'ANGLE axis {axis}: {moments}')
            b.q = (1., 0., 0., 0.)
            b.pump(0.1)
        b.rc[4] = b.rc[2] = 1000
        b.pump(0.2)
        check(max(b.pump(0.1)) == 0, 'bench disarm')
        check(child.poll() is None, 'BF exited during bench test')
        print('PASS signed XYZ incl. IMU and attitude via MSP; rate feedback', responses,
              'ANGLE roll/pitch and disarm')
