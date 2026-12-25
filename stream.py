"""Read-only data plane. The simulation cannot block on either receiver."""
import csv
import math
from pathlib import Path
import socket
import struct

FIELDS = ('x y z qw qx qy qz vx vy vz wx wy wz ax ay az wind_x wind_y wind_z pack '
          'work_us foc_us period_us p99_work_us max_work_us max_period_us overruns rtf '
          'rc_gap_us connected throttle arm mode rx_hz stale lost_imu missed_logs '
          'fault_mask fault_ever send_errors').split()
MOTOR = ('command rpm u v w rms_u rms_v rms_w mag bus state thrust torque '
         'load resisted spin visual_angle peak_phase').split()
NAMES = FIELDS + [f'm{i}_{key}' for i in range(4) for key in MOTOR]
WIRE = struct.Struct('<QQ' + str(len(NAMES)) + 'd')
TAG = 0x464f4353494d3301
STATES = ('OFF', 'ALIGN', 'BLEND', 'FOC', 'KICK', 'FAULT')
POSITIONS = ('RR', 'FR', 'RL', 'FL')


def decode(data):
    if len(data) != WIRE.size:
        return None
    tag, tick, *values = WIRE.unpack(data)
    if tag != TAG or not all(map(math.isfinite, values)):
        return None
    return {'tick': tick, 'seconds': tick/8000., **dict(zip(NAMES, values))}


class Stream:
    def __init__(self, folder):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 9100))
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
        self.sock.settimeout(.16)
        self.out = (Path(folder) / 'flight.csv').open('w', newline='')
        self.writer = csv.DictWriter(self.out, fieldnames=['tick','seconds', *NAMES])
        self.writer.writeheader()
        self.gaps = 0
        self.last = 0

    def read(self):
        try:
            packet = self.sock.recv(4096)
        except (TimeoutError, InterruptedError):
            return None
        row = decode(packet)
        if row is None or row['tick'] <= self.last:
            return None
        self.gaps += max(0, int((row['tick'] - self.last)/125)-1)
        self.last = row['tick']
        self.writer.writerow(row)
        if self.last % 8000 == 0:
            self.out.flush()
        return row

    def close(self):
        self.sock.close()
        self.out.close()


def motor(row, index):
    return {k: row[f'm{index}_{k}'] for k in MOTOR}


def display(row, dropped, replay=False):
    s = row
    warn = ['PLAYBACK'] if replay else []
    if int(s['fault_ever']):
        warn.append('FAULT captured: ' + ','.join(f'M{i}' for i in range(4)
                                                 if int(s['fault_ever']) & (1 << i)))
    if not s['connected']:
        warn.append('RADIO LOST')
    if s['stale']:
        warn.append('NO BF OUTPUT')
    if s['missed_logs']:
        warn.append('BLACK BOX WRITE FAILURE')
    if s['rtf'] and s['rtf'] < .97:
        warn.append('BELOW REAL TIME')
    lines = [f"FOC  /  FLIGHT LAB    {s['seconds']:8.3f} s   Height {s['z']:7.2f} m   "
             f"Pack {s['pack']:5.2f} V   RC {s['throttle']:4.0f}   AUX1 {s['arm']:4.0f}",
             '              rpm   cmd      U       V       W  [A]    bus V   FOC     peak load Nm',
             '  ' + '─' * 81]
    for i in range(4):
        m = motor(row, i)
        label = STATES[int(m['state'])]
        lines.append(f"  M{i} {POSITIONS[i]}  {m['rpm']:7.0f}  {m['command']:5.3f}  "
                     f"{m['u']:6.2f}  {m['v']:6.2f}  {m['w']:6.2f}       {m['bus']:5.2f}   "
                     f"{label:6s}  {m['load']:10.5f}")
    lines += ['  ' + '─' * 81,
              f"  Wall step {s['period_us']:6.1f} us    Work {s['work_us']:5.1f} us    "
              f"FOC x4 {s['foc_us']:5.1f} us    RTF {s['rtf']:5.3f}    BF {s['rx_hz']:.0f} Hz",
              f"  Work p99 {s['p99_work_us']:4.0f} us    >125 us {s['overruns']:.0f}/8000    "
              f"Max RC gap {s['rc_gap_us']/1000:.2f} ms   Lost snapshots {dropped}",
              f"  Wind ENU {s['wind_x']:+5.2f} {s['wind_y']:+5.2f} {s['wind_z']:+5.2f} m/s   "
              + (' | '.join(warn) if warn else 'Recording')]
    print('\x1b[H' + '\x1b[K\n'.join(lines) + '\x1b[K\x1b[J', end='', flush=True)
