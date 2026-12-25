"""Play the recorded, time-stamped flight in the read-only Gazebo viewer."""
import argparse
import contextlib
import csv
import math
from pathlib import Path
import socket
import sys
import tempfile
import time

from run import ROOT, cpu_sets, start_view
from stream import NAMES, TAG, WIRE, display


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path, nargs='?')
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--quiet', action='store_true')
    parser.add_argument('--relay', action='store_true', help='no GUI; publish pose stream only')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not .05 <= args.speed <= 4.:
        parser.error('speed must be between 0.05 and 4')
    previous = sorted((ROOT/'runs').glob('*/flight.csv'))
    record = args.recording or (previous[-1] if previous else None)
    if not record or not record.is_file():
        parser.error('No recording found. Run a flight first.')
    log = Path(tempfile.mkdtemp(prefix='replay_', dir=ROOT/'.runtime'))
    print(f'Gazebo playback only: {record} at {args.speed:g}x. No Betaflight, RC, or physics.')
    with (contextlib.ExitStack() as stack, record.open() as f,
          socket.socket(type=socket.SOCK_DGRAM) as sock):
        # Do not replay while live instruments own the telemetry channel.
        sock.bind(('127.0.0.1', 9100))
        player = start_view(stack, log, cpu_sets()[-1], not args.relay)
        now = time.monotonic()
        start = now + (3. if args.relay else 6.)
        refresh = now
        terminal = sys.stdout.isatty() and not args.quiet
        first = None
        if terminal:
            print('\x1b[2J', end='')
        try:
            for row in csv.DictReader(f):
                data = {k:float(v) for k,v in row.items()}
                tick = int(data['tick'])
                if first is None:
                    first = tick
                due = start + (tick-first)/(8000*args.speed)
                while time.monotonic() < due:
                    if player.poll() is not None:
                        return
                    time.sleep(max(0., min(.05, due-time.monotonic())))
                packet = WIRE.pack(TAG, tick, *(data[key] for key in NAMES))
                sock.sendto(packet, ('127.0.0.1', 9101))
                if terminal and time.monotonic() >= refresh:
                    display(data, 0, replay=True)
                    refresh = time.monotonic() + .1
            time.sleep(1.)
        except KeyboardInterrupt:
            pass
        finally:
            if terminal:
                print()


if __name__ == '__main__':
    main()
