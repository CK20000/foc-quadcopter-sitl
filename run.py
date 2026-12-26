"""Run Betaflight SITL, the Harmonic solver and the Jazzy dashboard."""
import argparse
import csv
import contextlib
import math
import os
from pathlib import Path
import signal
import shutil
from statistics import mean
import subprocess
import sys
import time

from tests.bench import ROOT, betaflight
from approval import BUILD, require_check

COURSE_SECONDS = 46.45


def cpu_sets():
    groups = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        topo = Path(f'/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list')
        key = topo.read_text().strip() if topo.exists() else str(cpu)
        groups.setdefault(key, []).append(cpu)
    sizes = list(groups.values())
    if len(sizes) < 4:
        print('Warning: fewer than four physical cores available; no exclusive view set.')
        cpus = sorted(os.sched_getaffinity(0))
        return [cpus[0]], [cpus[1 % len(cpus)]], cpus[2 % len(cpus)], cpus
    # Keep solver and BF off each other's SMT siblings. Reserve the remaining
    # physical cores for user interface, discovery and visualization.
    return [sizes[1][0]], sizes[2], sizes[3][0], sum([sizes[0]] + sizes[4:], [])


@contextlib.contextmanager
def process(args, folder, env, log, cpus, nice=0, show=False):
    cmd = ['taskset', '-c', ','.join(map(str, cpus)), 'nice', '-n', str(nice), *map(str,args)]
    with (folder/log).open('w') as stream:
        p = subprocess.Popen(cmd, cwd=folder, env=env, start_new_session=True,
                             stdout=None if show else stream, stderr=stream)
        try:
            yield p
        finally:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(5.)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    try:
                        p.wait(2.)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, signal.SIGKILL)
                        p.wait()


def summary(folder):
    with (folder/'flight.csv').open() as f:
        rows = [{k: float(v) for k, v in line.items()} for line in csv.DictReader(f)]
    if not rows:
        raise RuntimeError('No frames. Check the solver and ROS logs.')
    end = rows[-1]
    print(f"Run {folder}  {end['seconds']:.2f} simulated s, {len(rows)} snapshots, "
          f"Z range {min(r['z'] for r in rows):.3f} .. {max(r['z'] for r in rows):.3f} m")
    windows = list({(int(r['tick']) - 1)//8000:r for r in rows if r['rtf'] > 0}.values())
    if windows:
        def avg(field):
            return mean(r[field] for r in windows)
        print(f"Mean step {avg('period_us'):.2f} us, active {avg('work_us'):.2f} us, "
              f"4x6 FOC+plants {avg('foc_us'):.2f} us, RTF {125/avg('period_us'):.4f}; "
              f"max work {max(r['max_work_us'] for r in rows):.1f} us, "
              f"{sum(r['overruns'] for r in windows):.0f}/{8000*len(windows)} over budget")
    print(f"BF {end['rx_hz']:.0f} packets/s, lost FDM sends {end['lost_imu']:.0f}, "
          f"RC max gap {end['rc_gap_us']/1000:.2f} ms, fault mask {int(end['fault_ever']):#x}, "
          f"lost logs {end['missed_logs']:.0f}")
    return rows


def start_view(stack, folder, cpus, visible):
    scene = folder/'view.sdf'
    shutil.copyfile(BUILD/'view.sdf', scene)
    args = ['gz', 'sim', '-r', '-v', '3']
    if not visible:
        args.append('-s')
    env = dict(os.environ, GZ_PARTITION='foc3d_view', QT_QPA_PLATFORM='xcb',
               QSG_RENDER_LOOP='basic', LP_NUM_THREADS='1', OMP_NUM_THREADS='1')
    # In WSL without accelerated GL, unrestricted llvmpipe can occupy every
    # available core. Bound the whole rendering session to one spare CPU.
    return stack.enter_context(process([*args, scene], folder, env, 'view.log', [cpus[-1]], 15))


def run(args):
    folder = ROOT / 'runs' / time.strftime('%Y%m%d-%H%M%S')
    folder.mkdir(parents=True, exist_ok=False)
    solver, bf, rc, side = cpu_sets()
    source = args.rc
    print(f'{folder}: solver CPU {solver}, BF {bf}, RC {rc}, viewer CPU {side[-1]}. RC: {source}', flush=True)
    scene = folder/'field.sdf'
    shutil.copyfile(BUILD/('gusts.sdf' if args.wind else 'calm.sdf'), scene)
    env = dict(os.environ, FOC_WORLD=str(scene), FOC_RUN='flight', FOC_RC_CPU=str(rc),
               RC_SOURCE=source, RC_DEVICE=args.device, GZ_PARTITION='foc3d_solver')
    # The checks pass --seconds and keep the short reference script.
    seconds = args.seconds
    if source == 'script' and not seconds:
        # FOC_SCRIPT=long bash lab demo flies the hover instead of the course.
        # The timed course cannot correct for gusts, so --wind keeps the short script.
        script = 'short' if args.wind else env.get('FOC_SCRIPT', 'course')
        env['FOC_SCRIPT'] = script
        seconds = {'short': 17.25, 'long': 42.25}.get(script, COURSE_SECONDS)
    cmd = ['gz', 'sim', '-s', '-r', '-v', '2']
    if seconds:
        cmd += ['--iterations', str(round(seconds*1000))]
    cmd.append(scene)
    with contextlib.ExitStack() as stack:
        view = None
        if args.gui or args.relay:
            view = start_view(stack, folder, side, args.gui)
        dashboard = stack.enter_context(process([sys.executable, ROOT/'dashboard.py'],
                                      folder, env, 'ros.log', side[:-1] or side, 4, not args.quiet))
        wait = time.monotonic() + 15
        while not (folder/'ros.ready').exists():
            if dashboard.poll() is not None or time.monotonic() > wait:
                raise RuntimeError(f'Jazzy dashboard failed; see {folder}/ros.log')
            time.sleep(.05)
        controller = stack.enter_context(betaflight(folder, bf))
        server = stack.enter_context(process(cmd, folder, env, 'solver.log', solver))
        try:
            while server.poll() is None:
                if view is not None and view.poll() is not None:
                    print(f'Viewer closed. Solver still running; see {folder}/view.log', file=sys.stderr)
                    view = None
                if controller.poll() is not None:
                    raise RuntimeError(f'Betaflight exited; see {folder}/bf.log')
                if dashboard.poll() is not None:
                    print('Dashboard exited; solver continuing independently.', file=sys.stderr)
                    dashboard = server
                time.sleep(.08)
            if server.returncode:
                raise RuntimeError(f'Gazebo exited with status {server.returncode}; see {folder}/solver.log')
            time.sleep(.15)
        except KeyboardInterrupt:
            pass
    summary(folder)
    return folder


def radio_devices(show=False):
    devices = []
    for info in sorted(Path('/sys/class/input').glob('event*/device/name')):
        name = info.read_text(errors='replace').strip()
        node = Path('/dev/input') / info.parents[1].name
        if show:
            print(node, name, 'readable' if os.access(node,os.R_OK) else 'not readable')
        if any(word in name.lower() for word in ('radiomaster', 'edgetx', 'opentx', 'pocket')):
            if os.access(node, os.R_OK):
                devices.append(node)
    if show and not devices:
        print('No readable RadioMaster detected. Check USB attachment and evdev permissions.')
    return devices


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rc', choices=['pocket', 'hold', 'script'],
                        default=os.getenv('RC_SOURCE', 'hold'))
    parser.add_argument('--device', default=os.getenv('RC_DEVICE', 'auto'))
    parser.add_argument('--wind', action='store_true')
    parser.add_argument('--quiet', action='store_true')
    display = parser.add_mutually_exclusive_group()
    display.add_argument('--gui', action='store_true', help='Open the separate Gazebo viewer')
    display.add_argument('--relay', action='store_true', help='Run the viewer server without GUI')
    parser.add_argument('--seconds', type=float, default=None)
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds < .25):
        parser.error('--seconds must be finite and at least 0.25')
    require_check()
    if args.rc == 'pocket' and args.device == 'auto':
        matches = radio_devices()
        if len(matches) != 1:
            parser.error('Need exactly one readable radio. Use bash lab radio, then pass --device.')
        args.device = str(matches[0])
    if args.rc == 'pocket' and not os.access(args.device, os.R_OK):
        parser.error('Attach the RadioMaster USB joystick to WSL; set --device to a readable evdev node.')
    try:
        run(args)
    except KeyboardInterrupt:
        print('Stopped before telemetry started.')
    except RuntimeError as error:
        raise SystemExit(str(error)) from None


if __name__ == '__main__':
    main()
