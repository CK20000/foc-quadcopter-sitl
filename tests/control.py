"""Matched AETR stimulus, actual Betaflight controller, independent ROS listener."""
from argparse import Namespace
import csv
import json
import math
import os
from pathlib import Path
from statistics import mean
import subprocess
import sys
from tests.bench import ROOT, check, betaflight
from run import cpu_sets, run


def table(path):
    with path.open() as stream:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def stock(work):
    solver, bf, rc, _ = cpu_sets()
    print('Betaflight + original body and stock FOC motors ...')
    with betaflight(work, bf):
        args = ['taskset', '-c', str(solver[0]), ROOT/'build/reference_flight', work/'stock.csv']
        env = dict(os.environ, RC_SOURCE='script', FOC_RC_CPU=str(rc))
        subprocess.run(args, cwd=ROOT/'build/legacy', check=True, env=env, timeout=45)
    return table(work/'stock.csv')


def native(gui):
    args = Namespace(rc='script', wind=False, gui=gui, relay=False, seconds=17.25,
                     device='auto', quiet=True)
    folder = run(args)
    rows = table(folder/'flight.csv')
    check(len(rows) >= 1080 and rows[-1]['tick'] >= 137750, 'missing flight telemetry')
    check(not any(r['stale'] for r in rows if 7. < r['seconds'] < 16.), 'stale motor link')
    check(not any(r['missed_logs'] or r['lost_imu'] for r in rows), 'lost log or FDM send')
    check(abs(rows[120]['az']-9.80665) < .05, 'rest specific force')
    check(max(r['z'] for r in rows) > .15, 'no takeoff')
    check(abs(rows[-1]['z'] - .048) < .005, 'flight did not land')
    for i, direction in enumerate((-1,1,1,-1)):
        check(max(r[f'm{i}_spin']*direction for r in rows) > 450., 'spin direction')
        check(rows[-1][f'm{i}_state'] == 0 and rows[-1][f'm{i}_command'] == 0, 'disarm')
    if gui:
        log = (folder/'view.log').read_text(errors='ignore')
        check(log.count('Viewer frame') >= 8, 'no relay data')
        check('Loading plugin [' in log and 'CameraTracking' in log and 'gz-rendering' in log,
              'Gazebo GUI did not load')
    return rows, str(folder.relative_to(ROOT))


def measurements(rows):
    segment = [r for r in rows if 11.0 <= r['seconds'] < 14.0]
    check(len(segment) >= 185, 'missing comparison samples')
    check(all(r['throttle'] == 1484 for r in segment), 'wrong RC plateau')
    check(not any(r['fault_ever'] for r in rows), 'FOC fault in calm flight; inspect logs')
    check(all(r[f'm{i}_state'] == 3 for i in range(4) for r in segment), 'motor not in FOC')
    # The flight is not an altitude controller. Do not hide or reset drift.
    check(max(r['z'] for r in segment) > .10, 'no airborne comparison interval')
    values = {k: mean(r[k] for r in segment) for k in ('throttle', 'vz', 'z')}
    for k in ('command','rpm','mag'):
        values[k] = mean(r[f'm{i}_{k}'] for i in range(4) for r in segment)
    for k in ('rms_u','rms_v','rms_w'):
        values[k] = math.sqrt(mean(r[f'm{i}_{k}']**2 for i in range(4) for r in segment))
    values['min_z'] = min(r['z'] for r in segment)
    values['peak_z'] = max(r['z'] for r in rows)
    return values


def timing(rows):
    periods = {(int(r['tick'])-1)//8000: r for r in rows if r['rtf']}
    result = {}
    for name, samples in [('full', list(periods.values())),
                          ('air', [periods[k] for k in range(11,15)])]:
        # Window k covers [k-1,k) and is available for the next simulated s.
        data = {key: mean(r[key] for r in samples)
                for key in ('work_us','period_us','foc_us','p99_work_us','rx_hz')}
        data['rtf'] = 125. / data['period_us']
        data['steps'] = len(samples)*8000
        data['overruns'] = int(sum(r['overruns'] for r in samples))
        for key in ('max_period_us','max_work_us','rc_gap_us'):
            data[key] = max(r[key] for r in samples)
        result[name] = data
    print(f"Flight interval [10,14) s: {result['air']['period_us']:.2f} us/tick, "
          f"{result['air']['work_us']:.2f} us active, {result['air']['overruns']} over budget")
    return result


def compare_flights(work, with_gui):
    evidence = work/'flights.json'
    old = measurements(stock(work/'controller'))
    print('Original RC plateau', old)
    results = {'stock':old}
    for gui in ([False, True] if with_gui else [False]):
        label = 'viewer' if gui else 'headless'
        print('Betaflight + Gazebo + ROS 2:', label)
        probe = None
        if not gui:
            cpu = cpu_sets()[-1][0]
            probe = subprocess.Popen(['taskset', '-c', str(cpu), sys.executable,
                                      ROOT/'tests/ros_probe.py'], cwd=work)
        try:
            rows, folder = native(gui)
            if probe:
                check(probe.wait(12) == 0, 'Jazzy telemetry receive')
        finally:
            if probe and probe.poll() is None:
                probe.terminate()
                probe.wait(4)
        new = measurements(rows)
        delta = {k: new[k]-old[k] for k in ('command','rpm','mag','rms_u','rms_v','rms_w','vz')}
        results[label] = {'metrics':new, 'delta':delta, 'timing':timing(rows), 'run':folder}
        evidence.write_text(json.dumps(results, indent=2))
        print('Matched RC plateau delta vs stock:', delta)
        for key, tolerance in [('command',.005),('rpm',50.),('mag',.25),
                               ('rms_u',.15),('rms_v',.15),('rms_w',.15)]:
            check(abs(delta[key]) < tolerance, f'controlled flight mismatch: {key}')
        print('PASS takeoff, plateau, landing and disarm')
    return results
