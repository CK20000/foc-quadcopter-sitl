"""Run on WSL with the Jazzy and project environment sourced."""
import argparse
import csv
import hashlib
import math
import tempfile
import shutil
import io
import json
import os
import subprocess
from pathlib import Path
from statistics import mean
import sys
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tests.bench import ROOT, MIX, BF, check, verify_betaflight
from world import make_world, visual_world
from approval import MARKER, identify, digest
from tests.control import compare_flights

BUILD = ROOT / 'build'
WORK = BUILD / 'checks'
G = 9.80665
DT = .000125
WEIGHT = .650 * G
BF_RECORDED = 'ccda9c480d0426593b084cc08facf01a540a58e363e2a878db919e166f4e63b4'


def numeric_table(stream):
    return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def stock(cmd):
    out = subprocess.check_output([BUILD / 'reference', *map(str, cmd)],
                                  cwd=BUILD / 'legacy', text=True, timeout=15)
    return numeric_table(io.StringIO(out))


def gazebo(scenario, sdf, steps, result, work=WORK, **env):
    path = work / result
    path.unlink(missing_ok=True)
    flags = dict(os.environ, FOC_RUN=scenario, FOC_WORLD=str(sdf), **env)
    log = subprocess.run(['gz', 'sim', '-v', '2', '-s', '-r', '--iterations',
                          str(steps), str(sdf)], cwd=work, env=flags, check=True,
                         timeout=45, text=True, stdout=subprocess.PIPE).stdout
    if log.strip():
        print(log.strip())
    check(path.is_file(), f'Gazebo produced no {result}')
    with path.open() as stream:
        return numeric_table(stream)


def check_geometry(sdf):
    model = ET.parse(sdf).find(".//model[@name='quad']")
    centre = [0., 0., 0.]
    inertia = [0., 0., 0.]
    mass = ixy = 0.
    check(len(model.findall('link')) == 5, 'rigid assembly link count')
    for node in model.findall('link'):
        loc = list(map(float, node.findtext('pose', '0 0 0 0 0 0').split()))
        m = float(node.findtext('inertial/mass'))
        mass += m
        ixy -= m * loc[0] * loc[1]
        for i, xyz in enumerate('xyz'):
            centre[i] += m * loc[i]
            v = float(node.findtext('inertial/inertia/i' + xyz * 2))
            inertia[i] += v + m * sum(a*a for j, a in enumerate(loc[:3]) if j != i)
        if node.get('name').startswith('rotor_'):
            k = int(node.get('name')[-1])
            check(loc == [-MIX[1][k]*.115, MIX[0][k]*.115, 0., 0., 0., 0.], 'rotor arms')
    check(abs(mass - .650) < 1e-10 and max(map(abs, centre)) < 1e-12, 'mass and COM')
    check(abs(ixy) < 1e-12 and all(abs(x - .005) < 1e-10 for x in inertia), 'total inertia')


def axis_checks(sdf):
    check_geometry(sdf)
    rows = gazebo('axes', sdf, 5, 'axes.csv')
    batch = make_world('stand')
    batch.find('.//physics/max_step_size').text = '0.001'
    second = materialize(batch, WORK/'batch.sdf')
    check(gazebo('axes', second, 1, 'axes.csv') == rows, 'DART batching changed physics dt')
    check(len(rows) == 5, 'five distinct native physics steps')
    drop = rows[0]
    check(abs(drop['vz'] + G * DT) < 1e-10 and abs(drop['fz']) < 1e-8,
          'free fall/accelerometer gravity removal')
    omega = [0.] * 3
    for m, row in enumerate(rows[1:]):
        for i, axis in enumerate('xyz'):
            moment = MIX[i][m] * (.115 if i != 2 else 1.2e-7 / 5.4e-6)
            expected = moment / .005 - 2. * omega[i]
            check(abs(row['a' + axis] - expected) < 1e-4, f'M{m} moment {axis}: {row}')
            omega[i] += expected * DT
            check(abs(row['g' + axis] - (1, -1, 1)[i]*omega[i]) < 1e-8, 'packet gyro mapping')
        check(abs(row['fz'] + 1/.650 - .25*rows[m]['vz']) < 2e-5, 'thrust direction')
    print('PASS SDF mass, COM, tensor, free fall, 4 individual rotor pulses, IMU signs')
    verify_betaflight(WORK)


def solve_stock():
    # Four independent trim commands compensate seeded motor-to-motor spread.
    # These are test inputs, never mixed into Betaflight or the flight plant.
    low, high = [.31]*4, [.38]*4
    for _ in range(13):
        cmd = [(x+y)/2 for x, y in zip(low, high)]
        table = stock(cmd)
        for i, row in enumerate(table):
            check(row['fault_cycles'] == 0 and row['not_closed'] == 0,
                  f'legacy trim search: motor {i} not healthy')
            if row['thrust_N'] < WEIGHT/4:
                low[i] = cmd[i]
            else:
                high[i] = cmd[i]
    return [(x+y)/2 for x, y in zip(low, high)]


def compare(sdf):
    trim = solve_stock()
    trial = []
    for offset in (-.002, 0., .002):
        cmd = [x + offset for x in trim]
        old = stock(cmd)
        (WORK / 'trim.txt').write_text(' '.join(map(str, cmd)))
        new = gazebo('trim', sdf, 8000, 'result.csv')
        check(len(old) == len(new) == 4, 'motor sample count')
        for row in old + new:
            check(row['fault_cycles'] == row['not_closed'] == 0, 'not healthy ' + str(row))
        trial.append((old, new))
    # Independent vertical-velocity zero crossings, not just replayed commands.
    hover = []
    for sim in (0, 1):
        v0, v1, v2 = (pair[sim][0]['vz_m_s'] for pair in trial)
        check(v0 < 0 < v2 and abs(v1) < .01, f'hover not bracketed: {v0}, {v1}, {v2}')
        hover.append(mean(trim) - v1 * .004 / (v2-v0))
    check(abs(hover[0]-hover[1]) < .0002, 'collective trim difference')
    old, new = trial[1]
    for table in (old, new):
        check(abs(sum(r['thrust_N'] for r in table) - WEIGHT) < .003, 'weight mismatch')
        check(abs(table[0]['dz_m']) < .006, 'hover vertical drift')
        check(max(abs(table[0][k]) for k in ('wx','wy','wz')) < .05, 'trim moment imbalance')
    for a, b in zip(old, new):
        for key, limit in {'rpm': 5., 'u_A': .03, 'v_A': .03, 'w_A': .03,
                           'adc_u_A': .03, 'adc_v_A': .03, 'adc_w_A': .03,
                           'mag_A': .03, 'bus_V': .02, 'dz_m': .001,
                           'vz_m_s': .002, 'wx': .002, 'wy': .002, 'wz': .002}.items():
            check(abs(a[key] - b[key]) < limit, f'{key}: {a[key]} vs {b[key]}')
    print(f'PASS no-wind hover: stock={100*hover[0]:.6f}% native={100*hover[1]:.6f}% '
          f'delta={(hover[1]-hover[0])*100:+.7f} pp')
    for a, b in zip(old, new):
        print('M%d %.6f %.2f rpm RMS(U,V,W) %.4f %.4f %.4f A |i| %.4f A' %
              tuple(b[k] for k in ('motor','cmd','rpm','u_A','v_A','w_A','mag_A')))
    print('max |delta|', {k: max(abs(a[k]-b[k]) for a, b in zip(old,new))
                          for k in ('rpm','u_A','v_A','w_A','mag_A','vz_m_s','dz_m')})
    (WORK / 'baseline.json').write_text(json.dumps(dict(
        trim=trim, crossing=hover, trials=trial), indent=2))
    (WORK / 'trim.txt').write_text(' '.join(map(str, trim)))
    return trim


def materialize(scene, path):
    scene.write(path, encoding='utf-8', xml_declaration=True)
    subprocess.run(['gz', 'sdf', '-k', str(path)], check=True, stdout=subprocess.DEVNULL, timeout=10)
    return path


def air_checks():
    scene = materialize(make_world('air', wind=True), WORK/'air.sdf')
    samples = gazebo('air', scene, 40000, 'trace.csv')
    # Independent forward Euler solution of the linear relative-air drag law.
    # No rotor thrust. Test gravity, signs and the actual integrated gust, not
    # just the environment configuration text.
    check(len(samples) == 500, 'wind fixture duration')
    speed = [0., 0., 0.]
    largest = 0.
    for k in range(40000):
        phase = k*DT - 3.
        wave = math.sin(math.pi*phase/1.5)**2 if 0 < phase < 1.5 else 0.
        wind = [1.-2*wave, 2.+4*wave, 1.2*wave]
        for i in range(3):
            speed[i] += DT * (.25 * (wind[i]-speed[i]) - (G if i == 2 else 0.))
        if k % 80 == 0:
            r = samples[k//80]
            for i, axis in enumerate('xyz'):
                check(abs(r['wind_' + axis] - wind[i]) < 1e-6, 'gust time or sign')
                largest = max(largest, abs(speed[i] - r['v'+axis]))
    check(largest < 1e-5, 'wind response mismatch')
    print(f'PASS steady ENU wind + gust: max velocity error {largest:.2g} m/s')
    return largest


def rest_checks():
    sdf = materialize(make_world('field'), BUILD/'calm.sdf')
    check_geometry(sdf)
    samples = gazebo('rest', sdf, 1000, 'trace.csv')
    check(len(samples) == 100 and samples[-1]['tick'] == 7920, 'host batch size')
    check(abs(samples[-1]['z']-.048) < .0001, 'wrong resting height')
    check(abs(samples[-1]['vz']) < .001, 'ground drift')
    check(not any(row[f'load{i}'] for i in range(4) for row in samples),
          'false prop contact from landing gear')
    print('PASS physical ground, four feet, no phantom prop load')
    materialize(make_world('field', wind=True), BUILD/'gusts.sdf')
    materialize(visual_world(make_world('field')), BUILD/'view.sdf')


def impact_checks():
    evidence = []
    for m in range(-1, 5):
        # Separate processes and private files allow the logger to use O_EXCL.
        work = Path(tempfile.mkdtemp(prefix=f'pin_{m}_', dir=WORK))
        shutil.copyfile(WORK/'trim.txt', work/'trim.txt')
        target = m % 4 if m >= 0 else -1
        test = make_world('impact', target=target)
        steps = 1600
        if m == 4:
            # Move only the initial height. Begin well outside activation
            # range; gravity and approach must activate the actual collider.
            test.find(".//model[@name='quad']/pose").text = '0 0 4.65 0 0 0'
            steps = 6500
        test_file = materialize(test, work/'pin.sdf')
        rows = gazebo('impact' if m < 4 else 'rest', test_file, steps,
                      'trace.csv', work=work)
        if m == -1:
            clean = rows
            check(not any(row[f'load{i}'] for i in range(4) for row in rows), 'load without pin')
            check(all(row[f'state{i}'] == 3 for i in range(4) for row in rows), 'control fault')
            continue
        if m == 4:
            check(min(row['z'] for row in rows) > 1.9, 'dropped vehicle missed activated pin')
            check(any(r['load0'] > 0 for r in rows), 'no load on reactivated static geometry')
            print('PASS distant obstacle enters DART before first contact')
            continue
        impacts = [i for i,r in enumerate(rows) if r[f'load{m}'] > 0]
        check(impacts and impacts[0]>0, f'M{m} never struck peg')
        first = impacts[0]
        check(all(rows[j][f'load{i}'] == 0 for j in range(first+1) for i in range(4) if i!=m),
              'wrong contact recipient')
        check(rows[first-1][f'rpm{m}'] == clean[first-1][f'rpm{m}'], 'pre-contact mismatch')
        check(rows[first][f'actual{m}'] > 0, 'no shaft load')
        check(rows[first][f'rpm{m}'] < .9*clean[first][f'rpm{m}'], 'no shaft speed drop')
        check(max(abs(rows[first][f'rpm{i}']-clean[first][f'rpm{i}'])
                  for i in range(4) if i != m) < .1, 'unstruck motor braked on first tick')
        check(max(abs(r[f'mag{m}'] - clean[j][f'mag{m}'])
                  for j, r in enumerate(rows[first:first+50], first)) > .1, 'no current response')
        check(any(r[f'load{m}'] == 0 and r[f'actual{m}'] == 0 for r in rows[first+1:]),
              'contact latched after separation')
        faults = [j for j, r in enumerate(rows) if r[f'state{m}'] == 5]
        path = work/'fault_log_001.csv'
        if faults:
            check(path.exists(), f'M{m} fault was not logged')
            with path.open() as inp:
                events = numeric_table(inp)
            trigger = next(k for k,r in enumerate(events) if int(r['FaultMask']) & (1 << m))
            check(trigger >= first and len(events)-1-trigger == 50, 'lost pre/post-trigger context')
            check(events[first][f'LoadNm{m}'] > 0, 'log missing impact')
            check(5000 < events[first-1][f'RPM{m}'] < 5300, 'log RPM uses wrong units')
            check(abs(events[trigger]['Time']-(trigger+1)*DT) < 1e-6, 'fault timestamp')
        peak = max(r[f'load{m}'] for r in rows)
        item = dict(motor=m, tick=first, peak_nm=peak, rpm_before=rows[first-1][f'rpm{m}'],
                    rpm_after=rows[first][f'rpm{m}'], fault_tick=faults[0] if faults else None,
                    evidence=str(work.relative_to(ROOT)))
        print('PASS', item)
        evidence.append(item)
    check(all(x['fault_tick'] is not None for x in evidence),
          'review all four strike outcomes: expected real FOC faults in these fixed fixtures')
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action='store_true', help='also measure a second full flight with WSLg viewer')
    args = parser.parse_args()
    WORK.mkdir(parents=True, exist_ok=True)
    MARKER.unlink(missing_ok=True)
    expected = {
        ROOT/'firmware/Src/foc_core.c': 'dbd8a61257f549019a2bf36894eb862d68ff18e32139e727d3d51450d0543e0c',
        ROOT/'eeprom.bin': '4eaf9e9ef47ea50af1a62108bb68627e5a1800970a1045b0b2d80b68f8b4be79',
        ROOT/'tests/reference/stock.so': '3fcae255133479bbf00956df441d7fa144b0b8d0127f06d42c2868c0f30490b6',
        ROOT/'tests/reference/drone_body.c': '45526f9ed835816de333a1f251e0256611644abc41371a122a117104ee145e4e',
        ROOT/'tests/reference/propulsion.c': 'a7591fecf76cdda3e12bec2605462fb2776e49d34b24bf9122feba0951ced8ad',
    }
    for path, sha in expected.items():
        check(digest(path) == sha, f'Unexpected source change: {path}')
    for i in range(4):
        check(digest(BUILD/f'legacy/bin/foc_sim_{i}.so') == expected[ROOT/'tests/reference/stock.so'],
              'stock FOC reference was changed')
    for engine in (BUILD/'bin').glob('foc_sim_*.so'):
        check(digest(engine) != expected[ROOT/'tests/reference/stock.so'], 'old library in flight path')
    # Betaflight is built by the user, so its hash is reported, not required.
    # The signed bench below is what decides whether a build is compatible.
    if digest(BF) != BF_RECORDED:
        print('NOTE Betaflight differs from the build used for docs/REPORT.md')
    print('PASS immutable core, EEPROM, reference simulator and motors')
    with (WORK/'radio.log').open('w') as log:
        subprocess.run([BUILD/'test_radio'], check=True, stderr=log, timeout=5)
    sdf = materialize(make_world('stand'), BUILD/'stand.sdf')
    axis_checks(sdf)
    compare(sdf)
    # Only a successful no-wind comparison reaches these fixtures.
    subprocess.run([BUILD/'test_load'], check=True, timeout=5)
    rest_checks()
    velocity_error = air_checks()
    strikes = impact_checks()
    (WORK/'disturbances.json').write_text(json.dumps(dict(
        velocity_error=velocity_error, strikes=strikes), indent=2))
    before = identify()
    compare_flights(WORK, args.gui)
    check(before == identify(), 'project changed during flight tests')
    MARKER.write_text(json.dumps(before, indent=2))
    print('PASS functional checks. See measured timing; WSL is not a hard real-time scheduler.')


if __name__ == '__main__':
    main()
