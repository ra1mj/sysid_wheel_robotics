"""Independent thermal calibration fixtures, using only the Python standard library."""
import argparse
import csv
from io import StringIO
from math import cos, exp, pi, sin, sqrt
from pathlib import Path
import random
import subprocess
import tempfile


def save(path, rows):
    with path.open('w', newline='') as f:
        csv.writer(f, lineterminator='\n').writerows(rows)


def fixture(training):
    # The two recordings use different lengths, heating periods, excitations,
    # starting conditions and noise. Probe temperature induces delayed drift.
    rng = random.Random(71 if training else 17)
    data = [['time', 'channel', 'kind', 'temperature', 'raw', 'reference']]
    state = {}
    t = 0.
    for i in range(480 if training else 343):
        dt = .48 + .02 * rng.random()
        t += dt
        probe = (32 + 23*sin(t*.096) if training else 33 + 17*sin(t*.133 + .1))
        for channel, lag, sd in [('current', 4, .004), ('voltage', 0, .003),
                                 ('encoder', 2, .0001), ('force', 0, .007),
                                 ('gyro_z', 0, .0002)]:
            # Exact first-order evolution for the constant reading on this interval.
            prev = state.get(channel, probe)
            eff = state[channel] = probe + (prev-probe)*exp(-dt/lag) if lag else probe
            x = eff - 30
            phase = (2.1 if training else 1.75)*t
            kind = 'angle' if channel == 'encoder' else 'scalar'
            if channel == 'current':
                reference = 12*sin(phase) + 4*cos(t*.7)
                raw = .09 + .006*x + (1.01 + .0008*x)*reference
            elif channel == 'voltage':
                reference = 42 + 4*cos(phase)
                raw = -.03 + .002*x + .00055*x*x + (1.005 - .00012*x)*reference
            elif channel == 'encoder':
                reference = (phase + pi) % (2*pi) - pi
                raw = (reference + .04 + .0007*x +
                       (.027 + .0008*x)*sin(reference) - (.015 - .0003*x)*cos(reference))
            elif channel == 'force':
                reference = 73*sin(phase)
                raw = .5 - .08*x + (1.03 - .001*x)*reference
            else:
                # A stable channel should not acquire spurious thermal compensation.
                reference = 2.4*cos(phase)
                raw = -.005 + 1.002*reference
            raw += sd * rng.gauss(0, 1)
            if training and i % 113 == 0:
                raw += 25 * sd
            if kind == 'angle':
                raw = (raw + pi) % (2*pi) - pi
            data.append([t, channel, kind, probe, raw, reference])
    return data


def check(exe, root):
    def run(*args, reject=False):
        proc = subprocess.run([exe, *args], cwd=root, capture_output=True, text=True)
        if proc.returncode != int(reject):
            raise RuntimeError(f"{args}: {proc.returncode} {proc.stderr}")
        return proc

    train, test = fixture(True), fixture(False)
    save(root/'train.csv', train)
    save(root/'test.csv', test)
    raw = [r[:-1] for r in test]
    save(root/'raw.csv', raw)
    opts = ['--quadratic', '--lag-grid', '0,2,4,8']
    out = run('fit', 'train.csv', 'test.csv', 'profile.csv', *opts)
    print(out.stdout)
    rows = {r['channel']: r for r in csv.DictReader(StringIO(out.stdout))}
    assert set(rows) == {'current','voltage','force','gyro_z','encoder'}
    for name, order, lag, bound in [('current', 1, 4, .006), ('voltage', 2, 0, .005),
                                    ('encoder', 1, 2, .00015), ('force', 1, 0, .01),
                                    ('gyro_z', 0, 0, .0003)]:
        r = rows[name]
        assert (int(r['degree']), float(r['lag_s'])) == (order, lag)
        selected = float(r['test_selected_rmse'])
        assert selected < bound
        if order:
            assert selected < float(r['test_fixed_rmse'])*.1
        assert int(r['test_clamped']) == 0

    # Independent test labels cannot influence fitted coefficients or model order.
    perturbed = [test[0]] + [r[:-1]+[r[-1]+1] for r in test[1:]]
    save(root/'changed.csv', perturbed)
    run('fit', 'train.csv', 'changed.csv', 'again.csv', *opts)
    assert (root/'profile.csv').read_bytes() == (root/'again.csv').read_bytes()

    run('apply','profile.csv','raw.csv','corrected.csv')
    with (root/'corrected.csv').open() as f:
        corrected = list(csv.DictReader(f))
    assert len(corrected) == len(test)-1
    errors = {key: [] for key in rows}
    for (_, name, kind, _, y, x), c in zip(test[1:], corrected):
        assert c['channel'] == name and c['kind'] == kind
        v = float(c['corrected'])
        if kind == 'angle':
            assert -pi <= v < pi
        err = (v-x+pi)%(2*pi)-pi if kind=='angle' else v-x
        errors[name].append(err*err)
    for name, samples in errors.items():
        rmse = sqrt(sum(samples)/len(samples))
        assert abs(rmse-float(rows[name]['test_selected_rmse'])) < 1e-11

    # Wide CSV adapter must agree with per-channel correction and preserve
    # synchronized timing, physical temperatures, and unselected measurements.
    by_time = {}
    outputs = {}
    for (t, name, _, probe, y, x), c in zip(test[1:], corrected):
        by_time.setdefault(t, {})[name] = (probe, y, x)
        outputs.setdefault(t, {})[name] = float(c['corrected'])
    battery = [['time','soc','temperature','current','voltage','pcb']]
    motor = [['time','current','omega','voltage','temperature','ambient','pcb']]
    imu = [['time','ax','ay','az','gx','gy','gz','temperature']]
    power = []
    for i, (t, values) in enumerate(by_time.items()):
        temp, current, _ = values['current']
        voltage, gz = values['voltage'][1], values['gyro_z'][1]
        battery.append([t,.7,28,current,voltage,temp])
        motor.append([t,current,12,voltage,38,24,temp])
        imu.append([t,0,0,9.81,0,0,gz,temp])
        power.append([t,.7,28,'?' if i==3 else current,voltage,temp])
    for name, data, idx in [
        ('battery',battery,{3:'current',4:'voltage'}),
        ('motor',motor,{1:'current',3:'voltage'}),
        ('imu',imu,{6:'gyro_z'}),
        ('power',power,{3:'current',4:'voltage'})
    ]:
        save(root/(name+'.csv'),data)
        if name=='imu':
            mapping = ['gz:temperature:gyro_z']
        elif name=='power':
            mapping = ['--no-header','3:5:current','4:5:voltage','--drop','5']
        else:
            mapping = ['current:pcb:current','voltage:pcb:voltage','--drop','pcb']
        run('apply-wide','profile.csv',name+'.csv',name+'_corrected.csv',*mapping)
        with (root/(name+'_corrected.csv')).open() as f:
            rows = list(csv.reader(f))
        assert len(rows)==len(data)
        if name!='power':
            assert rows[0]==(data[0] if name=='imu' else data[0][:-1])
        start = 0 if name == 'power' else 1
        for new,old in zip(rows[start:], data[start:]):
            assert len(new)==len(old)-(name!='imu')
            for j,value in enumerate(new):
                if j not in idx or old[j]=='?':
                    assert value==str(old[j])
                else:
                    assert float(value)==outputs[old[0]][idx[j]]
    watts = [0.,0.]
    for t,row in by_time.items():
        true_w = row['current'][2]*row['voltage'][2]
        watts[0] += (true_w-row['current'][1]*row['voltage'][1])**2
        watts[1] += (true_w-outputs[t]['current']*outputs[t]['voltage'])**2
    watts = [sqrt(x/len(by_time)) for x in watts]
    print(f"Synchronized sensor-only power RMSE {watts[0]:.6g} -> {watts[1]:.6g} W")
    assert watts[1] < .05*watts[0]
    for mapping in (['bad:pcb:voltage'],['current:pcb:current','current:pcb:voltage'],
                    ['current:pcb:current','voltage:current:voltage'],
                    ['voltage:pcb:current','--drop','time']):
        run('apply-wide','profile.csv','battery.csv','bad.csv',*mapping,reject=True)

    # Known-zero references can only determine a bias. Verify unit gain.
    for tag, samples in [('zero_train',train),('zero_test',test)]:
        selected = [[r[0],'stationary','offset',r[3],.012+.00045*(r[3]-25),0]
                    for r in samples[1:] if r[1]=='gyro_z']
        save(root/(tag+'.csv'), [train[0],*selected])
    result = run('fit','zero_train.csv','zero_test.csv','zero.csv')
    metrics = next(csv.DictReader(StringIO(result.stdout)))
    assert metrics['degree']=='1' and float(metrics['test_selected_rmse'])<1e-13
    with (root/'zero.csv').open() as f:
        profile = next(csv.DictReader(f))
    assert [float(profile[k]) for k in ('k0','k1','k2')]==[1.,0.,0.]

    # A thermal excursion is explicit and saturates at the training endpoint.
    hot = [raw[0], [0,'voltage','scalar',70,43], [1,'voltage','scalar',80,43]]
    save(root/'hot.csv',hot)
    out = run('apply','profile.csv','hot.csv','hot_out.csv')
    assert 'clamped' in out.stderr
    with (root/'hot_out.csv').open() as f:
        a,b = csv.DictReader(f)
    assert a['clamped'] == b['clamped'] == '1' and a['corrected'] == b['corrected']

    # Degenerate excitation, invalid timing, temperature, profile or paths.
    run('fit', 'train.csv', 'train.csv', 'bad.csv', reject=True)
    run('fit', 'train.csv', 'test.csv', 'test.csv', reject=True)
    run('apply', 'profile.csv', 'raw.csv', 'raw.csv', reject=True)
    for mode in ('same_ref','low_span','coupled','missing','duplicate','nan'):
        subset = [train[0]] + [r[:] for r in train[1:] if r[1] == 'current']
        for r in subset[1:]:
            if mode == 'same_ref':
                r[-1] = 5
            if mode == 'low_span':
                r[3] *= .01
            if mode == 'coupled':
                r[4] = r[5] = r[3]
        if mode == 'duplicate':
            subset[2][0] = subset[1][0]
        if mode == 'nan':
            subset[1][3] = 'nan'
        save(root/'degenerate.csv', subset)
        save(root/'check.csv', test if mode=='missing' else
             [test[0]]+[r for r in test[1:] if r[1]=='current'])
        run('fit','degenerate.csv','check.csv','bad.csv', reject=True)
    with (root/'profile.csv').open() as f:
        profile = list(csv.reader(f))
    profile[1][9:12] = [0,0,0]
    save(root/'singular.csv', profile)
    run('apply','singular.csv','raw.csv','bad.csv',reject=True)
    print('Thermal selection, gain/bias, periodic inverse, profile and invalid-input checks passed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('exe', type=Path)
    parser.add_argument('--save', type=Path)
    args = parser.parse_args()
    if args.save:
        args.save.mkdir(parents=True,exist_ok=True)
        check(args.exe.resolve(), args.save)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            check(args.exe.resolve(), Path(tmp))
