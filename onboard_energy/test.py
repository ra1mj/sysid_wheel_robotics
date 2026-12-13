"""Exercise the C++ tool on noisy robot signals and coarse BMS counters."""
import argparse
import csv
from io import StringIO
from math import cos, sin, isclose
from pathlib import Path
import random
import subprocess
import tempfile

DT = .02
METERS = {"wh": ["wh"], "ah": ["ah", "voltage"], "vi": ["voltage", "current"]}


def write(path, rows):
    with path.open('w', newline='') as f:
        csv.writer(f, lineterminator='\n').writerows(rows)


def samples(seed, seconds):
    """Oscillating wheel loads. Change frequencies and load between records."""
    rng = random.Random(seed)
    wh = 0.
    ah = 0.
    freq = (.88, 1.7) if seed == 0 else (1.21, .97)
    scale = 1.2 if seed == 0 else .84
    heat = [17., 18.] if seed == 0 else [28., 24.]
    for i in range(round(seconds / DT) + 1):
        t = i * DT
        p = 12. + 1.2 * sin(.53*t)
        channels = []
        for k, f in enumerate(freq):
            w = 16 * sin(.23*f*t) + 8 * cos(1.36*f*t) + 9 * sin(.15*t + k)
            # Signed torque current; sometimes driving, sometimes braking.
            iq = scale * (8*sin(.36*f*t + k) + 3*cos(.07*t) + .12*w)
            temp = heat[k]
            loss = .24*iq*iq*(1+.0041*(temp-25.))
            back = .23*iq*w*(1-.0008*(temp-25.))
            pin = back + loss
            p += pin/.91 if pin > 0 else pin*.63
            u = (.24*iq + .23*w)/12.
            channels.append(dict(u=u, w=round(w, 2), iq=iq+rng.gauss(0, .02),
                                 temp=temp+rng.gauss(0, .1)))
            heat[k] += DT*(loss-.36*(temp-22))/42.
        v = 47.2-.8*sin(.045*t)-.08*p/47
        yield [round(t, 5), channels, wh, ah, v, p/v]
        wh += DT*p/3600.
        ah += DT*p/v/3600.


def table(data, keys, meter=None):
    labels = ['time', *[key+str(j) for j in range(2) for key in keys]]
    if meter:
        labels.extend(METERS[meter])
    rows = [labels]
    for n, (t, channels, wh, ah, v, current) in enumerate(data):
        row = [t] + [ch[key] for ch in channels for key in keys]
        if meter == 'vi':
            row.extend([v, current])
        elif meter:
            # Counters available only at 1Hz. Features arrive 50x faster.
            if n % 50:
                row.extend(['?']*len(METERS[meter]))
            elif meter == 'wh':
                row.append(round(wh, 3))
            else:
                row.extend([round(ah, 5), v])
        rows.append(row)
    return rows


def verify(exe, root):
    def run(*args, reject=False):
        p = subprocess.run([exe, *args], text=True, cwd=root, capture_output=True)
        if reject:
            if p.returncode != 1 or not p.stderr:
                raise AssertionError(p)
            return []
        if p.returncode:
            raise RuntimeError(p.stderr)
        return list(csv.DictReader(StringIO(p.stdout)))

    train = list(samples(0, 180))
    test = list(samples(1, 100))
    assert min(r[-1] for r in test) < 0
    for prefix, keys, meter in [
        ('driver', ['u', 'w', 'iq', 'temp'], 'vi'),
        ('counter', ['w', 'iq', 'temp'], 'wh'),
        ('charge', ['w', 'iq'], 'ah'),
        ('command', ['u', 'w'], 'wh'),
    ]:
        a = table(train, keys, meter)
        b = table(test, keys, meter)
        inputs = table(test, keys)
        write(root/(prefix+'_train.csv'), a)
        write(root/(prefix+'_test.csv'), b)
        write(root/(prefix+'_inputs.csv'), inputs)
        profile = prefix+'_profile.csv'
        args = ['fit', prefix+'_train.csv', prefix+'_test.csv', profile, '--window', '5']
        rows = run(*args)
        assert [r['split'] for r in rows] == ['train','test']
        r = rows[1]
        estimate = float(r['estimated_net_Wh'])
        measured = float(r['measured_net_Wh'])
        assert abs(measured-test[-1][2]) < .01
        assert abs(estimate-measured) < abs(float(r['baseline_net_Wh'])-measured)
        assert float(r['window_rmse_W']) < float(r['baseline_window_rmse_W'])
        print(prefix, r)
        # The exported estimator must work without electrical measurements.
        pred = run('predict', profile, prefix+'_inputs.csv')
        assert float(pred[0]['estimated_net_Wh']) == 0 and len(pred) == len(test)
        assert isclose(float(pred[-1]['estimated_net_Wh']), estimate, abs_tol=1e-9)
        initial = (root/profile).read_bytes()
        # A frozen profile reproduces held-out scores. Its baseline fields
        # describe the validation log because v1 stores no training mean.
        frozen, = run('evaluate', profile, prefix+'_test.csv')
        assert frozen.keys() == r.keys()
        for key in r:
            if not key.startswith('baseline_'):
                assert frozen[key] == r[key]
        assert isclose(float(frozen['baseline_net_Wh']), measured)
        assert run('evaluate', profile, prefix+'_test.csv', '--window', '10')[0]['windows'] == '10'
        # Perturb only held-out BMS labels. Never modify the training result.
        idx = -2 if meter == 'ah' else -1
        for row in b[1:]:
            if row[idx] != '?':
                row[idx] *= 1.8
        write(root/'altered.csv', b)
        changed = run('fit', args[1], 'altered.csv', 'new.csv')[1]
        assert (root/'new.csv').read_bytes() == initial
        assert changed['estimated_net_Wh'] == r['estimated_net_Wh']
        assert changed['measured_net_Wh'] != r['measured_net_Wh']
        scored, = run('evaluate', profile, 'altered.csv')
        assert scored['estimated_net_Wh'] == r['estimated_net_Wh']
        assert scored['window_rmse_W'] == changed['window_rmse_W'] != r['window_rmse_W']
        assert (root/profile).read_bytes() == initial

    # Irregular samples and sparse signed VI labels. Labels are left-held,
    # and the terminal electrical sample must not enter the energy integral.
    sparse = [['time','w0','iq0','voltage','current']]
    for t, v, i in [(0, 48, 2), (.13, '?','?'), (.28, 42, -3),
                    (.76, '?','?'), (1, 45, 100)]:
        sparse.append([t, 3., -1., v, i])
    # Match the same channels as the training dataset.
    sparse = [[*row[:3], *(['w1','iq1'] if k == 0 else [2, 1]), *row[3:]]
              for k, row in enumerate(sparse)]
    write(root/'sparse.csv', sparse)
    report = run('fit','charge_train.csv','sparse.csv','sparse_profile.csv')[1]
    expected = (48*2*.28-42*3*.72)/3600
    assert isclose(float(report['measured_net_Wh']), expected, abs_tol=1e-11)
    # Meterless data can only be scored after calibration, never used as labels.
    run('fit','command_inputs.csv','command_test.csv','bad.csv',reject=True)
    run('fit','counter_train.csv','counter_test.csv','counter_test.csv',reject=True)
    run('fit','charge_train.csv','charge_train.csv','bad.csv',reject=True)
    run('fit','command_train.csv','command_test.csv','bad.csv','--window','100',reject=True)
    run('predict','command_profile.csv','driver_inputs.csv',reject=True)
    run('predict','driver_profile.csv','driver_test.csv',reject=True)
    run('evaluate','command_profile.csv','driver_test.csv',reject=True)
    run('evaluate','command_profile.csv','command_inputs.csv',reject=True)
    run('evaluate','command_profile.csv','command_test.csv','--window','0',reject=True)
    run('predict','command_profile.csv','command_inputs.csv','--window','5',reject=True)
    for reason in ['constant','missing','empty','time','nan','shape']:
        broken = table(train,['u','w'],'wh')
        if reason == 'constant':
            for row in broken[1:]:
                row[1:5] = [1.,2.,1.,2.]
        elif reason == 'missing':
            broken[-1][-1] = '?'
        elif reason == 'empty':
            for row in broken[1:]:
                row[-1] = 1.
        elif reason == 'time':
            broken[2][0] = 0
        elif reason == 'nan':
            broken[100][1] = 'nan'
        else:
            broken[4].pop()
        write(root/'broken.csv', broken)
        run('fit','broken.csv','command_test.csv','bad.csv',reject=True)
    print('Rank, counter visibility, input validation and leakage controls passed.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('exe',type=Path)
    parser.add_argument('--save',type=Path)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        root = args.save or Path(tmp)
        root.mkdir(parents=True,exist_ok=True)
        verify(args.exe.resolve(),root.resolve())
