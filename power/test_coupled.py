"""Closed-loop power, heat and mechanical validation with an independent generator."""
import argparse
import csv
import math
from pathlib import Path
import subprocess
import tempfile

import mujoco as mj
import numpy as np

EX = Path(__file__).resolve().parent / 'example'
DT = .005
TARGET = [1.15, .94, 1.035, -.009, .005]


def generate(path, soc, pack, ambient, start, phase, load, n):
    """Use successive relaxation on current (C++ brackets voltage), RK4 heat,
    and direct torque injection through the original MuJoCo motor controls."""
    m = mj.MjModel.from_xml_path(str(EX / "robot.xml"))
    d = mj.MjData(m)
    vp = .06
    winding, case = [start, start+2], [start-3, start-1]
    d.qvel[:] = [25, 26]
    rows = []
    for i in range(n):
        t = DT*i
        duty = load*(.42*math.sin(3.2*t+phase)+.3*math.sin(1.3*t)+.13)
        duty = max(-1., min(1., duty))
        command = load*12*math.cos(2.3*t+phase)
        if i < 35:
            duty, command = .12, -2.2  # coast and regenerate together
        source = 24+4*(soc-.5)+.006*(pack-25)-vp
        r0 = TARGET[0]*(.115-.04*(soc-.5)-.0008*(pack-25))
        resistance = [.65*TARGET[1]*(1+.0038*(x-25)) for x in winding]
        k = [.12*TARGET[2]*(1-.0011*(x-25)) for x in winding]
        emf = [k[j]*gear*float(d.qvel[j]) for j, gear in enumerate([2, 1.5])]
        limit = [a*np.clip((95-x)/30, 0, 1) for a, x in zip([15, 16], winding)]
        bus = source
        for _ in range(70):
            volts = [duty*bus, max(-bus, min(bus, emf[1]+command*resistance[1]))]
            amps = [max(-l, min(l, (v-e)/r)) for v, e, r, l in zip(volts, emf, resistance, limit)]
            watts = [(e+r*a)*a for e, r, a in zip(emf, resistance, amps)]
            pack_i = (3+sum(p/eff if p >= 0 else p*regen for p, eff, regen in
                            zip(watts, (.92, .93), (.74, .70))))/bus
            delta = source-pack_i*r0-bus
            if abs(delta) < 1e-12:
                break
            bus += .8*delta
        else:
            raise AssertionError("reference equilibrium failed")
        rows.append([t, *d.qpos, *d.qvel, duty, command, ambient, soc, pack, vp,
                     *winding, *case, bus, pack_i])
        for j in range(2):
            m.dof_damping[j] = [.075, .068][j]*math.exp(TARGET[3]*(case[j]-25))
            m.dof_frictionloss[j] = [.11, .12][j]*math.exp(TARGET[4]*(case[j]-25))
            d.ctrl[j] = amps[j]*k[j]
            case[j] += (winding[j]-case[j])*(1-math.exp(-DT/(5+j)))

            def heat(temp):
                return (amps[j]**2*.65*TARGET[1]*(1+.0038*(temp-25))-.52*(temp-ambient))/26
            w = winding[j]
            a = heat(w)
            b = heat(w+DT*a/2)
            c = heat(w+DT*b/2)
            winding[j] += DT*(a+2*b+2*c+heat(w+DT*c))/6
        mj.mj_step(m, d)
        pack += (ambient+(pack_i**2*r0+vp**2/.035)/1.6-pack)*(1-math.exp(-1.6*DT/420))
        vp = vp*math.exp(-DT/1.8)+.035*pack_i*(1-math.exp(-DT/1.8))
        soc -= DT*pack_i/(6*3600)
    np.savetxt(path, rows, delimiter=',', fmt="%.15g")
    return np.array(rows)


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def test(exe, root):
    def run(*args, reject=False):
        p = subprocess.run([exe, *args], text=True, cwd=root, capture_output=True)
        if reject:
            if p.returncode != 1:
                raise AssertionError(p)
            return
        if p.returncode:
            raise RuntimeError(p.stderr)
        return list(csv.DictReader(p.stdout.splitlines()))

    generate(root/'cold.csv', .88, 14, 12, 16, .1, .85, 950)
    generate(root/'warm.csv', .7, 32, 27, 51, -.4, 1., 950)
    held = generate(root/'hot.csv', .36, 45, 36, 73, 1.3, 1.24, 1300)
    generate(root/'light.csv', .57, 23, 18, 29, .7, .43, 820)
    fit = ['--power', EX/'power.txt', '--train', 'warm.csv', '--volts', '.1',
           '--amps', '.03', '--thermal', '.02', '--watts', '.0005', '--velocity', '.1', '--window', '150']
    traces = [EX/'robot.xml', 'cold.csv', 'hot.csv', 'light.csv']
    result = run(*fit, '--params', EX/'params.txt', '--out', 'fit', *traces)
    values = [float(row["fitted"]) for row in read(root/'fit/fit.csv')]
    print("Recovered", values)
    np.testing.assert_allclose(values, TARGET, atol=3e-6)
    assert [r['split'] for r in result] == ['train', 'train', 'test', 'test']
    # Ablation: use the same training logs, sensor weights and current limits
    # but hold motor and pack coefficients fixed at 25 C. Refit intercepts.
    (root/'fixed.csv').write_text((EX/'winding.csv').read_text().replace('0.0038', '0').replace('-0.0011','0'))
    (root/'battery.csv').write_text((EX/'pack.csv').read_text().replace('0.006,','0,').replace('-0.0008,','0,'))
    (root/'fixed.txt').write_text((EX/'power.txt').read_text().replace('winding.csv','fixed.csv').replace('pack.csv','battery.csv'))
    (root/'fixed.params').write_text('\n'.join((EX/'params.txt').read_text().splitlines()[:4])+'\n')
    base = run('--power','fixed.txt',*fit[2:], '--params','fixed.params','--out','base',*traces)
    with (root/'scores.csv').open('w',newline='') as f:
        table = csv.writer(f, lineterminator='\n')
        table.writerow(['file','model','angle_rad','voltage_V','current_A','temp_C','net_Wh'])
        for mode, reports in [('fixed',base),('thermal',result)]:
            for row in reports[2:]:
                score = [row[k] for k in ['fitted_rad','voltage_rmse_V','current_rmse_A','winding_rmse_C','net_Wh']]
                table.writerow([row['trace'],mode,*score])
                print(mode, row['trace'], score)
    for row, fixed in zip(result[2:], base[2:]):
        for key in ['fitted_rad','voltage_rmse_V','current_rmse_A','winding_rmse_C']:
            assert float(row[key]) < 1e-5 < float(fixed[key]), (key, row)
    power = np.genfromtxt(root/'fit/power_2.csv',delimiter=',',names=True)
    assert np.any(power['pack_W'] < 0) and np.any(power['pack_W'] > 0)
    np.testing.assert_allclose(power['bus_V'],held[:-1,-2],atol=1e-5)
    np.testing.assert_allclose(power['bus_A'],held[:-1,-1],atol=1e-5)
    np.testing.assert_allclose(power['bus_V']*power['bus_A'],power['pack_W'],atol=1e-9)
    delivered = power['aux_W'].copy()
    for j in range(2):
        for label in ('shaft_W','copper_W','drive_loss_W'):
            delivered += power[f'm{j}_{label}']
        assert np.all(abs(power[f'm{j}_current_A']) <= power[f'm{j}_limit_A']+1e-9)
        assert np.any(abs(power[f'm{j}_current_A']) > power[f'm{j}_limit_A']-1e-8)
    np.testing.assert_allclose(delivered,power['pack_W'],atol=1e-9)
    np.testing.assert_allclose(float(result[2]['net_Wh']),sum(power['pack_W'])*DT/3600,rtol=1e-8)
    np.testing.assert_allclose(float(result[2]['end_soc']),held[-1,8],atol=1e-7)
    # No future observed power state is allowed to affect a full rollout.
    hidden = held.astype(object)
    hidden[1:,8:] = '?'
    np.savetxt(root/'hidden.csv',hidden,delimiter=',',fmt='%s')
    replay = ['--replay','--power','fit/power.txt','--out','replay','fit/fitted.mjb']
    pred = run(*replay,'hidden.csv')[0]
    assert pred['voltage_rmse_V'] != '' and pred['winding_rmse_C'] == ''
    assert float(pred['fitted_rad']) < 1e-5
    saved = np.genfromtxt(root/'replay/power_0.csv',delimiter=',',names=True)
    for key in power.dtype.names:
        np.testing.assert_allclose(saved[key],power[key],atol=1e-9)
    # Change only right-hand load; left-hand voltage and torque must change.
    probe = held[:3].copy()
    probe[:, 3:5] = 0
    probe[:, 5:7] = [.2, 0]
    for load in [0, 10]:
        probe[:, 6] = load
        np.savetxt(root/f'probe{load}.csv',probe,delimiter=',')
    run(*replay,'probe0.csv','probe10.csv')
    low, high = [read(root/f'replay/power_{i}.csv')[0] for i in range(2)]
    for key in ['bus_V','m0_torque_Nm']:
        print("load step", key, low[key], high[key])
        assert float(low[key]) > float(high[key])
    # Impossible power, uninitialized states, out-of-range command.
    for col, value in [(8,1.2),(5,1.3),(9,-300),(4,3000)]:
        bad=probe.copy()
        bad[0,col]=value
        np.savetxt(root/'bad.csv',bad,delimiter=',')
        run(*replay,'bad.csv', reject=True)
    run('--params',EX/'params.txt',*traces,reject=True)
    print("Energy accounting, regen, thermal limits, cross-drive coupling and blind replay passed")


    # Verify filtered velocity servo compatibility with the existing fixture.
    wheel = EX.parents[1]/'examples'/'wheels.xml'
    servo = (root/'fit/power.txt').read_text().replace('L motor_0.csv duty', 'left_velocity motor_0.csv servo').replace('R motor_1.csv current','right_velocity motor_1.csv servo')
    (root/'fit/servo.txt').write_text(servo)
    # q,dq,u,act in MuJoCo order. The requested motor torque is kv*(act-dq).
    obs = [[i*.006, 0,0, .6,-.3, 1,-1, 2,-2, 25,.6,25,0,25,25,25,25,'?','?'] for i in range(5)]
    with (root/'velocity.csv').open('w',newline='') as f:
        csv.writer(f).writerows(obs)
    run('--power','fit/servo.txt','--replay',wheel,'velocity.csv','--out','servo')
    filtered = np.genfromtxt(root/'servo/power_0.csv', delimiter=',', names=True)
    assert len(filtered)==12
    np.testing.assert_allclose(filtered['m0_torque_Nm'][0], .52*(2-.6))
    act = 1+math.exp(-.002/.016)
    expected = .52*(act-filtered['m0_speed_rad_s'][1])*(1-.0011*(filtered['m0_winding_C'][1]-25))
    np.testing.assert_allclose(filtered['m0_torque_Nm'][1], expected, atol=1e-10)
    # Recover a separate housing delay from a deliberately wrong initial lag.
    (root/'lag.params').write_text('case_lag L 1 15\n')
    adjusted = (root/'fit/power.txt').read_text().replace(" 95 5 ", " 95 8 ")
    (root/'fit/lag.txt').write_text(adjusted)
    run('--power','fit/lag.txt','--params','lag.params','--out','lag','--thermal','.2',
        '--window','1',EX/'robot.xml','cold.csv','hot.csv')
    np.testing.assert_allclose(float(read(root/'lag/fit.csv')[0]['fitted']),5.,atol=1e-4)
    run('--power','fit/lag.txt','--params','lag.params','--out','lag','--thermal','.2',
        EX/'robot.xml','hidden.csv','hot.csv', reject=True)
    # Overwriting any input profile must fail before fitting.
    run('--power','fit/power.txt','--out','fit',*traces,reject=True)
    assert float(result[2]['power_rmse_W']) < 1e-6
    assert abs(float(result[2]['net_Wh'])-float(result[2]['measured_net_Wh'])) < 1e-7
    assert pred['measured_net_Wh'] == ''

    # Different random errors on every measured channel and mild unmodelled
    # drive asymmetry in held-out runs. Controls and ambient are known.
    rng = np.random.default_rng(815)
    for name in ('cold','warm','hot','light'):
        data=np.loadtxt(root/(name+'.csv'),delimiter=',')
        data[:,1:5]+=rng.normal(size=(len(data),4))*[.002,.002,.02,.02]
        data[:,11:15]+=rng.normal(size=(len(data),4))*.08
        data[:,-2:]+=rng.normal(size=(len(data),2))*[.012,.035]
        if name in ('hot','light'):
            data[:,5]*=.995  # duty calibration error
        np.savetxt(root/('noisy_'+name+'.csv'),data,delimiter=',')
    trial = ['--train','noisy_warm.csv',*fit[4:],'--huber','.02', EX/'robot.xml',
             'noisy_cold.csv','noisy_hot.csv','noisy_light.csv']
    runs=[]
    with (root/'noisy.csv').open('w',newline='') as f:
        table=csv.writer(f,lineterminator='\n')
        table.writerow(['trace','model','angle_rad','V_rmse','A_rmse','power_rmse_W',
                        'winding_rmse_C','net_Wh','measured_net_Wh'])
        for label, prof, params in [('fixed','fixed.txt','fixed.params'),('thermal',EX/'power.txt',EX/'params.txt')]:
            rows=run('--power',prof,'--params',params,'--out','noisy_'+label,*trial)
            runs.append(rows[2:])
            for r in rows[2:]:
                scores=[r[key] for key in ('fitted_rad','voltage_rmse_V','current_rmse_A',
                                           'power_rmse_W','winding_rmse_C','net_Wh','measured_net_Wh')]
                table.writerow([r['trace'],label,*scores])
                print(label,r['trace'],scores)
    for b,t in zip(*runs):
        assert float(t['fitted_rad']) < float(b['fitted_rad'])
    assert float(runs[1][0]['power_rmse_W']) < float(runs[0][0]['power_rmse_W'])


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe",type=Path)
    parser.add_argument("--save",type=Path)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        root=args.save or Path(tmp)
        root.mkdir(exist_ok=True,parents=True)
        test(args.exe.resolve(),root.resolve())
