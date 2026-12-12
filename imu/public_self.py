"""Replay public IMU-TK Xsens data without a turntable or labeled intervals."""
import argparse
import base64
import csv
import hashlib
import http.client
import json
from pathlib import Path
import subprocess
import urllib.request

REPO = 'Kyle-ak/imu_tk'
REV = '7780270fb9a227c79323199303f23989e689a89d'
HASHES = {'acc': '18b571a378e83f9d9e8279443d18119d532c22b0',
          'gyro': 'd7b5c6228ebb64eea3077ce66d0717ad76d799f9'}


def verified(folder, key):
    path = folder/(key+'.mat')
    sha = HASHES[key]

    def valid(data):
        return hashlib.sha1(b'blob %d\0' % len(data) + data).hexdigest() == sha

    if path.exists():
        if not valid(path.read_bytes()):
            raise ValueError(f'Invalid cached IMU-TK file: {path}')
        return path
    for url in [f'https://raw.githubusercontent.com/{REPO}/{REV}/bin/test_data/xsens_{key}.mat',
                f'https://api.github.com/repos/{REPO}/git/blobs/{sha}']:
        try:
            with urllib.request.urlopen(url, timeout=90) as result:
                data = result.read()
            if 'api.github.com' in url:
                data = base64.b64decode(json.loads(data)['content'])
            if valid(data):
                path.write_bytes(data)
                return path
        except (OSError, ValueError, KeyError, http.client.HTTPException) as err:
            print(err)
    raise RuntimeError(f'Cannot retrieve verified input {path}')


def convert(folder):
    acc, gyro = [verified(folder, key) for key in HASHES]
    with gyro.open() as f:
        # Initial coarse centering uses only the first 10 s of training.
        initial = [list(map(float, next(f).split()))[1:] for _ in range(1000)]
    offset = [sum(col)/len(col) for col in zip(*initial)]
    print("Gyro starting offsets in counts", offset)
    with acc.open() as a, gyro.open() as w:
        for split, n in [('train', 35000), ('test', 16175)]:
            with (folder/(split+'.csv')).open('w', newline='') as out:
                writer = csv.writer(out, lineterminator='\n')
                writer.writerow('time,ax,ay,az,gx,gy,gz'.split(','))
                for _ in range(n):
                    t, *x = map(float, next(a).split())
                    u, *y = map(float, next(w).split())
                    if t != u:
                        raise ValueError("timestamp mismatch")
                    writer.writerow([t, *[(v-32768)*.0025 for v in x],
                                     *[(v-b)/6258 for v, b in zip(y, offset)]])


def verify(folder, imu, ellipsoid):
    folder.mkdir(parents=True, exist_ok=True)
    convert(folder)

    def run(*cmd):
        return subprocess.check_output(cmd, cwd=folder, text=True)

    for split in ('train', 'test'):
        run(imu, 'detect', split+'.csv', split+'_means.csv')
    log = run(ellipsoid, 'fit', 'train_means.csv', 'test_means.csv', 'ell.csv', '9.81744')
    print(log)
    (folder/'acc_scores.csv').write_text(log)
    for split in ('train', 'test'):
        run(ellipsoid, 'apply', 'ell.csv', split+'.csv', split+'_cal.csv')
    log = run(imu, 'self', 'train_cal.csv', 'test_cal.csv', 'gyro_profile.csv')
    print(log)
    (folder/'gyro_scores.csv').write_text(log)
    run(imu, 'apply', 'gyro_profile.csv', 'test_cal.csv', 'corrected.csv')
    report = list(csv.DictReader(log.splitlines()))[-1]
    if report['split'] != 'test' or not float(report['corrected_rmse_deg']) < 5:
        raise AssertionError(report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('imu', type=Path)
    parser.add_argument('ellipsoid', type=Path)
    parser.add_argument('--data', type=Path, default=Path('data/imu_self'))
    args = parser.parse_args()
    verify(args.data, args.imu.resolve(), args.ellipsoid.resolve())
