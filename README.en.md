# Wheel Robotics SysID

**Identify robot dynamics and calibrate IMUs from onboard logs. Check the result on a second run.**

[简体中文](README.md) · [Log format](onboard/README.md) · [IMU](imu/README.md) · [MuJoCo](src/README.md) · [mjlab experiments](mjlab_tests/README.md) · [Benchmarks](PERFORMANCE.md) · [BSD-3-Clause](LICENSE)

Start with a command and an encoder angle to estimate delay, time constant, gain and dead zone. Add a gyro to compare the two wheels, signed current and local temperature to study changes in friction, or battery telemetry to estimate energy use.

The 13 command-line tools do their numerical work in C++17. Python scripts prepare datasets, run experiments and assemble reports. The tools work offline on files and never send commands to a robot. The detailed module guides and generated Markdown reports are in Chinese. CLI options, CSV headers and model parameters are in English.

## ONNX deployment

The optional [ONNX packager and C++17 runtime](deploy/README.md) apply accepted gyro biases before policy normalization and export separate response, load and power predictors. They preserve the policy interface and Exploy memory feedback. The included mjlab G1 example uses an untrained policy and an injected bias to test numerical equivalence. Build with `WITH_ONNX=ON` and an ONNX Runtime SDK. Hardware settings are untouched.

## Learn from completed work shifts

[Continuous identification and versioning](onboard/DAILY.md) keeps a local SQLite registry per robot. After building the tools, put each independent run in its own time-ordered CSV. Write a temporary file and rename it to `*.csv` once closed. The first usable recording supplies training data. On the next one, a candidate must reduce RMSE by more than 5% against both a baseline and the current model when available. Per-channel checks can reject an update. The registry supports history, export and rollback. Hardware settings remain unchanged.

```sh
mkdir -p data/inbox/robot-01
python3 onboard/daily.py --robot robot-01 --bin build/sensors watch data/inbox/robot-01 --once
python3 onboard/daily.py --robot robot-01 status
```

Omit `--once` to monitor the folder. The workflow uses existing telemetry. It skips pack energy calibration without pack measurements and gyro calibration without repeated stationary intervals.

## Run the two-wheel example

You need Git, CMake 3.18+, a C++17 standard library with floating-point `std::from_chars` and `std::to_chars`, and Python 3. After cloning, this example runs offline with the Python standard library. It needs no hardware, simulator or existing logs. The commands use a Unix shell.

```sh
git clone https://github.com/ra1mj/sysid_wheel_robotics.git
cd sysid_wheel_robotics
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
python3 onboard/test_suite.py build/sensors --save data/demo
```

The script generates 90 seconds of training data and a separate 60-second test run, then repeats the analysis with fewer channels. Open `data/demo/run/report.md` or inspect `data/demo/run/speed_response.csv`. Choose a fresh `--save` directory for each run.

The plot shows the first eight seconds of the **synthetic test run**. A gain-only model turns too early. The fitted model tracks the simulated encoder's window-averaged speed through the reversals.

![Left wheel speed during reversals on the synthetic test run](onboard/wheel-response.svg)

| Test channel | Gain-only RMSE | Fitted RMSE | Estimated delay | Time constant |
|---|---:|---:|---:|---:|
| Left wheel | 1.8342 rad/s | 0.00632 rad/s | 40.0 ms | 160 ms |
| Right wheel | 1.8148 rad/s | 0.00626 rad/s | 40.0 ms | 180 ms |

The generator imposes a 40 ms delay on both wheels. This checks parameter recovery under known conditions. Performance on hardware depends on your controller, sensors and operating conditions.

## Use your own logs

Record two separate runs. Vary speed, acceleration and direction in the first run. Change the timing and sequence in the second. Use the same control mode, signs and units. Here is the minimum two-wheel header.

```csv
time,u:left,q:left,u:right,q:right
```

- `time` is strictly increasing time in seconds. `u` is the signed command. `q` is unwrapped output angle in radians, positive for forward motion.
- Optional `iq:left` and `iq:right` are signed torque-producing feedback currents in A. `temp:left` and `temp:right` are local temperatures in °C. Use `gz` for body yaw rate in rad/s, counterclockwise positive.
- For energy calibration, supply cumulative net discharged `wh`, or `ah,bus_V`, or `bus_V,bus_A` for the whole pack. Use `?` between sparse updates. Omit absent channels. The [CSV template](onboard/template.csv) is a schema example with too few rows for a fit.

```sh
python3 onboard/run.py train.csv test.csv --bin build/sensors --out data/my_run
```

To try that command after the demo, substitute `data/demo/train_minimal.csv` and `data/demo/test_minimal.csv`. The destination must be empty. Inspect the test errors in `report.md` and the parameters in `speed_response_model.csv`. A failed fit leaves a diagnostic `.log` and a nonzero exit code. The remaining tools can still produce their reports.

For decoded vendor CSV files use `--source unitree`, `--source odrive` or `--source xm430`. See [column names and unit conversions](onboard/README.md#直接使用厂商反馈). Unitree `tau_est` is a torque estimate. ODrive `Iq_Measured` is motor feedback. Neither is a pack-current measurement. These adapters have been tested with synthetic exports.

## Choose a tool

| Signals | Output | Tool |
|---|---|---|
| Command and encoder angle or current | Delay, dead zone, gain and first-order dynamics | [`response_id`](response/README.md) |
| Encoder angle and signed Iq, optionally temperature | Effective inertia and friction in current units, temperature dependence | [`current_id`](onboard/README.md) |
| Differential-drive wheel angles and gyro yaw rate | Wheel radius ratios, gyro bias and relative delay | [`gyro_drive_id`](drive/gyro/README.md) |
| Wheel angles and independent planar poses | Differential, mecanum or three-wheel omni geometry | [`drive_id`](drive/README.md) |
| Six-axis IMU | Bias, scale factors and cross-axis response, including [hand rotations without a turntable](imu/SELF.md) | [`imu_id`](imu/README.md) |
| Multiple static orientations or a long stationary recording | Accelerometer ellipsoid correction or overlapping Allan deviation | [`imu_ellipsoid`](imu/ELLIPSOID.md) · [`imu_noise`](imu/NOISE.md) |
| Angle, velocity and signed torque | Single-axis inertia, damping, friction and optional gravity terms | [`torque_id`](torque/README.md) |
| Drive signals and intermittent BMS readings | Window power and net pack energy | [`onboard_energy_id`](onboard_energy/README.md) |
| Battery or motor electrical and thermal logs | Resistance, polarization, motor constants, heat capacity and cooling | [`battery_id`](power/battery/README.md) · [`motor_id`](power/motor/README.md) |
| Sensor values, local temperature and a reference | Bias, gain, lag and cyclic encoder error | [`sensor_temp_id`](sensor_temp/README.md) |
| MuJoCo model with command and state logs | Joint dynamics, mass and actuator scales, optional [electrothermal simulation](power/README.md) | [`sysid`](src/README.md) |

An unknown torque constant leaves inertia and friction identifiable only as ratios. Wheel angles and gyro measurements need one independent length reference for metric dimensions. The onboard pipeline skips absolute energy calibration when there is no battery reference.

## Evidence from public recordings

All figures are root mean square errors on held-out samples. Each row has its own baseline.

| Experiment | Before → after | Interpretation |
|---|---|---|
| [Go2](GO2.md) · train on one recording, evaluate the other three, rotate the split | 0.011586 → 0.005879 rad | A 49.25% reduction from uniform initial values. The upstream calibrated model still scores slightly better at 0.005824 rad |
| [Pegasus](pegasus/README.md) · train on three records, test on three faster ones | 0.012051 → 0.009947 rad | A 17.46% improvement over the upstream model. Velocity error rose slightly on recording 5 |
| [Ferraris IMU](imu/README.md) · five held-out rotations | 1.891° → 0.761° | Endpoint tilt error within one session. Gravity cannot validate absolute heading |
| [LG HG2 cell](power/battery/README.md) · add temperature terms to a one-RC model | 48.06 → 20.08 mV at 10 °C and 36.42 → 17.36 mV at 40 °C | Both HWFET runs improved. The 25 °C US06 run did not |

The quadruped experiments use fixed-base replay. The original calibration split of the upstream XML files is unknown. A single-cell test cannot establish pack accuracy. The coupled electrical, thermal and mechanical model still needs validation with synchronized data from a physical robot.

## Five robots in mjlab

The [mjlab benchmark](mjlab_tests/README.md) runs PiPER, OpenArm V1, Unitree G1, Gento Luna and Galbot One Golf on the CPU. We perturb the armature of three joints per robot, fit the C++ model using only commands and quantized encoder angles from rest, then replay a separate frequency sweep in mjlab. We also test standing arm motion on G1 and simultaneous wheel and arm motion on Luna and Galbot with floating bases and ground contact.

![Three identification settings and base travel relative to an idle control](mjlab_tests/summary.png)

On the Galbot model with simulated 12-bit encoders, using the same three training sweeps, the maximum relative parameter error was 46.26% with ordinary LM and 1.21% with hybrid search and an encoder interval loss. Both fits scored similarly against the quantized angles. A low tracking error alone does not establish parameter accuracy. See the [30 simulation cases](mjlab_tests/identification.csv), [joint-level estimates](mjlab_tests/parameters_by_axis.csv) and [three contact tests](mjlab_tests/contact.csv).

Build the native executable as described below, then run the optional simulation in a separate environment to keep MuJoCo 3.11 isolated from the 3.5 native build. On first use, model preparation requires internet access. Luna needs bsdtar, unrar, 7zz or 7z. Add `--robots piper openarm` to run only the two arms.

```sh
python3.13 -m venv .venv-mjlab
.venv-mjlab/bin/python -m pip install -r mjlab_tests/requirements.txt
.venv-mjlab/bin/python -m mjlab_tests.run --out data/mjlab/benchmark
.venv-mjlab/bin/python -m mjlab_tests.plot data/mjlab/benchmark
```

## Optional MuJoCo build

Tested on macOS arm64 with AppleClang, Python 3.13 and MuJoCo 3.5.0. Run from the repository root.

```sh
python3.13 -m venv .venv
source .venv/bin/activate
python -m pip install numpy mujoco==3.5.0
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$(command -v python)" \
  -DMUJOCO_DIR="$(python -c 'import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)')"
cmake --build build -j 4
(cd build && ctest --output-on-failure)
```

The full suite has 21 offline tests. The build without MuJoCo has 17 tests and still needs Python and NumPy to run all of them. If CTest lists a single test, check the Python interpreter found by CMake.

### Identify a model and replay it

```sh
python examples/verify.py build/sysid --output data/examples
./build/sysid --velocity 0.02 --window 150 --out data/wheel_fit \
  examples/wheels.xml data/examples/wheels/train.csv data/examples/wheels/test.csv
./build/sysid --replay data/wheel_fit/fitted.mjb data/examples/wheels/test.csv
```

The first CSV after the model is the training record. Subsequent CSVs are for scoring. Use `--train extra.csv` to add training runs. The default headerless layout is `time, qpos[nq], qvel[nv], ctrl[nu], act[na]` in model order. With `--onboard`, named joint channels can replace the full layout for supported fixed-base models. Use `--from-rest` only for a known stationary start with zero filter states. Training may restart every `--window` samples. The final evaluation always runs through the entire recording from a single initial state.

The output directory contains `parameters.csv`, `fit.csv` and `fitted.mjb`. Check the estimated values, active bounds and local rank before accepting a fit. Use the same MuJoCo version to load the binary. Electrothermal replay also requires the exported `power.txt` and its profiles. The model's example thresholds are for simulation only. See the [solver reference](src/README.md) and [performance measurements](PERFORMANCE.md).

<details>
<summary>Reproduce public benchmarks</summary>

These scripts download and verify pinned files on first use and cache them under `data/`. Running `verify.py` regenerates `cross_validation.csv` in the repository root.

```sh
python imu/public.py build/imu_id
python imu/public_self.py build/imu_id build/imu_ellipsoid
python power/battery/public.py build/battery_id
python prepare.py
python onboard/go2.py build/sysid
python verify.py
python pegasus/verify.py build/sysid
```

</details>

## Contributing and license

For a reproducible [issue](https://github.com/ra1mj/sysid_wheel_robotics/issues), include compiler version, command, column names, units and a minimal sanitized log. Please include a held-out run or a reproducible test generator with new models.

Released under [BSD-3-Clause](LICENSE), retaining the IIT DLS Lab copyright and license notice. The Go2 model and fixed-base workflow derive from [sim2real-robot-identification](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448). Third-party datasets remain subject to their respective licenses.
