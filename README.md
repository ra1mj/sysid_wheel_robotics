# Wheel Robotics SysID

**用机器人已有的日志辨识动力学参数、校准 IMU，并用另一段运动验证结果。**

[English](README.en.md) · [车载日志格式](onboard/README.md) · [IMU 校准](imu/README.md) · [MuJoCo 辨识](src/README.md) · [mjlab 五机型](mjlab_tests/README.md) · [性能实测](PERFORMANCE.md) · [BSD-3-Clause](LICENSE)

只记录了电机指令和编码器角度，也能估计轮速响应的延迟、时间常数、增益和死区。如果还能读到陀螺仪、电流、温度或电池管理系统（BMS）的数据，就能进一步分析左右轮差异、热机后的摩擦变化和整车耗电量。

13 个命令行工具用 C++17 做离线计算。Python 负责整理日志、生成示例和汇总报告。工具读取文件，不连接电机，也不向机器人发送指令。

## 部署到 ONNX

[ONNX 部署与 C++ 回放](deploy/README.md) 将验收过的陀螺仪零偏放在策略观测归一化之前，保留原策略输入、输出和记忆接口。轮速、电流、温度相关负载与整包功率模型独立运行，仅做预测。支持 RAI Exploy 导出图和显式指定角速度下标的普通策略图。附 mjlab G1 两轮数值验证，未连接真机。构建选项 `WITH_ONNX` 默认关闭。

## 用日常工作日志自动更新参数

[持续辨识与版本管理](onboard/DAILY.md) 按机器人编号维护本地参数库。每趟任务结束后，程序自动选取有效运动和静止段。新旧参数在同一份独立记录上比较，默认误差降低超过 5% 且通过通道检查才更新。支持逐轴保留、查看历史、导出和回退。只更新离线模型，不向控制器写参数。

完成下方构建后，把已写完的任务 CSV 按时间顺序放入单台机器人的目录。每份文件先写成 `*.part` 再改名成 `*.csv`。首次导入会等待下一段独立数据。去掉 `--once` 即可持续监听。

```sh
mkdir -p data/inbox/robot-01
python3 onboard/daily.py --robot robot-01 --bin build/sensors watch data/inbox/robot-01 --once
python3 onboard/daily.py --robot robot-01 report
```

## 先跑一个双轮示例

需要 Git、CMake 3.18+、支持浮点 `std::from_chars` 和 `std::to_chars` 的 C++17 标准库，以及 Python 3。这个示例只用 Python 标准库，克隆后可离线运行，无需机器人、MuJoCo 或自备日志。以下命令使用 macOS 或 Linux 风格的 shell。

```sh
git clone https://github.com/ra1mj/sysid_wheel_robotics.git
cd sysid_wheel_robotics
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
python3 onboard/test_suite.py build/sensors --save data/demo
```

脚本生成 90 秒训练记录和 60 秒独立验证记录，并在移除部分信号后重复辨识。打开 `data/demo/run/report.md`，或直接读[示例报告](onboard/report.md)。再次运行请换一个新的 `--save` 目录。

**怎样判断拟合是否有用？** 看模型能否预测没见过的换向过程。下图取自合成验证段的前 8 秒。橙色虚线只拟合比例增益，绿色曲线还考虑了延迟、死区和一阶响应，圆点是由模拟编码器计算的窗口平均速度。

![左轮换向时，包含延迟的一阶响应比纯增益模型更接近模拟编码器读数](onboard/wheel-response.svg)

| 合成验证段 | 纯增益模型 RMSE | 动态模型 RMSE | 辨识延迟 | 时间常数 |
|---|---:|---:|---:|---:|
| 左轮 | 1.8342 rad/s | 0.00632 rad/s | 40.0 ms | 160 ms |
| 右轮 | 1.8148 rad/s | 0.00626 rad/s | 40.0 ms | 180 ms |

这组实验的两轮延迟均设为 40 ms。结果说明算法能在这组带量化误差的合成数据中恢复已知参数。实车精度需要单独验证。

## 换成自己的日志

准备两次独立运行的 CSV。第一段包含不同速度、加减速和正反向运动，第二段改变顺序和节奏。下方是双轮最小表头，时间用秒，轮角用展开后的累计弧度，指令沿用控制器的单位。两段的控制模式、正方向和单位应一致。

```csv
time,u:left,q:left,u:right,q:right
```

```sh
python3 onboard/run.py train.csv test.csv --bin build/sensors --out data/my_run
```

还没有自己的数据时，可把两个文件名换成 `data/demo/train_minimal.csv` 和 `data/demo/test_minimal.csv`。输出目录须为空。先读 `report.md` 的验证误差与警告，再看 `speed_response_model.csv` 的参数。某项辨识失败时，其他任务仍会运行，错误保存在对应的 `.log` 中。

- [完整模板](onboard/template.csv) 展示可选列。没有的通道直接省略，低频温度或 BMS 未更新时填 `?`。模板只有三行示意数据，不能用来拟合。
- [厂商字段映射](onboard/README.md#直接使用厂商反馈) 支持已解码 CSV 的 `--source unitree`、`odrive` 和 `xm430`。宇树的 `tau_est` 是力矩估计，ODrive 的 `Iq_Measured` 是反馈电流。两者都不能直接当作整包电流。
- [示例结果解读](onboard/README.md#每个结果能说明什么) 说明如何判断外推、参数符号异常和验证误差增大。不要只凭训练误差更新机器人参数。

## 按现有信号选工具

| 手上有什么 | 想知道什么 | 工具 |
|---|---|---|
| 指令与编码器或实际电流 | 响应慢多少，有没有死区 | [`response_id`](response/README.md) |
| 轮角、带符号的 Iq，可选驱动器温度 | 惯量与摩擦对应多少电流，冷机与热机差多少 | [`current_id`](onboard/README.md) |
| 差速轮角与车身垂直轴角速度 | 左右轮半径比、陀螺零偏、信号时延 | [`gyro_drive_id`](drive/gyro/README.md) |
| 轮角与独立平面位姿 | 差速、麦克纳姆或三轮全向底盘的几何参数 | [`drive_id`](drive/README.md) |
| 六轴 IMU 记录 | [手动翻转自校准](imu/SELF.md)、已知姿态校准、温漂与轴间耦合 | [`imu_id`](imu/README.md) |
| 多方向静止均值或长静置记录 | 加速度计椭球校正或六轴 Allan 偏差 | [`imu_ellipsoid`](imu/ELLIPSOID.md) · [`imu_noise`](imu/NOISE.md) |
| 角度、速度和有符号力矩 | 独立关节的惯量、阻尼、干摩擦及重力项 | [`torque_id`](torque/README.md) |
| 轮速、驱动器数据和低频 BMS 记录 | 整车窗口功率和净耗电量 | [`onboard_energy_id`](onboard_energy/README.md) |
| 电池或电机的电气和温度记录 | 内阻、极化、绕组电阻、电机常数、热容和散热 | [`battery_id`](power/battery/README.md) · [`motor_id`](power/motor/README.md) |
| 传感器读数、局部温度和独立参考 | 零偏、增益、热滞后和编码器周期误差 | [`sensor_temp_id`](sensor_temp/README.md) |
| MuJoCo 模型、控制与状态日志 | 多关节动力学、质量比例、执行器增益及[电热耦合](power/README.md) | [`sysid`](src/README.md) |

**读结果时先检查三个尺度**

- 缺少力矩常数时，电流回归只能给出相对于力矩常数的系数。
- 没有长度参考时，轮角和陀螺仪只能确定几何比例。
- 没有整包电量或功率参考时，车载日志入口会跳过绝对 Wh 标定。

## 公开数据验证

下表比较留出记录上的均方根误差（RMSE），越小越好。各行使用不同的参考模型和测试条件。

| 数据与验证方法 | 对照 → 拟合 | 如何理解 |
|---|---|---|
| [Go2](GO2.md) 每次用一段训练，另三段评分 | 关节角 0.011586 → 0.005879 rad | 相对统一初值降低 49.25%。上游已标定模型为 0.005824 rad，仍略好 |
| [Pegasus](pegasus/README.md) 前三段训练，后三段更快的运动评分 | 关节角 0.012051 → 0.009947 rad | 相对上游参数降低 17.46%，第 5 段角速度误差略升 |
| [Ferraris IMU](imu/README.md) 五次未用于拟合的翻转 | 终点倾角 1.891° → 0.761° | 检验重力方向，无法验证绝对航向 |
| [LG HG2 单体电芯](power/battery/README.md) 同一 RC 模型加入温度项 | 10 ℃ 下端电压 48.06 → 20.08 mV，40 ℃ 下 36.42 → 17.36 mV | 两条 HWFET 记录改善，25 ℃ US06 未改善 |

四足实验采用固定基座回放，上游模型的原始训练划分未知。电芯结果来自单体记录。整车电热耦合和厂商字段导入另有合成测试，尚未用同一台实体机器人的完整日志验证。

## 五机型 mjlab 仿真

[跨机型实验](mjlab_tests/README.md) 使用 PiPER、OpenArm V1、宇树 G1、Gento Luna 和 Galbot One Golf 的公开模型。mjlab 在 CPU 上生成角度和控制记录，C++ 程序只拟合每台选定的三个关节附加惯量，再把结果放回 mjlab 验证。另有 G1 站立摆臂、Luna 与 Galbot 轮臂联动的接地测试。

在 **12 位模拟编码器**的 Galbot 用例中，同样三段训练记录，普通 LM 的最差参数相对误差为 46.26%，混合搜索加刻度区间损失后为 1.21%。两者对量化角度的预测误差却很接近。仅凭轨迹拟合良好，无法证明物理参数准确。详见[六种配置的对照](mjlab_tests/identification.csv)和[逐关节结果](mjlab_tests/parameters_by_axis.csv)。

![五台机器人附加惯量辨识与轮臂接地仿真](mjlab_tests/summary.png)

mjlab 实验使用独立虚拟环境，首次运行会下载校验模型。按下面的步骤构建原生程序后，再按[仿真说明](mjlab_tests/README.md#复现)安装可选依赖。

## 可选的 MuJoCo 构建与测试

完整构建已在 macOS arm64、AppleClang、Python 3.13 和 MuJoCo 3.5.0 上验证。下面从仓库根目录执行。若系统的 `python3` 已指向合适的解释器，可用它创建虚拟环境。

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

完整构建有 21 组离线测试。关闭 MuJoCo 时有 17 组，运行全部测试仍需 Python 和 NumPy。若 CTest 只找到一项，请检查 CMake 选中的 Python 解释器。另见[双轮模型拟合与回放](src/README.md)、[三种仿真机构](examples/README.md)和[性能对比](PERFORMANCE.md)。

<details>
<summary>复现公开记录实验</summary>

首次运行需要联网。脚本按固定版本的 Git blob 哈希或 SHA-256 校验下载，将数据缓存到 `data/`。`verify.py` 会重新生成根目录的 `cross_validation.csv`。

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

## 贡献与许可

欢迎通过 [Issues](https://github.com/ra1mj/sysid_wheel_robotics/issues) 提交可复现的问题。请附上编译器版本、运行命令、CSV 表头、单位和脱敏后的最小样例。新增模型或优化算法时，请同时提供独立验证记录或可复现的测试生成器。

本项目采用 [BSD-3-Clause](LICENSE)，保留 IIT DLS Lab 的版权及许可声明。Go2 模型和固定基座辨识流程源自 [sim2real-robot-identification](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448)。第三方原始数据由脚本按需下载，使用前请查看各数据源的许可。
