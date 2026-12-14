# 把持续辨识结果用于 ONNX 部署

目标是让同一套策略能使用每台机器自己的校准值，并能解释哪些数据改变了策略输入。参考 [RAI Institute 的 Exploy](https://github.com/rai-opensource/exploy/tree/a02905cf173077023e849267115efab8c9b1e620)，保留原策略的观测计算、动作处理、关节顺序、控制频率及记忆接口。[打包器](pack.py) 接受普通 ONNX 或 Exploy 导出的模型。[C++17 运行时](runtime.hpp) 只依赖 ONNX Runtime，支持离线回放和集成到已有的状态读取循环。

**只有经验证的陀螺仪零偏进入策略输入。** 电机响应、负载和能耗模型各自以原采样频率计算预测值。它们只输出诊断结果，不改变动作、增益或电流限幅。策略文件和参数版本在启动时固定，运行时不读取 SQLite，也没有硬件写入接口。

| 图 | 输入 | 输出和时间约定 |
|---|---|---|
| `policy.onnx` | 原策略全部输入。指定的角速度必须是同一坐标系的未校正 rad/s | 归一化之前按轴扣零偏。输入、输出名称和形状保持原样。缺少校准值的轴保持不变 |
| `gyro.onnx` | 只在不传策略且已有零偏时生成。输入 gyro 为三轴原始角速度 | corrected 为三轴校正值。与策略内校正二选一 |
| `speed-*.onnx` | 该轴实际速度指令 command | 从静止开始。根据死区、增益、含小数采样间隔的延迟和一阶响应，输出下一拍的 speed 和累计 relative_q |
| `current-*.onnx` | 电流请求 command、实测 measured_current，单位 A | 首帧用实测值初始化，后续只用请求预测下一拍 current |
| `iq-*.onnx`、`tau_est-*.onnx`、`motor_A-*.onnx` | q、feedback 和温度模型需要的 temp，均为连续 N+1 帧。默认 N=20 | 同一窗口加权预测 prediction、加权实测 measured、有效标志 valid。只在 valid=1 时比较。力矩估计和反馈电流分别保留原单位 |
| `energy-pack.onnx` | 各轴角速度、带符号电流或指令，按训练配置选择温度 | 整包功率 model_W，按训练时的 5 秒窗口评估。训练需要整包参考，预测阶段不需要 BMS。逐帧峰值未标定 |

没有对应模型就跳过该图。温度沿用原探头含义，不能当作绕组温度。没有额外力矩、加速度或轮载传感器要求。负载图在窗口内对展开后的编码器角度做差分。相邻窗口共享端点，先在双精度下减去窗口初始角再转 float32。温度可沿用训练时最多 1 秒的因果保持。能耗拟合若使用轮角差分，部署时也用同一阶后向差分并按原顺序输入。能耗模型的训练特征范围见清单 `windows`，需由调用方按窗口判断外推。

## 构建

在仓库根目录执行。选择与机器架构相符的 [ONNX Runtime C++ SDK](https://onnxruntime.ai/docs/get-started/with-cpp.html)，将 ORT_ROOT 设为含 include 和 lib 的目录。本次在 macOS arm64 使用 1.32.0。Python 打包和验证需要单独安装依赖。现有辨识工具默认无需 ONNX。

```sh
python3.13 -m venv .venv-ort
source .venv-ort/bin/activate
python -m pip install -r deploy/requirements.txt
export ORT_ROOT=/path/to/onnxruntime
cmake -S . -B build/ort -DWITH_MUJOCO=OFF -DWITH_ONNX=ON \
  -DORT_ROOT="$ORT_ROOT" -DPython3_EXECUTABLE="$(command -v python)" -DCMAKE_BUILD_TYPE=Release
cmake --build build/ort -j 4
ctest --test-dir build/ort --output-on-failure
```

## 训练记录到部署包

先按[日常日志说明](../onboard/DAILY.md)处理不同任务，使用 `status` 查看机器人编号、可用通道与版本。下面使用合成示例，名称 `demo` 和版本 2 仅用于跑通流程。目录要选新路径。

```sh
python onboard/test_daily.py build/ort --save data/deploy-demo
python onboard/daily.py --robot demo --bin build/ort watch data/deploy-demo/inbox --once
python onboard/daily.py --robot demo export data/snapshot-v2 --version 2
python deploy/pack.py --snapshot data/snapshot-v2 --robot demo --version 2 \
  --gyro-hz 100 --out data/observers-v2
```

`--gyro-hz` 指单独使用陀螺校正图时的实际调用频率。打包策略时不用它。旧版快照缺少文件摘要，请从库中重新导出。旧能耗记录若缺少训练周期，需要由带周期记录的新辨识版本生成。部署包中的 `deployment.json` 记录原策略 SHA-256、快照摘要、每个模型文件的摘要、角色、输入输出、调用周期和零偏映射。摘要用于发现意外改动，不是数字签名。

**已有策略时先看原始输入定义。** Exploy 示例明确选用 `sensor.imu.*.ang_vel_b_rt_w_in_b`。其他物体或基座角速度可能在不同的坐标系中，不能按名字猜测。普通策略若使用 `obs[1,N]`，要核对训练和部署两端的特征顺序。例如下列命令只适用于已证实前三列是 XYZ 原始 rad/s、策略频率为 50 Hz 的模型。

```sh
python deploy/pack.py --snapshot data/snapshot-v2 --robot demo --version 2 \
  --policy original.onnx --gyro obs --xyz 0 1 2 --hz 50 --out data/policy-v2
```

打包器不覆盖输入文件或已有部署目录。它会检查参数库导出的摘要和验收结果，并拒绝重复封装。调用方仍须确认原图与该机器匹配，传入的角速度未经其他环节校正，传感器、方向、单位和预处理顺序与日志一致。已归一化或堆叠多帧的角速度不适用单组三轴映射。没有合格的零偏时可仅导出独立诊断图。更新或回退时从原始策略和指定参数版本重新生成新目录，保留原版本以便恢复。

## 用 RAI 的 G1 示例复核

使用 [Exploy mjlab 示例](https://github.com/rai-opensource/exploy/blob/a02905cf173077023e849267115efab8c9b1e620/examples/exporter_scripts/mjlab/export_mjlab.py) 的初始化策略，未加载训练权重。固定版本的 Exploy 在 mjlab 1.6.1 上直接读取了未追踪的 `joint_pos_biased`，第一次原始校验出现关节位置不一致。[适配脚本](exploy_g1.py) 在本进程用已追踪的关节位置加上原编码器偏置，保留上游两轮检查并捕获验证帧。源仓库文件不变。

```sh
python -m pip install -r mjlab_tests/requirements.txt onnxscript rsl-rl-lib==5.4.2
git clone https://github.com/rai-opensource/exploy.git data/exploy
git -C data/exploy checkout a02905cf173077023e849267115efab8c9b1e620
python deploy/exploy_g1.py data/exploy data/g1-run
base=data/g1-run/exporter_tests/test_export.onnx
python deploy/pack.py --snapshot data/snapshot-v2 --robot demo --version 2 \
  --policy "$base" --gyro sensor.imu.robot_imu_ang_vel.ang_vel_b_rt_w_in_b --out data/g1-bundle
python deploy/verify.py "$base" data/g1-bundle data/g1-run/g1.npz data/g1-check \
  --inject 0 0 0.015 --replay build/ort/sysid_replay
```

这次本机运行得到 2 段、共 133 帧，策略频率 50 Hz。将 Z 轴人为增加 0.015 rad/s，用另一组双轮合成日志辨识的 0.015175 rad/s 做抵消。这里借用不同来源的测试数据检验数值路径，并未测量 G1。不能把示例参数用于硬件。

| 相对无偏策略回放的 RMSE | 注入偏置后 | 图内校正后 |
|---|---:|---:|
| 策略动作数值 | 0.00015650 | 0.0000018264 |
| 关节位置目标（rad） | 0.00006562 | 0.000000766 |

原图加外部校正与新图直接接收带偏输入的 8 路输出逐值一致。C++ 回放与 Python ONNX Runtime 的最大绝对差为 0。测试期间每条分支独立更新策略记忆，物理状态沿用已记录轨迹，不能据此推断行走质量、平衡能力或真机安全性。

## 集成到现有 C++ 循环

链接 CMake 接口目标 `sysid_runtime`，包含 `runtime.hpp`。每个机器人、每个模型使用单独的 `sysid::Runtime`。构造时传入模型路径、机器人编号、版本字符串。读取 `role()` 和 `channel()`，按 `inputs()` 的名称和长度绑定传感器，按 `outputs()` 读取输出。每次调用 `step(time_seconds, observations)`，返回缓存仅在下一次调用前有效。不要把预测轮速当作轮速指令，也不要将策略原始动作与处理过的关节目标重复缩放。此处不实现设备总线、动作限幅或实时调度。

运行时支持固定形状、首维为 1 的 float32 张量，以及 Exploy 的 int32 计数和模式。自动将成对的 `memory.*.out` 送回下一拍的 `memory.*.in`。新任务用 `reset()` 清零，若原策略要求非零初值，则用 `reset(initial_memory)`。时间戳按采样时间提供，周期误差超过 5%、非有限值、状态不配对或机器人编号和版本错误时抛出异常。上层应停止使用该次结果。版本校验不代替设备、关节顺序和坐标系核对。

[回放验证器](verify.py) 接受含同名输入数组的 NPZ，额外首维为帧序号，`episode_start` 为布尔数组。额外同名输出可用于核对原图。以下是对上面首段输入的单独复测。表头为 `time` 后跟每个张量展平的 `名称[0]`、`名称[1]` 等，严格匹配图顺序。初始记忆文件不含时间列。

```sh
build/ort/sysid_replay data/g1-bundle/policy.onnx demo 2 \
  data/g1-check/episode-0.csv data/g1-check/initial-0.csv > data/g1-targets.csv
```
