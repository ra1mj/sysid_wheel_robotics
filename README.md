# 机器人参数辨识与 IMU 校准 · C++17

按手里能测到的数据选择工具。十三个命令行程序的拟合、校正和误差评估均使用 C++17。Python 脚本用于准备公开数据、生成测试信号、独立回放和汇总报告。

## 优先使用车载信号

有电机指令、编码器、驱动器电流与温度、IMU，就从[车载日志指南](onboard/README.md)开始。无需为第一轮辨识添加仪器。按[列名模板](onboard/template.csv)准备两段日志，运行以下命令。Python 入口只用标准库，调用 C++ 程序，并根据可用通道生成[验证报告](onboard/report.md)。

```sh
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
python3 onboard/run.py train.csv test.csv --bin build/sensors --out data/my_run
```

没有力矩常数时给出以电流表示的等效动力学系数。没有整包电量参考时跳过绝对能耗。差速底盘没有长度参考时输出轮径与轮距比值。若有原始 IMU 记录，还可以使用[无转台手动翻转校准](imu/SELF.md)。

已有宇树 SDK、ODrive 或 XM430-W350 的反馈日志时，参见[厂商列名与单位](onboard/README.md#直接使用厂商反馈)。只使用实际能导出的字段。驱动器估算力矩、反馈电流、整包电流分别处理。

## 按可用信号选择工具

| 你有哪些数据 | 工具与文档 | 方法与输出 |
|---|---|---|
| 控制请求和编码器，或实际电流 | [response_id](response/README.md) | 延迟、死区、时间常数、增益及指令回放 |
| 轮角、实际带符号 Iq 和可选本地温度 | [current_id](onboard/README.md) | 电流域等效惯量、摩擦、零偏及温度变化 |
| 差速轮角和 IMU 竖直角速度 | [gyro_drive_id](drive/gyro/README.md) | 无外部定位标定偏航、时延、轮径比，可选一个长度参考 |
| 轮角、驱动器日志、BMS 累计电量或电压电流 | [onboard_energy_id](onboard_energy/README.md) | 用低频整包数据标定能耗，标定后无需电池读数即可预测 |
| 电池电压、电流、SOC、温度及环境温度 | [battery_id](power/battery/README.md) | 辨识开路电压、内阻、极化和热参数，预测端功率和能量 |
| 电机侧带载与冷却数据 | [motor_id](power/motor/README.md) | 温变电阻、反电动势和力矩常数、绕组热容和散热系数 |
| 传感器原始读数、局部温度、独立参考值 | [sensor_temp_id](sensor_temp/README.md) | 通道零偏、增益、热滞后、编码器周期误差及同步日志校正 |
| IMU 原始六轴记录，已知静止姿态或转角 | [imu_id](imu/README.md) | 自动检测静止段，六面与单轴转动标定，QR 与 Huber 重加权，校正矩阵、温漂、比力敏感性 |
| IMU 多方向静置，放置角度未知 | [imu_ellipsoid](imu/ELLIPSOID.md) | 鲁棒椭球拟合，估计加速度零偏和对称正定校正矩阵 |
| 长时间连续静置的 IMU 记录 | [imu_noise](imu/NOISE.md) | 六轴 Allan 偏差、白噪声筛查和静止统计 |
| 轮编码器与独立外部位姿 | [drive_id](drive/README.md) | 差速、X 型麦克纳姆或三轮全向运动学标定，估计各轮有效半径和转向几何参数 |
| 关节角度、速度、有符号力矩 | [torque_id](torque/README.md) | OLS、Huber IRLS、带遗忘因子的平方根 RLS，直接或积分回归，估计惯量、阻尼、干摩擦、偏置及可选重力项 |
| MuJoCo 模型、完整状态和控制日志 | [sysid](#mujoco-动力学辨识) | LM、差分进化及混合优化，可联合拟合多个关节、连杆质量比例与执行器响应比例 |

有独立力矩和外部参考位姿的机器人，还可验证绝对动力学参数及里程计平移精度。用同一组轮编码器积分出的里程计作参考会造成循环验证。

## 电机功率、电池和温度如何影响整机

[电热联合辨识指南](power/README.md) 介绍如何将电池、电机和传感器数据接入原来的动力学程序。使用 `sysid --power`，多个执行器通过同一母线互相影响，模型按物理步计算压降、制动回馈、温升、限流及温度相关摩擦。用 `--replay` 可在不重新拟合的情况下验证新记录。

![双轮带噪声合成测试的电功率、电压、温度和电流](power/overview.svg)

[LG HG2 公开单体实验](power/battery/README.md) 中，1-RC 模型加入温度项后，10 ℃ 和 40 ℃ HWFET 的端电压 RMSE 分别从 48.06 降到 20.08 mV、36.42 降到 17.36 mV。25 ℃ US06 没有改善。上图来自[合成双轮实验](power/results.csv)，尚未以真实整机日志验证。模型用于离线辨识，示例限值不能作为硬件保护参数。

## IMU 公开记录验证

[校准与验收指南](imu/README.md) 包含六面摆放、正反转、跨温度、留出数据和异常输入测试。公开 Ferraris 记录里，各面静止段后半段的平均比力向量 RMSE 从 0.9342 降至 0.0231 m/s²。五次未用于拟合的翻转中，陀螺积分的终点倾角 RMSE 从 1.891° 降到 0.761°。这是同一传感器同一场次的验证，无法验证绝对航向或跨设备精度。

![IMU 动态倾角测试](imu/tilt.svg)

## 编译与测试

需要 CMake 3.18+ 和支持浮点 std::from_chars、std::to_chars 的 C++17 标准库。以下命令在仓库根目录执行。只编译十二个不依赖仿真的工具时，无需安装 Python 或 MuJoCo。

```sh
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
./build/sensors/imu_id --help
python3 imu/public.py build/sensors/imu_id
```

最后一行是可选的联网复现实验，只用 Python 标准库。完整构建和测试已在 macOS arm64、AppleClang、Python 3.13 和 MuJoCo 3.5.0 运行。测试脚本需要 NumPy，仿真测试还需要与 C++ 同版的 Python MuJoCo 绑定。

```sh
python3.13 -m venv .venv
source .venv/bin/activate
python -m pip install numpy mujoco==3.5.0
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$(command -v python)" \
  -DMUJOCO_DIR="$(python -c 'import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)')"
cmake --build build -j 4
ctest --test-dir build --output-on-failure
```

CTest 的 19 组测试全部离线运行，覆盖车载精简日志、手动翻转、差速轮标定、驱动响应、 IMU、传感器温漂、底盘、力矩、电池、电机、母线求解、整机电热回放、三种 MuJoCo 机构及优化器。下列公开数据实验需要首次联网，下载文件通过固定版本的 Git blob 哈希或发布的 SHA-256 校验，缓存于 data/。

```sh
python imu/public.py build/imu_id
python imu/public_self.py build/imu_id build/imu_ellipsoid
python power/battery/public.py build/battery_id
python prepare.py
python onboard/go2.py build/sysid
python verify.py
python pegasus/verify.py build/sysid
```

## 实验结果怎么读

| 记录 | 留出集评估 | 结论 |
|---|---|---|
| [Go2 四段公开记录](GO2.md) | 每段轮流训练，其余三段测试，共 12 组 | 合并角度 RMSE 从统一初值 0.011586 降到 0.005879 rad，改善 49.25%。上游已有参数为 0.005824 rad，重拟合平均略差 0.96% |
| [Pegasus 六段公开记录](pegasus/README.md) | 前三段联合训练，后三段速度更快，整段测试 | 从上游模型出发，Huber 训练后合并角度 RMSE 从 0.012051 降到 0.009947 rad，改善 17.46%。第 5 段速度误差略升，右前大腿阻尼触及下界 |
| [机械臂、悬空双轮、漂浮机械臂](examples/README.md) | 已知参数的无噪声合成实验，另用 Python 重放导出的 MJB | 三套模型均通过参数恢复和留出检验，覆盖移动关节、被动腕轴、速度滤波、力矩控制与四元数 |
| [底盘标定](drive/README.md)与[独立关节力矩](torque/README.md) | 不同测试激励，合成数据中加入噪声、异常值或参数变化 | 检验算法、几何条件和遗忘因子，实际轮地打滑与负载变化仍需实测 |

上游 XML 的原始训练划分未知。两套四足实验均为固定基座公开记录回放。合成实验验证实现与受控假设，不代表所有真机都能获得相同改善。

## MuJoCo 动力学辨识

```sh
python examples/verify.py build/sysid --output data/examples
./build/sysid --solver lm --velocity 0.02 --window 150 --out data/wheel_fit \
  examples/wheels.xml data/examples/wheels/train.csv data/examples/wheels/test.csv
```

可通过 [`--onboard`](onboard/README.md) 读取精简的有表头车载日志。默认输入是 MJCF 和无表头 CSV。也支持同版本 MJB。电热模式请按[扩展格式](power/README.md)追加遥测列。每行依次为时间秒、全部 qpos、全部 qvel、全部 ctrl、全部 act，列数为 1+nq+nv+nu+na。各块按 MuJoCo 模型数组顺序填写，na 为 0 时省略 act。位置使用 m、rad 或 wxyz 单位四元数，速度使用 m/s、rad/s，控制量按执行器定义。轮角要连续展开。采样间隔必须为仿真步长的正整数倍，允许 1% 抖动。子步之间控制量保持不变。

每段从实测状态独立初始化。仿真按 XML 定义执行位置、速度或力矩控制，控制器顺序可以与关节顺序不同。被动关节照常参与动力学。通过 mj_differentiatePos 在速度空间计算姿态差，因此浮动基座和球关节的四元数不会被当作四个欧拉角。需记录完整状态，当前不接收外部 mocap 输入，也不自动估计接触、控制延迟或未知的滤波器状态。

### 优化器与观测权重

LM 自动合并独立运动链上的有限差分，计算压缩雅可比矩阵。共享母线、共享参数、接触、闭链约束或其他不满足独立性条件的模型继续逐参数计算。通过 `--dense` 可强制逐列差分作对照。详见[性能与精度复核](PERFORMANCE.md)。

- `--solver lm` 为默认方法。并行有限差分后求解带自适应阻尼的正规方程，最多 20 轮。适合已有合理初值的精细调整。末尾报告局部灵敏度秩，秩不足表明参数可能相互补偿。它无法证明全局唯一。
- `--solver de` 使用 DE/rand/1/bin 差分进化，不使用梯度。对初值不确定的少量参数，可先缩小物理边界再搜索。默认种群 24，30 代，种子 42。高维全模型搜索代价高。
- `--solver hybrid` 用 DE 的最佳候选初始化 LM。可用 `--iterations`、`--population`、`--generations`、`--seed` 和 `--threads` 调整预算。
- `--train extra.csv` 可多次追加训练记录。位置参数中，XML 后的第一个 CSV 用于训练，余下 CSV 始终只评分。样本多的轨迹对损失贡献更大。
- `--translation W` 将米乘以 W 后与角度合并，默认 1 rad/m。可按特征长度的倒数选择。默认只拟合位置，`--velocity W` 追加速度误差乘以 W 秒。平移速度也受 translation 缩放。默认平方损失，`--huber D` 对加权后的各残差启用 Huber 损失。
- `--window N` 每 N 个采样间隔用实测状态重启训练仿真，降低长时累积误差对优化的影响。**最终报告始终整段回放**，不会用中间实测值纠正预测。合并 RMSE 只包含位置项，另列出各物理单位的独立位置和速度 RMSE。

### 选择参数与物理约束

默认辨识全部命名 hinge 和 slide 关节的 damping、armature、frictionloss。下界均为 0，上界取 7、1、7 与各初值两倍的较大值。自由基座和球关节作为状态参与回放。传入 `--params file.txt` 后，只拟合文件明确列出的项目。格式为类型、对象名、下界、上界。逗号连接的对象共享一个标量。示例适用于 [wheels.xml](examples/wheels.xml)。

```text
# 如左右轮硬件一致，可以测试共享黏性阻尼的假设
damping left,right 0 0.4
armature left 0 0.08
armature right 0 0.08
frictionloss left 0 0.5
frictionloss right 0 0.5
```

`mass_scale wheel_l,wheel_r 0.7 1.4` 将同一比例乘到指定刚体的质量和主惯量。质心、惯性主轴保持不变。`gain_scale left_velocity 0.8 1.2` 对固定增益且无偏置或采用仿射偏置的执行器，等比缩放控制增益和反馈项。比例下界必须大于零。质量和电机增益可能互相补偿，建议固定已知项，用独立载荷和激励检验。共享关节参数以原值均数起步，比例以 1 起步，均裁剪到配置边界。报告中的对照为原始 XML。

`--out DIR` 指定导出目录，默认当前目录。运行会覆盖目录中的 parameters.csv、fit.csv 和 fitted.mjb。第一个文件给出全部标量关节参数，第二个记录待估参数、初值、边界与触界状态。MJB 请使用同一 MuJoCo 版本加载。标准输出是逐段评分，标准错误输出优化进度。

### 实现来源

[原始项目](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448) 提供 Go2 模型、采集方案及公开记录，保留 [BSD 3-Clause 许可](LICENSE)。本仓库实现离线辨识，未移植 ROS 2 采集和 Isaac Lab。方法选择可参考 [机器人惯性参数辨识综述与 BIRDy 基准](https://www.mdpi.com/2076-3417/11/9/4303) 和 [Storn 与 Price 的差分进化论文](https://doi.org/10.1023/A:1008202821328)。算法实现见 [参数映射](src/parameters.cpp)、[仿真残差](src/rollout.cpp) 和 [优化器](src/solver.cpp)。
