# 只用机器人自带的信号做辨识

差速底盘先记录**时间戳、左右轮指令和累计角度、驱动器反馈电流与温度、IMU 垂直角速度**。电池端如果能读累计 Wh，再加一列就能做能耗标定。无需额外力矩仪、功率分析仪、转台或外部定位。核心算法为 C++17，统一入口仅用 Python 标准库做文件整理、调用和汇总。

[持续辨识与参数回退](DAILY.md) · [日志模板](template.csv) · [合成示例报告](report.md) · [Go2 减少测量的公开数据实验](go2_results.csv)

## 最短操作路径

先按[根目录说明](../README.md)编译。只需要车载辨识时可用以下命令构建。

```sh
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
python3 onboard/run.py train.csv test.csv --bin build/sensors --out data/my_run
```

train.csv 和 test.csv 是两次独立记录。输出目录须为空。打开 `data/my_run/report.md` 看验证误差、可辨识项和缺失通道。各项原始结果、输入切片、模型和诊断 .log 保留在同一目录。输入不足的模块会跳过。某项拟合失败时，其他任务继续，报告会标注失败项并返回非零退出码。

没有实车日志时，可先生成带噪声的示例。指定一个新的目录，脚本会跑一次全量测试，再分别去掉 BMS、去掉电流与 IMU 等通道。

```sh
python3 onboard/test_suite.py build/sensors --save data/demo_drive
python3 onboard/run.py data/demo_drive/train.csv data/demo_drive/test.csv \
  --bin build/sensors --out data/my_demo --energy-window 2
```

## 直接使用厂商反馈

统一入口增加了可选的 `--source`。它读取已经解码的 CSV，不连接硬件、不写入控制指令。单轴可直接用下面的列名，多轴在每个电机字段后加 `:left`、`:right` 等后缀。time 是日志时间（秒）。没有该字段的传感器不需要补零。默认 `native` 沿用原表头。

```sh
python3 onboard/run.py train.csv test.csv --source unitree --bin build/sensors --out data/unitree_run
```

| 来源 | 单轴表头示例 | 转换及边界 |
|---|---|---|
| [宇树 Go2 SDK2](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/idl/go2/MotorState_.hpp) 和 [HG SDK2](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/idl/hg/MotorState_.hpp) · `unitree` | `time,q,dq,tau_est,temperature` | q、dq 按 rad 和 rad/s。HG 的温度数组可展开为 `temperature[0]`，默认只用这一通道，不推断探头位置。tau_est 仅用于拟合驱动器的力矩估计 |
| [宇树独立电机 SDK](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/main/include/unitreeMotor/unitreeMotor.h) · `unitree` | `time,q,dq,tau,temp` | tau 按力矩反馈代理量处理。先确认转子侧或输出侧，角度、速度和力矩要在同一侧。若直接分析转子侧数据，不用于底盘尺寸标定。参照[官方 A1 示例](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/main/example/example_a1_motor_output.cpp) |
| [ODrive CAN](https://docs.odriverobotics.com/v/latest/manual/can-protocol.html) · `odrive` | `time,Pos_Estimate,Vel_Estimate,Iq_Measured,FET_Temperature` | 圈与圈/s 乘 2π，Iq_Measured 以 A 计。Iq_Setpoint 是可选目标值，Torque_Estimate 仅作估计。驱动器电压电流不会自动作为整包数据 |
| [ROBOTIS DYNAMIXEL XM430-W350](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/) · `xm430` | `time,Present_Position,Present_Velocity,Present_Current,Present_Temperature` | 已解码的原始计数，位置乘 2π/4096，转速乘 0.229×2π/60，电流乘 0.00269 A，温度以 ℃ 计。反馈电流不标为 Iq。其他型号应核实单位 |

表头是导出约定，不能直接读取二进制报文。按型号解码符号、剔除无效帧、展开位置回绕，再做时间对齐。单轴的通用控制指令可另记为 `u`，多轴用 `u:轴名`。不从反馈倒推指令。没有指令时仍可用轮角和有正反向变化的反馈拟合负载；缺温度时自动使用固定系数。若只有角度和指令则只做响应分析。

程序优先使用实测 Iq；缺少它时能独立输出 `torque_proxy.csv`（N·m）或 `motor_current.csv`（A）。前者检验运动与设备估算值是否一致，不能验证绝对力矩，也不能替代电流或功耗测量。C++ 直接入口 `current_id --help` 支持已统一单位的 `iq:`、`tau_est:`、`motor_A:` 三种列。三种厂商导入使用合成日志做了单位和缺测回归，尚未在对应硬件联机测试。

## 两次采集怎么做

1. **先确认信号含义**。电流优先使用带正负号的实际 q 轴电流反馈 Iq。保留控制器实际接收的请求值。电池母线电流、三相电流幅值、指令电流不能当作反馈 Iq。左右轮角度统一为前进正向，电流符号对应同向输出力矩。确认温度探头位于驱动板、壳体还是绕组。
2. **第一段用于训练**。从静止开始，在相同路面和载荷下，记录不同速度、加减速、反向、直行与左右转弯。避免整段只有匀速或原地旋转。在正常工作温度变化过程中，重复类似的运动，尽量使低温和高温下都有快慢、正反向数据。温差太小就使用固定参数，无需人为升温。
3. **第二段独立验证**。换一组顺序和节奏，再从静止开始。先看验证 RMSE 是否优于简单对照、参数符号是否合理、温度和工况是否越界。不要用复制的训练段或重叠切片做验证。
4. **可选的一次距离参考**。如果只需相对轮径、时延和角速度，无需量长度。如果要输出米制半径和轮距，可用现有已知轮距 `--track 0.394`，或另外量一段直行距离并给出该段两轮净转角，如 `--straight 2 27.39726 25.97403`。三个数分别是 m、rad、rad。两种方法选一个，示例值不要直接套用。

建议编码器和电流使用控制器已有的高频同步日志，示例为 100 Hz。毫秒级电流环不能靠 10 Hz 遥测精确恢复。温度和 BMS 可低频更新。默认能耗窗口 5 秒，训练至少 12 窗，累计量至少变化 8 次。窗口长度按数据的实际分辨率调整。轮速和电流模型需要覆盖多次响应过程。

### 表头约定

```csv
time,u:left,q:left,iq:left,temp:left,u:right,q:right,iq:right,temp:right,gz,wh
0.000,0,0,0.01,24.6,0,0,0.01,24.4,0.002,101.2
0.010,0,0,0.00,?,0,0,-0.01,?,0.001,?
```

示例仅展示格式。列顺序自由，数字用小数点，未更新的低频值填 `?`，没有的可选列直接删除。使用统一时钟，同一行对应同一时刻。统一入口以轮角时间序列为主，电机相关通道需预先对齐；若轮角与陀螺仪交错记录，可直接用[异步偏航标定](../drive/gyro/README.md)。

| 列 | 单位与含义 | 省略后的影响 |
|---|---|---|
| time | 单调递增秒 | 必需 |
| q:left、q:right | 累计轮角 rad，先展开编码器回绕，电机侧角度除以减速比 | 按轴选择，至少有一个完整的角度通道 |
| u:left、u:right | 控制请求，训练和验证使用相同单位及控制模式 | 跳过对应指令响应。位置设定值不适合直接拟合轮速响应 |
| iq:left、iq:right | 实测带符号 Iq，A | 不辨识对应负载；能耗可退回指令与轮速特征 |
| iq_cmd:left、iq_cmd:right | 可选目标 Iq，A | 缺失时电流响应使用 u，结果包含控制器与负载影响 |
| temp:left、temp:right | 各轴本地驱动器或电机温度，℃ | 不拟合对应温度项。默认只向前保持 1 s，可通过 `--temp-age` 改秒数 |
| v:left、v:right | 输出轴角速度 rad/s | 能耗特征用编码器后向差分，首帧按静止处理 |
| gz | 车身竖直轴的原始陀螺角速度 rad/s，逆时针为正 | 无偏航和轮径比值。不要用已融合轮速的航向作独立参考 |
| wh | BMS 累计净放电 Wh，回馈时减小 | 也可用 `ah,bus_V` 或 `bus_V,bus_A`，其中 V、A 为整包电压、电流，放电为正 |

BMS 列首末帧需有读数，中间可以稀疏。直接记录剩余电量百分数不等于累计 Wh。缺少有效电池参考时没有绝对能耗输出。轴名可改为其他关节名，自动差速分析专用 left 和 right。普通多关节机构同时运动时存在耦合，不能把单轴回归系数解释为孤立的物理属性。

## 每个结果能说明什么

| 输出 | 输入及对照 | 限制 |
|---|---|---|
| [speed_response.csv](../response/README.md) | 指令到编码器窗口平均转速，相比纯比例模型 | 估计端到端等效延迟、一阶时间常数、增益和死区，无法拆分通信和控制器内部各环节 |
| current_response.csv | 指令到实测 Iq，相比纯比例模型 | 需要真实的电流请求与足够带宽才可讨论电流环，碰到 0 ms 边界不等于没有延迟 |
| load.csv | 加权窗口电流，比较固定与温度相关系数 | 反映整个传动、外部负载及测量链路。无力矩尺度时不输出绝对惯量 |
| [yaw.csv](../drive/gyro/README.md) | 左右编码器和 gz，比较同轮径、零偏零时延的简化模型 | 只能检验传感器之间的一致性。双轮同时打滑、陀螺比例误差、绝对航向误差不能独立辨识 |
| [energy.csv](../onboard_energy/README.md) | 整包参考与窗口平均功率模型，相比训练均值外推 | 标定后 predict 可以不读取 BMS；输出代表整车，无法唯一分解到每台电机 |

### 利用驱动器电流和温度

```sh
./build/sensors/current_id train.csv test.csv --window 20 --min-speed 0.06
```

[实现](current.cpp) 对每个轴拟合下式。K 表示折算到当前输出轴的有效力矩常数，T 为所记录的本地温度。

```text
Iq ≈ (J/K) × 加速度 + (b/K) × 速度 + (Fc/K) × sign(速度) + 偏置
每个系数 p(T) = p_ref + slope × (T − T_ref)
```

不要求测加速度。将编码器差分项按两端为零的平滑权重聚合到非重叠窗口，减少直接使用瞬时二阶差分的噪声。四个子区间要同向且达到最低速度，剔除停滞和换向窗口。默认 20 个采样间隔，低分辨率编码器可适当延长。使用 Givens QR 和 Huber 重加权，检查回归条件、方向激励及温区内参数符号。温度跨度不足 3 ℃、设计退化或训练内四折分块验证 MAE 未改善 5% 时，保留固定系数。验证超出训练温度范围时报告外推样本数。没有温度时，ref_C 留空。

J/K、b/K、Fc/K 的单位分别为 A·s²/rad、A·s/rad、A。它们把轮角运动与所需电流联系起来。未知 K 时，惯量、阻尼与力矩常数同时乘以相同系数仍能解释同一组数据，所以报告只给比值。斜率可能来自润滑、负载、绕组、传感器或控制算法。温度与时间或速度高度相关时，无法断定具体原因。

## 有 MuJoCo 模型时

使用完整构建的 `sysid --onboard`。本模式要求命名的单自由度关节、固定或已知基座，每个驱动关节一个关节传动执行器。列后缀采用 **XML 关节名**，包括所有被动关节的 q。采样间隔仍需是物理步长的正整数倍。没有 v 或滤波器内部状态 act 时，只有确实从静止且滤波状态为零开始才传 `--from-rest`。若有记录，可提供 `v:轴名` 与 `act:轴名`。缺失速度用后向差分估计，默认仅拟合位置。缺失的一阶滤波状态会在训练窗口间连续推进。

```sh
./build/sysid --onboard --from-rest robot.xml train.csv test.csv --out data/fit
./build/sysid --onboard --from-rest --iq-map motors.txt robot.xml train.csv test.csv --out data/iq_fit
```

第一行按原控制命令回放。第二行适用于已有电机侧常数和直接 torque motor 的模型。motors.txt 每行写执行器名、25 ℃ 电机侧 Kt（N·m/A）、本地温度相对系数（1/K）。例如 `L 0.12 0` 表示不使用温度修正。程序用 `Kt × (1 + beta × (temp−25)) × Iq` 覆盖命令，再由 XML gear 变换，不能重复乘减速比。只有已校准该探头与 Kt 的关系才使用非零 beta。这是**给定实测电流**的轨迹回放，不能作为纯指令预测的证据。

已有[电池与电机配置](../power/README.md)时，还有另一种方式。用 `--onboard --power power.txt --iq-weight 0.02` 将实际 Iq 作为额外拟合目标，仍然只用控制指令驱动，并单列 iq_rmse_A。不能同时传 `--iq-map`。默认需要环境温度 ambient_C 和起点的 soc、pack_C、polarization_V、winding:轴名、case:轴名。充分静置、确知初始热平衡时，可显式提供 `--cold-start 22 --soc 0.8` 补充缺失的温度和初始电量，温度用 ℃，极化初值为零。两数只作示例。电热状态在机械训练窗口之间连续推演，不用未来观测重置。没有测到的温度不参与评分。**temp 是本地探头读数，不会填入绕组温度。**

## 验证范围

- [Go2 公开记录实验](go2.py) 使用原始第 1 段训练，2 至 4 段整段评分，采用同一模型和统一关节初值。完整输入的合并关节角 RMSE 是 0.005742 rad，去掉所有实测速度、初速按零处理后为 0.005740 rad。旧配置本来就只用首帧速度初始化，不能推广为高速起步时速度无用。运行 `python prepare.py` 和 `python onboard/go2.py build/sysid` 可复现。
- [双轮合成测试](test_suite.py) 覆盖 90 秒训练和 60 秒独立测试，编码器 8192 计数/圈，温度 5 Hz，累计电量 1 Hz。去掉 BMS 时不产生 Wh 结果，去掉电流和陀螺后仍能重现同一轮速模型。合成电流响应在零延迟边界，不能由该通道推断真实延迟。
- [电流模型测试](test_current.py) 用量化角度、温度和带噪声与尖峰的电流恢复已知系数，检验温差不足、单向运动和验证数据变动。[MuJoCo 测试](test_mujoco.py) 检验温度相关力矩转换、稀疏 Iq、未测状态连续传播和留出数据不反馈。
- 若 IMU 可以拆下手动翻转，见[无转台陀螺校准](../imu/SELF.md)。只能水平行驶时，先估静止零偏再与编码器对比。所有合成精度均需真机复核。

## 复测历史负载参数

将新版 `current_id` 的完整标准输出保存为 CSV。结果末尾新增训练均值基线的验证 RMSE、训练温度范围、信号类型、窗口和最低速度。使用 `current_id --evaluate model.csv validation.csv --signal iq --window 20` 复测，轴、信号和设置须与拟合时一致。旧版缺少这些字段时需用原训练记录重做拟合。输出给出每轴的窗口数、验证 RMSE 与温度外推样本数。
