# 传感器温漂标定

`sensor_temp_id` 以独立参考值标定各通道，可校正电流、电压、力、角速度和编码器读数。先辨识测量链路，再辨识电池、电机或机构。举例来说，电流零偏会直接进入电功率 V·I 和铜耗 I²R 的计算，力矩传感器的增益变化也会影响对电机常数的估计。温度变化时要分清读数失真和真实负载变化。

## 快速验证

按[根目录说明](../README.md)构建，或直接用 C++17 编译。示例生成和回归测试仅用 Python 标准库。

```sh
mkdir -p build
c++ -O2 -std=c++17 sensor_temp/main.cpp -o build/sensor_temp_id
python3 sensor_temp/test.py build/sensor_temp_id --save data/sensor_temp

cd data/sensor_temp
../../build/sensor_temp_id fit train.csv test.csv profile.csv --quadratic --lag-grid 0,2,4,8
../../build/sensor_temp_id apply profile.csv raw.csv corrected.csv
```

训练、测试和无参考输入均可按采样时间交错记录多个通道。时间单位为秒，同一通道内严格递增。温度列用该传感器附近探头的 ℃ 数值。原始值和参考值使用相同单位，先处理名义量程、符号和时间对齐。表头固定，`apply` 输入去掉最后一列。示例只展示格式。

```csv
time,channel,kind,temperature,raw,reference
0,current,scalar,24.3,2.08,2.0
0,voltage,scalar,24.3,42.12,42
0,encoder,angle,26.1,-3.127,3.140
0,static_gx,offset,27.1,0.012,0
```

- `scalar` 同时拟合增益与零偏。每个温区内应重复施加多个已知水平。电流可覆盖正负方向，电压可使用多档独立参考。校准温度传感器本身时，要用另一只独立探头记录电子元件所处环境的温度。
- `offset` 只拟合零偏，增益固定为 1。适用于零荷载力传感器或静止陀螺仪。零输入无法辨识增益。
- `angle` 适用于已对齐的单圈绝对编码器。原始角与参考角均为 rad，应在多个温区覆盖整圈。用周期角差处理 ±π 过零，校正结果在 [−π, π) 内。多圈轮角应保留圈数并重新展开后再传给里程计。若参考为连续多圈角且只需拟合增益和偏置，可使用 `scalar`。

训练和测试文件各对应一次连续采集，两者通道名与类型一致，每通道至少 40 个训练样本。建议包括冷机、升温、稳态和降温阶段，另一次采集改变升温速率及负载顺序，作为独立测试。实际使用要检查输出的 test_selected_rmse 是否小于 test_fixed_rmse。若恶化会告警，测试标签不会参与模型选择或自动回退。

## 直接处理同步日志

以下命令可在上述 `data/sensor_temp` 中运行。映射的写法为 `读数列:探头温度列:配置通道名`，中间用英文冒号分隔。输出文件保留其余列、行顺序和时间，`--drop` 指定要去掉的辅助列，多个列名用逗号分隔。宽表首列必须为 time，同一行各通道必须已同步。脚本生成的示例用于测试列映射，电流电压由独立信号生成，勿用示例反推硬件参数。

```sh
../../build/sensor_temp_id apply-wide profile.csv battery.csv battery_corrected.csv \
  current:pcb:current voltage:pcb:voltage --drop pcb
../../build/sensor_temp_id apply-wide profile.csv motor.csv motor_corrected.csv \
  current:pcb:current voltage:pcb:voltage --drop pcb
../../build/sensor_temp_id apply-wide profile.csv imu.csv imu_corrected.csv gz:temperature:gyro_z
../../build/sensor_temp_id apply-wide profile.csv power.csv power_corrected.csv \
  --no-header 3:5:current 4:5:voltage --drop 5
```

前两条命令留下 `battery_id` 或 `motor_id` 使用的列。真实数据里需为电池侧和电机侧使用各自的传感器标定参数。电机绕组、电池和采集板的温度可能不同，示例的 pcb 只用于校正采集板漂移。第三条命令保留[六轴 IMU](../imu/README.md)格式，若下游已对该通道做同一项温漂补偿，不要重复修正。本工具逐轴处理，不估计跨轴耦合。最后一条命令展示无表头的最小例子，按原始文件从 0 开始编号。对于 `sysid --power`，请替换为自己日志中电流、电压和探头列的实际编号。sysid 扩展数据映射列的 `?` 表示缺测，原样保留并继续更新热状态，探头列仍须有效。

## 参数定义与可辨识性

每个通道用独立的热状态。默认使用传感器实测温度。若探头与敏感元件之间存在热滞后，`--lag-grid` 可提供一组候选时间常数（秒）。每次计算从首帧探头温度开始，按实际间隔 Δt 更新，采用当前温度作为该区间内的输入。零时常表示直接使用实测值。时间常数超过训练时长四分之一的候选跳过。该模型无法重建开机前的热历史，也无法把时间戳偏移与物理热滞后完全区分。记录起点宜尽量接近热平衡。

```text
T_eff(i) = T(i) + (T_eff(i−1) − T(i)) exp(−Δt / τ)
u = T_eff − (min_c + max_c) / 2
b = b0 + b1 u + b2 u²         k 和 c 的形式相同
scalar    raw = b + k reference
offset    raw = b + reference
angle     raw = reference + b + k sin(reference) + c cos(reference)   (mod 2π)
```

profile.csv 记录各通道正向传递函数、训练有效温度范围和模型阶数。应用时反解真实值。标量要求增益在标定范围内远离零。角度模型限制正余弦谐波的幅值上界小于 0.9，并要求最大偏差小于 π，以确保映射可逆，再用二分求解。超出有效温区时钳位到最近边界并告警，`apply` 还输出钳位前的 effective_c 及 clamped 标志。此时并无范围外精度保证。

拟合采用 Givens QR 和 Huber 迭代重加权，拒绝温度跨度不足 3 ℃ 或参考激励不足的温漂候选。每通道按时间划为 16 个连续样本块，按块编号轮流分到四折，训练内部以校正后 MAE 比较模型。先用固定参数，再按阶数和时间常数从小到大尝试，只有 MAE 降低超过约 5% 才替换。默认最高一阶，`--quadratic` 才允许二阶。每折估计时只使用训练部分的参考标签和温度范围，温度滤波按完整探头序列连续推进。若能辨识温漂但收益不足，保留固定参数。若所有温漂设计都无法辨识，终止并提示补充数据。这些启发式筛查无法代替独立工况验证。

## 合成测试结果

训练使用 480 个采样时刻，每 113 帧注入一次异常读数。测试使用另外 343 个采样时刻和不同的负载、升温周期及噪声。

| 通道 | 固定标定 RMSE | 选中模型 RMSE | 选中模型 |
|---|---:|---:|---|
| 电流 A | 0.09659 | 0.00395 | 一阶，4 s 滞后 |
| 电压 V | 0.08509 | 0.00327 | 二阶 |
| 单圈编码器 rad | 0.01043 | 0.000103 | 一阶，2 s 滞后 |
| 力 N | 1.10154 | 0.00662 | 一阶 |
| 无温漂陀螺通道 rad/s | 0.000200 | 0.000200 | 固定 |

用同一时刻的电流和电压计算功率时，相对于合成参考乘积，未校准的 RMSE 为 9.889 W，校正后为 0.166 W。该结果仅检验测量链路误差。测试还检查更改测试标签时配置文件不变、温度越界、恒定参考、秩亏激励、非法时间、不可逆增益、未知映射和覆盖输入等情形。
