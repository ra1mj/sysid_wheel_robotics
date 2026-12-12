# 手动翻转标定陀螺仪

只用 IMU 的六轴时间序列。随手改变姿态，放稳几秒，再转向另一个姿态。无需精密转台、量角器、指定六个面或手工填写转角。前提是**加速度计已经校正，且加速度与陀螺仪采用对齐的右手坐标系**。如果只有原始数据，可先用同一次训练记录做[椭球校准](ELLIPSOID.md)。该方法需要能从不同方向摆放 IMU。如果 IMU 固定在无法倾斜的平台上，可先使用 [bias 静置零偏](README.md) 或 [轮速与陀螺联合标定](../drive/gyro/README.md)，水平转圈无法约束全部比例因子。

## 采集与运行

1. 在温度相对稳定时，采两段独立连续日志，包含每一次转动的全过程。表头为 `time,ax,ay,az,gx,gy,gz`，可在末尾追加 `,temperature`。单位为秒、m/s²、rad/s、℃。保留加速度中的重力分量。
2. 每个姿态尽量放稳 2 至 4 秒。训练建议 15 至 25 个多方向姿态，有正反方向和斜放。换姿态时平缓转动，交替使用三个轴，尽量避免很大幅度的连续多圈旋转。换一个姿态顺序、速度和旋转方向，另作测试。时间戳严格递增，保持均匀采样，避免丢帧和传感器饱和。
3. 如果加速度计已经过独立校正，可直接准备 train_cal.csv 与 test_cal.csv，跳过下面第一组命令。否则，先对原始 train.csv、test.csv 分别提取静止均值，只用训练均值拟合椭球。椭球标定至少需要 12 个分布良好的训练方向。保留原始日志用于后续复核。

```sh
./build/imu_id detect train.csv train_means.csv > train_candidates.csv
./build/imu_id detect test.csv test_means.csv > test_candidates.csv
./build/imu_ellipsoid fit train_means.csv test_means.csv accel_profile.csv
./build/imu_ellipsoid apply accel_profile.csv train.csv train_cal.csv
./build/imu_ellipsoid apply accel_profile.csv test.csv test_cal.csv
```

4. 将完整连续的加速度已校正日志送入 self。这里使用保留全部动态运动的记录，不能只输入静态均值。

```sh
./build/imu_id self train_cal.csv test_cal.csv gyro_profile.csv
./build/imu_id apply gyro_profile.csv test_cal.csv corrected.csv
```

gyro_profile.csv 采用已有的 imu_id 格式。它只改动陀螺仪。用于新日志时，先应用同一份加速度校正参数，再应用陀螺配置。不要对同一段数据重复扣除零偏。

## 估计的量和验收

输出表中 rests 是自动检测到的静止段数。每两个相邻静止段形成一次倾角检验。raw_rmse_deg、bias_only_rmse_deg、corrected_rmse_deg 依次给出原输入、仅扣除训练零偏、再校正三轴比例的终点重力方向误差 RMSE，单位度。先看 test 行。若比仅扣偏的结果更差，检查加速度校准、时间同步、温度变化和转动覆盖情况。测试标签或误差不参与拟合。

[实现](self.cpp)参考 [Tedaldi、Pretto 与 Menegatti 的多姿态法](https://albertopretto.altervista.org/papers/tpm_icra2014.pdf)，使用简化的对角增益模型。原始角速度满足 `w_raw = diag(kx, ky, kz) w + b`。各轴偏置 b 取训练集中各静止段中间一半样本的均值，再按段取中位数。每段静止比力归一化，作为一个固定世界方向在传感器坐标系下的观测。对相邻静止段中点之间的校正角速度用 Rodrigues 公式逐帧积分，只比较终点方向，不使用运动过程中的加速度修正。有限差分和阻尼最小二乘拟合三个比例因子，向量误差使用 Huber 权重。

程序复用 detect 的静止判据。至少需要 8 个训练静止段和 3 个留出静止段，静止比力模长应在 9.80665±0.2 m/s² 内。运动覆盖和终点灵敏度矩阵要通过秩检查。单轴转动、只绕重力方向旋转、训练重力方向 RMSE 超过 10°、比例因子触及 [0.65, 1.5] 的边界、时间步超过中位数的 1.5 倍或小于其一半时会拒绝。阈值用于检查输入，不能代替实验验收。若静止原始角速度模超过 0.05 rad/s，先用同一段训练静置数据粗扣偏并将这一预处理原样应用于两段数据。

**重力只提供两个方向约束**。多个不同姿态下的翻转可以约束三个传感器轴的比例，但无法给出绝对航向。加速度计椭球校准本身也无法单独确定安装旋转。此简化模型假设两组三轴已经对齐，不拟合跨轴误差、温漂或时间偏差。陀螺误差、加速度方向误差、轴不对齐和地球自转可能相互混淆。

## 实验结果

```sh
python3 imu/test_self.py build/imu_id --save data/imu_self_synthetic
python3 imu/public_self.py build/imu_id build/imu_ellipsoid
```

[离线合成测试](test_self.py) 用四元数矩阵独立生成任意静置姿态、变速转动和运动过程中的平移加速度。带噪声的 10 段留出静止数据包含 9 次姿态变化，倾角 RMSE 从 3.071° 降到 0.0263°。测试还检查了参数重载、零偏和比例因子恢复、换测试记录不改变参数、拒绝缺帧和退化运动。

[公开记录脚本](public_self.py) 从固定版本的 [IMU-TK Xsens 示例](https://github.com/Kyle-ak/imu_tk/tree/7780270fb9a227c79323199303f23989e689a89d/bin/test_data) 获取两个 ASCII 文件，核对 Git blob 哈希，缓存至 data/imu_self。也可传 `--data 目录`，在该目录放入命名为 acc.mat 和 gyro.mat 的原始文件。该目录还会写入转换日志、校准参数、两份评分和校准后的测试数据。

51,175 个样本按时间切分为前 35,000 帧训练、后 16,175 帧测试，二者属于同一传感器同一场次。参照[上游演示](https://github.com/Kyle-ak/imu_tk/blob/7780270fb9a227c79323199303f23989e689a89d/apps/test_imu_calib.cpp)，采用 9.81744 m/s² 和陀螺初始比例 1/6258。脚本用前 1,000 个训练样本均值粗扣陀螺偏置，以 (计数−32768)×0.0025 粗换算加速度。原始基线是这种初始换算，不能解读为厂商标定精度。椭球和陀螺配置均只从训练部分估计。

| 留出实验 | 输入 | 校准后 |
|---|---:|---:|
| 11 个静止均值的加速度模长 RMSE | 1.04779 m/s² | 0.001059 m/s² |
| 加速度校正后重新检测到的 12 段静止间，11 次翻转的重力方向 RMSE | 39.024° | 3.657° |

同一场次里的重力方向一致性仍有约 3.7° 误差。没有外部角度参考，不能由此判断航向、绝对姿态或新设备的精度。
