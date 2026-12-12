# 性能与数值复核

与优化前的 [6c06fb4](https://github.com/ra1mj/sysid_wheel_robotics/commit/6c06fb42182044969ee940ed364fbdfa238ff53d) 比较。Apple M4、macOS arm64、AppleClang、CMake Release、C++17、MuJoCo 3.5.0。两个版本使用相同数据、求解器设置和默认 8 个工作线程上限。每项各预热一次，交替执行各 5 次。表中为进程总耗时和峰值常驻内存各自的中位数，包含读写文件，不含数据下载和编译。时间用 Python perf_counter，内存用 macOS wait4 返回的 ru_maxrss，1 MiB = 1,048,576 字节。

| 任务 | 旧版 ms | 新版 ms | 加速比 | 峰值内存 MiB，旧 → 新 |
|---|---:|---:|---:|---:|
| Go2 36 参数拟合及四段评分 | 1885.11 | 751.43 | 2.51 | 37.88 → 21.38 |
| Go2 四段回放 | 224.93 | 117.89 | 1.91 | 11.86 → 11.83 |
| Go2 精简车载日志回放 | 137.58 | 107.14 | 1.28 | 13.11 → 12.75 |
| 双轮电热拟合与导出 | 137.35 | 85.29 | 1.61 | 10.50 → 8.78 |
| 双轮指令到速度 | 646.52 | 292.92 | 2.21 | 3.33 → 3.28 |
| 双轮指令到电流 | 411.26 | 264.09 | 1.56 | 3.47 → 3.25 |
| Xsens 35,000 帧 IMU 校正导出 | 141.32 | 26.75 | 5.28 | 7.69 → 3.61 |
| LG HG2 电芯 1-RC 拟合 | 483.44 | 302.52 | 1.60 | 9.86 → 9.80 |

这些是本机离线结果。Go2、Xsens 和 LG HG2 使用公开记录，双轮使用合成日志。速度会受模型拓扑、数据长度、CPU 和系统负载影响。仓库全部跟踪的 .cpp 与 .hpp 从 7,630 行降为 7,424 行，计入共用头文件及 C++ 测试。

## 为什么更快

- [LM 求解](src/solver.cpp) 利用独立运动链合并数值差分。Go2 固定机身且禁用碰撞，四条腿各 9 个参数，每次同时扰动每条腿的一个参数。按每个自由度所属的树累加正规方程，无需存储跨腿的零块。每轮雅可比从 36 次仿真减少到 9 次。仍使用所有采样帧、原有误差权重与停止条件。
- 共享电池、共享参数、接触、肌腱、等式约束、插件等不满足分组条件时，自动逐参数扰动。只对独立树上的单关节阻尼、附加惯量与干摩擦启用分组。判定参考 [MuJoCo 约束岛](https://mujoco.readthedocs.io/en/3.5.0/computation/index.html#constraint-islands)。可用 `--dense` 强制关闭分组。
- [指令响应](response/main.cpp) 在原搜索网格上用部分样本的 Huber 损失下界剔除不可能胜出的候选。各工具复用 [CSV 解析与输出](common/csv.hpp) 和 [流式 QR](common/qr.hpp)，减少中间字符串、重复分配和重复实现。

## 精度与复现

Go2 四段评分与旧版逐字节相同，导出关节参数最大绝对差约 2.1×10⁻¹¹。Go2 12 组交叉验证 CSV 也完全一致。Pegasus 重新跑了四种拟合配置，角度 RMSE 最大差约 10⁻¹² rad。电芯评分和 IMU 校正 CSV 与旧版一致，电芯配置末位有浮点差异。不能据此推断另一台机器人的实机精度。

按各实验文档生成一次数据，两版可执行文件共用同一目录下的输入。以下以 Go2 为例，分别将 BIN 指向两版程序所在目录，在仓库根目录运行。计时前准备数据和预热。

```sh
python prepare.py
BIN=build
"$BIN/sysid" --out data/bench data/uniform.xml data/excitation_{1,2,3,4}.csv
"$BIN/sysid" --replay go2.xml data/excitation_{1,2,3,4}.csv
```

精简日志来自 [onboard/go2.py](onboard/go2.py)，使用 `--replay --onboard --from-rest`。电热拟合用[示例第一条拟合命令](power/README.md)。双轮用 [onboard/test_suite.py](onboard/test_suite.py) 生成的 speed_response 和 current_response 训练、验证切片。IMU 使用 [public_self.py](imu/public_self.py) 的 gyro_profile.csv 和 train_cal.csv。电芯用[公开实验](power/battery/README.md)的 567 和 556 US06 训练，551 US06 验证，启用 `--rc`。
