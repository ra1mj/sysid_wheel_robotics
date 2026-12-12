# 用 C++ 和 MuJoCo 辨识机器人关节参数

移植自 [IIT DLS Lab 的 sim2real-robot-identification](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448) 的固定基座、位置 PD 控制、关节参数辨识流程。核心在 [main.cpp](main.cpp)，只依赖 MuJoCo C API 和 C++17 标准库。Python 用于转换指定数据和独立测试。

**结论**　对 Go2 四段公开记录，统一初值经拟合后，在另外三段上的位置预测均改善。轮流训练共 12 组，合并 RMSE 从 0.011586 降到 0.005879 rad，下降 49.25%。上游 XML 本身已有较好的参数，合并 RMSE 为 0.005824 rad，本实现重拟合后平均略差约 0.96%。若直接使用这台 Go2 的现成模型，建议保留上游参数。

## 原项目怎么工作

1. 采集。上游的 collection_trajectories.py 生成扫频、姿态缓变等激励。run_collection_quadruped_ros2.py 和 run_collection_manipulator_ros2.py 负责通过 ROS 2 采集指令、位置、速度、增益和时间。固定机身、足端悬空可以减少地面接触的影响。让不同关节以不同频率运动有助于区分惯性和摩擦。
2. 建模。sysid_mujoco/common.py 处理浮动基座、碰撞、关节顺序、执行器和数据。位置模式下，本例目标速度为零，驱动力矩为 25 × (目标角度 − 当前仿真角度) − 1.5 × 当前仿真角速度。这里使用仿真状态反馈，避免用实测状态不断修正预测。
3. 辨识。上游 sysid_mujoco/my_fit.py 调用 MuJoCo SysID 优化轨迹残差。每关节有三项待调参数。damping 产生随速度增大的黏性阻力，armature 表示折算到关节的附加惯量，frictionloss 由 MuJoCo 的干摩擦约束处理。慢速换向、较高匀速和快速加减速分别有助于观察这些作用，但它们也会相互补偿。
4. 扩展。上游支持共享延迟、质量、质心和惯量张量等选项，完整惯量采用伪惯量的 Cholesky 参数化来维持物理一致性。sysid_isaaclab/my_fit.py 是另一条基于 PACE 和 CMA-ES 的搜索路径。上游还提供评估脚本和可视化。

## C++ 实现与差异

每条轨迹用实测首帧 q、dq 初始化。第 k 帧先比较仿真 q 与记录 q，再输入该帧位置命令并推进 5 ms。每段 4800 帧，全部 12 个关节一起仿真。损失是所有帧、所有关节角度残差的平方和。速度只用于首帧初始化，后续由动力学求解。

对 36 个参数做并行前向有限差分，每个任务有独立的模型和状态。求解带对角阻尼的高斯牛顿方程，将候选参数投影回边界，仅接受训练误差下降的更新。阻尼、附加惯量和干摩擦的范围依次为 [0.01, 7]、[0.001, 1]、[0.001, 7]。最多 12 轮，改进小于 1e-8 rad 时提前停止。这个求解器独立实现，未逐行复刻上游优化器。

仅覆盖离线关节辨识。未移植 ROS 2 采集、Isaac Lab、延迟和连杆惯性拟合、自动固定任意模型、HTML 报告。示例 go2.xml 取自上述版本的 sysid_mujoco/generated/go2/go2_fixed_base_sysid.xml，移除依赖绝对路径的显示网格，保留显式惯性和 PD 参数，步长设为 0.005 秒。原许可见 [LICENSE](LICENSE)。

## 复现

已在 macOS arm64、AppleClang、Python 3.13、MuJoCo 3.5.0 下运行。需 CMake 3.18+。以下命令从项目根目录执行。

```sh
python3.13 -m venv .venv
source .venv/bin/activate
python -m pip install mujoco==3.5.0 numpy
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_DIR="$(python -c 'import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)')"
cmake --build build
python prepare.py
./build/sysid data/uniform.xml data/excitation_{1,2,3,4}.csv
./build/sysid go2.xml data/excitation_{1,2,3,4}.csv
python verify.py
```

prepare.py 下载四个指定 Torch 文件，核对 Git blob 哈希后直接读取已知布局的 float32 数组，不执行 pickle。此转换器仅适用这四个文件。已核对四段的 Kp、Kd 均为 25、1.5，目标速度均为零。

命令行第一个 CSV 用于拟合，其余只做评估。标准输出是逐段 RMSE，参数写入 parameters.csv，模型写入 fitted.mjb，每次覆盖。MJB 请用同版本 MuJoCo 加载。已有 CSV 和 MuJoCo 开发库时，可跳过 Python 环境，直接将 MUJOCO_DIR 指向库的安装目录。

自有数据使用无表头 CSV，每行依次为时间（秒）、N 个角度（rad）、N 个角速度（rad/s）、N 个目标角度（rad）。模型需固定基座，每关节一个同序的直接关节位置执行器，增益与记录一致。时间间隔需与 XML 步长相符，允许 1% 偏差。请自行核对单位、关节顺序及时间对齐。轮式底盘的速度控制、轮胎滑移和轮地接触需要额外建模和验证。

## 验证结果与限制

固定第 1 段训练，以下均为关节角 RMSE，单位 rad。统一初值是人为设置的对照，所有关节取 0.2、0.02、0.3，其他动力学和控制器不变。

|记录|统一初值|从统一初值拟合后|上游 XML|从上游拟合后|
|---|---:|---:|---:|---:|
|1 训练|0.012747|0.005953|0.006101|0.005953|
|2 测试|0.011207|0.005927|0.005958|0.005927|
|3 测试|0.011181|0.005418|0.005399|0.005418|
|4 测试|0.011129|0.005867|0.005813|0.005867|

原始输出见 [统一初值](uniform.csv) 和 [上游初值](results.csv)。[交叉验证](cross_validation.csv) 每次用一段拟合，另三段测试。每行 fitted_rad 来自统一初值，upstream_rad 是未再拟合的上游 XML。合并按各行 RMSE 平方的均值开根号。相对上游 6 胜 6 负。同一记录多次参与评估，12 组并非独立样本。无法确认上游 XML 的标定使用了哪些记录。

verify.py 还用 Python MuJoCo 独立生成无噪声观测，将原 XML 的 36 项参数作为真值，从统一初值恢复，再读取 C++ 导出的 MJB 检查参数。实测最大相对误差约 5.1e-12，另一段合成轨迹 RMSE 约 8.7e-15 rad。测试要求各参数误差在 1% 内，合成测试 RMSE 小于 1e-5 rad，且所有跨记录测试优于统一初值。

合成实验共用同一物理引擎，只验证实现与理想条件下的可恢复性。公开记录回放衡量同类运动下的预测能力。控制延迟、测量噪声和模型偏差都可能被吸收到等效参数中。没有在新硬件上采集或部署，也没有验证负载变化、行走稳定性或轮式机器人性能。
