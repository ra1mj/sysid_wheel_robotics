# Go2 固定基座关节辨识
从 [IIT DLS Lab 原仓库](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448) 的固定基座管线移植。示例 go2.xml 源自该版本的 sysid_mujoco/generated/go2/go2_fixed_base_sysid.xml，移除依赖绝对路径的网格，保留显式惯性和 PD 参数，步长设为 0.005 秒。原许可见 [LICENSE](LICENSE)。

## 原项目怎么工作

1. 采集。上游的 collection_trajectories.py 生成扫频、姿态缓变等激励。run_collection_quadruped_ros2.py 和 run_collection_manipulator_ros2.py 负责通过 ROS 2 采集指令、位置、速度、增益和时间。固定机身、足端悬空可以减少地面接触的影响。让不同关节以不同频率运动有助于区分惯性和摩擦。
2. 建模。sysid_mujoco/common.py 处理浮动基座、碰撞、关节顺序、执行器和数据。位置模式下，本例目标速度为零，驱动力矩为 25 × (目标角度 − 当前仿真角度) − 1.5 × 当前仿真角速度。这里使用仿真状态反馈，避免用实测状态不断修正预测。
3. 辨识。上游 sysid_mujoco/my_fit.py 调用 MuJoCo SysID 优化轨迹残差。每关节有三项待调参数。damping 产生随速度增大的黏性阻力，armature 表示折算到关节的附加惯量，frictionloss 由 MuJoCo 的干摩擦约束处理。慢速换向、较高匀速和快速加减速分别有助于观察这些作用，但它们也会相互补偿。
4. 扩展。上游支持共享延迟、质量、质心和惯量张量等选项，完整惯量采用伪惯量的 Cholesky 参数化来维持物理一致性。sysid_isaaclab/my_fit.py 是另一条基于 PACE 和 CMA-ES 的搜索路径。上游还提供评估脚本和可视化。

## 实验设置

按[主文档](README.md)构建完整版本后，在根目录运行。

```sh
python prepare.py
./build/sysid data/uniform.xml data/excitation_{1,2,3,4}.csv --out data/cold
./build/sysid go2.xml data/excitation_{1,2,3,4}.csv --out data/warm
python verify.py
```

prepare.py 核对指定文件哈希后读取 Torch ZIP，不执行 pickle。这四条记录均为 200 Hz，每段 4800 帧。每次拟合均从首帧实测角度和角速度开始，此后仅重放控制指令。该实验使用 LM，整段角度损失，不对速度加权。控制力矩中的位置和速度反馈由仿真状态计算。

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
