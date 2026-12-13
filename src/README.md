# MuJoCo 动力学辨识

[返回首页](../README.md) · [双轮与机械臂示例](../examples/README.md) · [车载日志](../onboard/README.md) · [电池、电机与温度](../power/README.md)

`sysid` 拟合一组物理参数，让模型在相同输入下尽量重现实测轨迹。每段记录独立初始化。**最终评分只在首帧读取实测状态**，之后重放控制量，逐帧将仿真结果与记录比较。不同参数可能生成相近的运动，所以请同时查看留出误差、灵敏度秩与触界状态。

## 拟合后再加载一次

先按[首页构建说明](../README.md#可选的-mujoco-构建与测试)安装 MuJoCo 并激活虚拟环境。以下命令从仓库根目录执行，无需下载数据或连接硬件。

```sh
python examples/verify.py build/sysid --output data/examples
./build/sysid --velocity 0.02 --window 150 --out data/wheel_fit \
  examples/wheels.xml data/examples/wheels/train.csv data/examples/wheels/test.csv
./build/sysid --replay data/wheel_fit/fitted.mjb data/examples/wheels/test.csv
```

第一步为三个机构生成已知真值的合成记录并检查恢复结果。第二步单独辨识悬空双轮。第三步重新加载第二步的模型，在同一测试段核对误差。重放不更新参数，`initial_rad` 和 `fitted_rad` 因而相等。这组实验与训练共用物理引擎，接近零的误差只验证理想条件下的实现。

| 输出 | 读法 |
|---|---|
| 标准输出 CSV | `split` 区分训练、测试与回放。对照是原始输入模型。改善率为负表示该项误差上升 |
| 标准错误 | 优化进度、局部灵敏度秩及警告。秩不足时，优先减少待估参数或增加独立激励 |
| `parameters.csv` | 所有标量关节的 damping、armature 和 frictionloss |
| `fit.csv` | 本次选择的参数、初值、最终值、上下界和 `at_bound` 标志 |
| `fitted.mjb` | 含更新参数的二进制模型。用同版本 MuJoCo 加载 |

`--out DIR` 默认当前目录，重复运行会覆盖同名导出文件。电热模式还要保存配套的 `power.txt` 与参数 CSV。单独加载 MJB 无法重放电热状态。

## 准备自己的输入

- 默认输入是 MJCF 或同版本 MJB，以及无表头 CSV。每行按 MuJoCo 数组顺序放置 `time, qpos[nq], qvel[nv], ctrl[nu], act[na]`，共 `1+nq+nv+nu+na` 列。`na=0` 时省略 act。控制器与关节顺序可以不同。
- 时间单位为秒，位置单位为米或弧度，速度为 m/s 或 rad/s，控制量的单位取决于执行器。轮角先展开为连续值。自由基座和球关节采用 wxyz 单位四元数，通过 `mj_differentiatePos` 在速度空间计算差值。
- 均匀采样间隔须为物理步长的正整数倍，允许 1% 抖动。子步之间保持控制输入不变。被动关节也参与仿真。程序不读取外部 mocap 输入，也不自动估计接触参数、控制延迟或滤波器初值。
- 只有编码器和控制命令时，先看[有表头的 `--onboard` 路径](../onboard/README.md#有-mujoco-模型时)。只有确定从静止起步才能用 `--from-rest` 补足缺失的初速与滤波状态。`--iq-map` 用实测电流换算力矩，`--power` 则从控制请求推演电热状态，两种模式不能同时使用。
- 位置参数中，模型后的第一个 CSV 用于训练，后续文件只评分。可重复使用 `--train extra.csv` 添加训练轨迹。采样点更多的轨迹对损失贡献更大。

## 选择待估参数

默认对每个命名的 hinge 和 slide 关节估计黏性阻尼、附加惯量及干摩擦。下界均为 0，上界分别取 7、1、7 与该参数初值两倍的较大者。自由基座与球关节保留为状态。用 `--params file.txt` 限制待估项，每行写类型、目标、下界、上界。逗号连接的同类对象共享一个标量。

下例用于检验 [wheels.xml](../examples/wheels.xml) 左右轮能否共享阻尼。两轮是否适合共享参数应由独立数据判断。

```text
damping left,right 0 0.4
armature left 0 0.08
armature right 0 0.08
frictionloss left 0 0.5
frictionloss right 0 0.5
```

`mass_scale wheel_l,wheel_r 0.7 1.4` 等比例缩放刚体质量与主惯量，质心及惯性主轴保持不变。`gain_scale left_velocity 0.8 1.2` 缩放执行器固定增益和反馈项，允许无偏置或仿射偏置。比例下界必须为正。共享关节参数从原值均数起步，比例从 1 起步，再裁剪到配置边界。质量与电机增益可能相互补偿，建议固定已知项后再做联合拟合。

## 优化器与权重

| 选项 | 适用情况与默认行为 |
|---|---|
| `--solver lm` | 默认。已有较好初值时用并行有限差分和自适应阻尼做局部更新，最多 20 轮 |
| `--solver de` | 对初值不确定的少量参数做无梯度差分进化搜索。默认种群 24、30 代、种子 42 |
| `--solver hybrid` | 用差分进化的最佳候选初始化 LM。高维搜索前宜缩小物理边界 |
| `--iterations`、`--population`、`--generations`、`--seed`、`--threads` | 控制迭代次数、种群、代数、随机种子与最大工作线程数 |
| `--translation W` | 将米乘 W 后与角度合并，默认 1 rad/m。可按特征长度的倒数选择 |
| `--velocity W` | 追加速度误差乘 W 秒。平移速度也受 translation 缩放。默认只拟合位置 |
| `--encoder-ticks N` | 可选。给定输出轴每圈有效计数，按半个刻度的舍入区间拟合 hinge 角度，区间内保留 0.001 倍残差。所有旋转轴共用 N，评分仍为原始误差。[五机型对照](../mjlab_tests/README.md) |
| `--huber D` | 对加权后的各分量启用阈值 D 的 Huber 损失，默认平方损失 |
| `--window N` | 训练时每 N 个采样间隔重启机械状态。最终报告仍做整段回放。合并 RMSE 只含位置项，另报各单位的速度误差 |

LM 对满足独立性的运动链合并有限差分，减少仿真次数。共享母线、共享参数、接触或闭链等情况下继续逐参数求差。`--dense` 可强制关闭分组，详见[性能与数值复核](../PERFORMANCE.md)。末尾的局部灵敏度秩无法证明全局唯一。

### 代码与方法

[参数映射](parameters.cpp) · [轨迹回放](rollout.cpp) · [优化器](solver.cpp) · [电热模型](power.cpp) · [回归测试](../tests/solvers.py)

[上游项目](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448) 提供了固定基座辨识思路和 Go2 示例。本项目独立实现上述求解器，未移植 ROS 2 数据采集与 Isaac Lab 管线。方法背景见[机器人惯性参数辨识综述与 BIRDy 基准](https://www.mdpi.com/2076-3417/11/9/4303)和 [Storn 与 Price 的差分进化论文](https://doi.org/10.1023/A:1008202821328)。
