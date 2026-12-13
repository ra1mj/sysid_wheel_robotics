# mjlab 五机型仿真与参数恢复

**只用关节目标和编码器角度，能否找回动力学模型里被改动的附加惯量？** 我们用 [mjlab](https://github.com/mujocolab/mjlab) 的 `Simulation.step()` 在 MuJoCo Warp 的 CPU 后端生成运动，用本仓库的 C++ `sysid` 拟合，再将辨识值写回 mjlab，回放一条独立的降频轨迹。

每台机器人检查 3 个关节，做 6 组对照，共 30 组。另有 3 组浮动基座接地测试。所有运动都是仿真生成的，模型中的附加惯量、编码器分辨率和部分控制参数属于实验设定。

[30 组指标](identification.csv) · [90 个逐轴结果](parameters_by_axis.csv) · [接地结果](contact.csv) · [测试代码](run.py)

![左侧为 12 位编码器下各机型最差关节相对误差，右侧为两台轮臂底盘相对静止组的前移曲线](summary.png)

## 结果

表中为每台机器人三个被辨识关节中**最大的附加惯量相对误差**，越低越好。LM 为局部阻尼最小二乘，Hybrid 为差分进化搜索后接 LM，区间表示考虑读数舍入误差。前两列各训练 1 段，后四列使用相同的 3 段训练数据。

| 机型 | 16 位 LM | 12 位 LM | 12 位 LM × 3 | 12 位 Hybrid × 3 | 12 位 LM × 3 加区间 | 12 位 Hybrid × 3 加区间 |
|---|---:|---:|---:|---:|---:|---:|
| PiPER | 0.091% | 0.295% | 0.201% | 0.201% | 0.327% | 0.203% |
| OpenArm V1 | 0.255% | 0.713% | 0.613% | 0.607% | 0.226% | 0.166% |
| Unitree G1 | 0.943% | 16.75% | 2.55% | 2.55% | 0.763% | 0.237% |
| Gento Luna | 0.275% | 3.46% | 1.09% | 1.09% | 0.0077% | 0.032% |
| Galbot One Golf | 0.372% | 24.62% | 46.26% | 14.21% | 53.65% | 1.212% |

**更多轨迹不保证更好的参数。** Galbot 的 12 位普通 LM 从一段增加到三段后，左臂第四关节的估计值从 0.07477 变成 0.08776 kg·m²，离注入值 0.06000 更远。只换区间损失也没能解决问题。混合优化加区间损失时，该关节恢复至 0.059995，最差项转为第一轮。PiPER 的普通 LM 和 Luna 的区间 LM 都有比混合方案略好的情形。

**不要单靠量化角度的 RMSE 决定是否换参数。** 对同一条 Galbot 验证轨迹，12 位三段普通 LM 和混合区间方案在 C++ 侧的全轴 RMSE 分别为 0.35348 和 0.35384 mrad，几乎一样。重新放回 mjlab 后，三条目标轴相对未量化仿真真值的 RMSE 分别为 0.02971 和 0.00218 mrad。在真机上没有这种真值，应以独立工况、实际任务误差和参数重复性共同验收。

### 站立与轮臂联动

[接地测试](contact.py) 使用原始名义参数，与前面的固定基座拟合分开运行。两个并行环境先静置 2 秒，其中一个保持静止，另一个运动 2 秒。G1 保持站姿并摆动右肘，两台轮臂机器人同时驱动车轮与一侧手臂。位移扣除了静止对照的同期漂移。

| 机型 | 广义速度维数 / 执行器数 | 相对 X 位移 | 最大基座倾角 | 最少地面接触点 | 摆臂跟踪 RMSE |
|---|---:|---:|---:|---:|---:|
| Unitree G1 | 35 / 29 | 0.37 mm | 0.198° | 28 | 0.00350 rad |
| Gento Luna | 36 / 30 | 61.55 mm | 0.0056° | 8 | 0.00685 rad |
| Galbot One Golf | 83 / 27 | 144.91 mm | 0.0439° | 4 | 0.01564 rad |

接触测试采用 2 ms 步长和重力。运动组叠加幅值 0.08 rad 的正弦关节命令，移动底盘另加峰值 1 rad/s 的平滑轮速脉冲。两台底盘轮径和传动布局不同，位移不能作为性能排名。G1 未做步行测试。这里仅检查短时站姿、接地和执行器响应，未检验长期平衡、抓取、复杂地形或轮胎滑移。

## 复现

**两个环境分开安装。** [主项目](../README.md#可选的-mujoco-构建与测试) 用原生 MuJoCo 3.5.0 构建 C++ 可执行文件。mjlab 1.6.1 使用另一套 MuJoCo 3.11.0 与 MuJoCo Warp 3.11.0。两个进程用 XML 和 CSV 交换数据，不跨版本传递 MJB。

先在仓库根目录按主文档生成 `build/sysid`，再执行下面的命令。本次使用 Apple M4、macOS arm64、Python 3.13 的 CPU 后端。首次运行需要联网下载源文件并编译 Warp 内核。Luna 的 RAR 需要 bsdtar、unrar、7zz 或 7z 之一。所有脚本均为离线仿真，不连接真机。

```sh
python3.13 -m venv .venv-mjlab
.venv-mjlab/bin/python -m pip install -r mjlab_tests/requirements.txt
.venv-mjlab/bin/python -m mjlab_tests.run --out data/mjlab/benchmark
.venv-mjlab/bin/python -m mjlab_tests.plot data/mjlab/benchmark
```

只测机械臂可以加 `--robots piper openarm`。其他名称为 `g1`、`luna`、`galbot`。`--skip-ground` 可跳过接地场景。`--sysid` 指定 C++ 程序。每组运行建议用独立的 `--out` 目录，重名输出会覆盖。绘图脚本需要全部五台的辨识结果和两台轮臂的接地轨迹。

### 只重做一次 C++ 拟合

完成上面的仿真后，下面的命令直接读取 Galbot 的 12 位合成日志。`--encoder-ticks` 使用输出轴**每转有效计数**，4096 对应本例中的 12 位舍入模型。该选项默认关闭，不需要额外传感器。

```sh
p=data/mjlab/benchmark/galbot
r=$p/12bit_3train_hybrid_interval
./build/sysid --onboard --from-rest --solver hybrid --encoder-ticks 4096 \
  --params "$r/params.txt" --train "$r/extra_1.csv" --train "$r/extra_2.csv" \
  "$p/bench.xml" "$r/train.csv" "$r/test.csv" --out "$p/refit"
```

## 测试设计与适用范围

1. **固定基座**。保留刚体惯性和主要驱动关节，锁定夹爪与全向轮的被动滚子，移除碰撞几何和浮动基座。每台只改动下表所列三轴的 `armature`。相对名义值，依次乘 1.8、0.6、1.5，搜索边界为各自名义值的 0.2 至 3 倍。其他参数保持已知。
2. **生成记录**。mjlab 同时推进四个环境，三段升频训练、一段降频验证。每段 2 秒，250 Hz 采样，共 501 帧。两台机械臂物理步长 1 ms，其余 2 ms。每段从已知初始姿态静止起步。C++ 只读取时间、各轴控制目标和相对初始姿态舍入的关节角。没有力矩、加速度、电流或未来状态作为拟合输入。
3. **分辨率与算法对照**。16 位取每转 65,536 计数，12 位取 4,096 计数。训练时，普通损失直接使用关节角残差 e，区间方法改用 `e − 0.999 × clamp(e, −π/N, π/N)`，N 为每转计数。区间内保留 0.001 倍微弱斜率。只有训练时的 hinge 角度使用此变换，输出误差均按原始读数计算。所有轴共用 N，混合分辨率、已滤波角度或明显非量化误差需要重新检验此假设。
4. **交叉复核**。`cpp_*_rad` 是 C++ 整段回放与量化观测之间的全轴误差。`lab_*_rad` 是将辨识结果写回 mjlab 后，三条激励轴与未量化真值之间的整段误差。初步试验发现误差后，最终改用新的降频轨迹评分，各组使用同一条验证运动。`max_relative_error` 为三轴中最大的 `abs(估计值/注入值 − 1)`，CSV 存储小数。
5. **验收**。检查状态和仿真时间、指令边界、激励幅度、灵敏度秩与训练测试划分。16 位回归检查要求两套回放误差均下降、单轴最大相对误差低于 10%、无参数触界。12 位是敏感性实验，所有结果均保留。接地检查验证没有重置或缓冲区溢出，运动期间保持接触，基座未倾倒，手臂有实际响应。阈值见[代码](contact.py)，均为仿真回归条件。

辨识只覆盖指定轴在已知模型上的附加惯量。这里只模拟编码器舍入，未加入真实驱动器延迟、柔性、温漂、丢包或额外测量噪声。不能从这些结果推断实体机器人的参数、设备安全限值或性能。

## 模型来源及处理

仓库只发布准备脚本与测试结果。第三方模型保存在本地 `data/mjlab/`，由[模型转换脚本](models.py)按固定提交和 Git blob 哈希验证，或由 [Luna 脚本](mobile.py)核验 RAR 与 URDF 的 SHA-256。使用和再分发模型请遵守各自的许可和厂商条款。

| 公开来源 | 辨识台架轴数 | 三条激励轴（按注入顺序） | 处理 |
|---|---:|---|---|
| [AgileX PiPER](https://github.com/agilexrobotics/agx_arm_urdf/blob/680fa925cd00db7e2628563d2edc5540963045de/piper/urdf/piper_description.urdf) | 6 | joint2、joint4、joint6 | MIT。保留 URDF 刚体惯性，补充合成位置伺服和关节参数 |
| [Enactic OpenArm V1](https://github.com/enactic/openarm_mujoco/tree/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/v1) | 7 | openarm_joint2、4、6 | Apache-2.0。取单臂配置，台架测试锁定两根夹指 |
| [Unitree G1 · MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/98a70c569c4c1b6da467a20012f766ee1f8dc521/unitree_g1) | 29 | left_knee_joint、waist_yaw_joint、right_elbow_joint | BSD-3-Clause。由 g1_mjlab.xml 和同版 g1.xml 的位置控制器与站姿组成，接地时保留浮动基座与碰撞体 |
| [Gento Luna V3.0 M6S Lite 615](https://docs.gentorobotics.ai/zh-CN/resources/downloads/) | 30 | front_left_wheel_joint_2、Joint4_L、Joint4_R | [厂商 RAR](https://drive.google.com/file/d/1TI9ym7_AgNV4ooiP4G5pZF_GJTMXukRV/view)。无腕相机与末端工具，保留 47 个连杆和转动限位，使用合成伺服。接地时用半径 70 mm、半宽 21 mm 的圆柱近似轮胎，仅轮胎与地面接触 |
| [Galbot One Golf](https://github.com/GalaxyGeneralRobotics/galbot_one_golf_description/tree/2d496b053f0d4e9e2688f59fac66022f447226be) | 25 | wheel1_joint、left_arm_joint4、right_arm_joint4 | Apache-2.0。取带轮 MJCF，移除视觉与网格碰撞。接地时保留浮动基座、4 个主轮、40 个被动滚子、球形滚子碰撞和夹爪约束 |

原始 Gento 压缩包下载不可用时，可把对应版本的原始文件放在 `data/mjlab/mobile/luna.rar` 或 `data/mjlab/mobile/luna.urdf`。脚本只读取指定 URDF 成员并核对哈希。如果厂商更新了文件，需先审查新版本，不应直接跳过校验。
