# 用日常日志持续辨识

一台机器人一个本地参数库。每次任务结束后放入一份完整 CSV，程序会从上一份合格记录拟合参数，再用新记录检验。如果结果改善，只更新通过的通道。其他轴继续使用原有参数。全程使用现有遥测，C++ 做电机和能耗拟合，Python 标准库负责筛选、静止零偏估计与 SQLite 版本管理。

**更新范围是本机离线参数库。** 程序不接入总线，不发送运动指令，也不会把新参数下发到控制器。后续任务到来时，参数库里的当前版本会自动参与对比。仿真或控制软件要使用这些结果时，可读取导出的参数文件。

## 先跑四次合成任务

在项目根目录执行。示例使用 Python 3.9 或更新版本和 C++17，不依赖 MuJoCo。已有完整构建时，也可以把 `build/sensors` 换成 `build`。

```sh
cmake -S . -B build/sensors -DWITH_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j 4
python3 onboard/test_daily.py build/sensors --save data/daily-demo
python3 onboard/daily.py --robot demo --bin build/sensors watch data/daily-demo/inbox --once
python3 onboard/daily.py --robot demo report
python3 onboard/daily.py --robot demo export data/demo-parameters
```

`--save` 和 `export` 使用新目录，防止冲掉已有结果。测试脚本的回退实验使用独立临时参数库。示例中的 `demo` 只装入四次合成任务，和真实机器人分开存放。

| 任务 | 合成条件 | 结果 |
|---|---|---|
| 1 | 左轮增益 11，陀螺 Z 轴零偏 0.009 rad/s | 等待一份独立记录 |
| 2 | 同一组参数，换一条轨迹 | 建立 v1 |
| 3 | 增益变为 8，零偏变为 0.015 rad/s | 上一段的参数不能解释变化，保留 v1 |
| 4 | 新参数保持，运动节奏再次改变 | 第三段拟合的参数通过验证，建立 v2 |

第四段中，旧版与候选的左轮速度 RMSE 分别为 1.2593 和 0.000077 rad/s，静止角速度均值的 RMSE 分别为 0.00634 和 0.000184 rad/s。合成数据的生成方程与辨识模型接近。实机可能有未建模的摩擦、载荷、滑移或控制器变化，需要用本机数据重新评估。

## 接入现有日志

按[车载日志格式](README.md)导出已解码的 CSV。最少可以只有一个速度轴的指令和累计角度。

```csv
time,u:left,q:left
```

已有双轮、驱动器电流和温度、陀螺仪时，可用下面的表头。没有的列直接省略，间歇更新的读数可以填 `?`。时间为严格递增的秒，角度为展开的弧度。用独立编号区分机器人、传动配置和控制模式。

```csv
time,u:left,q:left,iq:left,temp:left,u:right,q:right,iq:right,temp:right,gz
```

| 通道 | 读取现有信号 | 产物和边界 |
|---|---|---|
| speed | 有符号速度指令 u、角度 q | 指令到转速的延迟、时间常数、增益、死区。位置目标不能当速度指令 |
| current | 目标 iq_cmd、带符号实测 iq，单位 A | 电流响应，不要求编码器。采样不足时无法分开各段延迟 |
| iq | q、带符号反馈 iq，可选 temp，单位 ℃ | 惯量、阻尼、干摩擦相对力矩常数的系数和偏置，条件允许时加温度斜率 |
| motor_A、tau_est | q，加相应的反馈电流或驱动器力矩估计 | 单独存储各自单位的等效模型。估计力矩仍是代理量 |
| gyro | 至少两个 q 轴，加 gx、gy、gz 中的可用轴，单位 rad/s | 多次停车的陀螺零偏。已有加速度、速度和指令也参与排除运动。不能辨识绝对航向 |
| energy | 全部 q 和各轴 iq 或 u，再加整包 wh、ah 与 bus_V、或 bus_V 与 bus_A 之一 | 5 秒窗口功率模型。无有效 BMS 数据时跳过，驱动器电流不充当电池电流 |

多轴耦合、负重与姿态变化会影响等效系数。不要把腰部重力或其他关节引起的电流变化直接解释为该轴摩擦变化。常规运动不能保证辨识出完整的连杆惯量、轮载或翻倒极限。

### 自动接收

```sh
mkdir -p data/inbox/robot-01
python3 onboard/daily.py --robot robot-01 --bin build/sensors watch data/inbox/robot-01
```

日志生产端先写 `20261213-001.csv.part`，写完关闭，再在同一目录改名为 `20261213-001.csv`。每个文件是一趟独立任务。程序按文件名排序，每 10 秒扫描一次，忽略隐藏文件和未完成的扩展名，按 Ctrl+C 停止。已知厂商格式可在 `watch` 前添加 `--source odrive`、`--source unitree` 或 `--source xm430`。使用与导出字段匹配的来源。

已有按时间排序的文件也可直接传给 `ingest`。先后顺序由调用方或文件名决定，文件内时间可以从零重新开始。程序检查文件 SHA-256 和每个通道选中数据的指纹，过滤改名、时间平移等重复记录。它不能保证识别任意重叠裁剪、重新采样或乱序的记录。请不要在输入目录中混放原始记录和同一趟任务的派生文件。

```sh
python3 onboard/daily.py --robot robot-01 --bin build/sensors ingest shift-01.csv shift-02.csv
python3 onboard/daily.py --robot robot-01 report
python3 onboard/daily.py --robot robot-01 status
python3 onboard/daily.py --robot robot-01 history
```

### 何时接受新值

- **运动选择**。各轴独立筛选，缺样或相邻时间间隔偏离中位数超过 10% 时切断。响应和负载每轴每次保留一段双向变化充足的连续数据，至少 100 帧、3 秒，最多约 120 秒或 15,000 帧。速度模型还需从短暂停稳开始。低频温度只向前保持至多 1 秒。
- **静止零偏**。每次至少两段静止，各持续 1 秒以上并含至少 20 个样本，中间须有编码器运动。使用训练段各次停车均值的中位数，验证时检查每次停车与该值相差不超过 0.005 rad/s。假定编码器覆盖实际运动轴，地面静止。整车被搬运或随平台缓慢旋转仍可能造成误判。
- **跨任务验证**。当前一段只用来评分时，拟合看不到它的响应。验证结束后，该段才可成为下一次拟合的训练数据。旧模型以冻结参数在本次验证段重新评分。默认候选 RMSE 比简单基线和已有模型均降低超过 5% 才接受，首次建模只比基线。用全局选项 `--min-gain 0.1` 可把门槛改为 10%。响应的基线为纯比例，负载与能耗为训练均值，陀螺为零补偿。
- **额外检查**。拒绝响应参数触及搜索边界、增益变号、非物理负载系数或温度模型外推。温度模型还需优于固定系数。能耗要求至少 60 秒且首尾有整包参考，每段至少 12 个窗口，特征不越界，净电量误差不能增加。缺少合格数据时旧模型保持原值。阈值只用于离线筛选。
- **限制**。采用相邻合格记录滚动拟合，未做逐帧递推。程序一次读入一份 CSV，长时间运行请按独立任务分文件。更新只证明当前留出段改善，无法保证所有历史工况都改善。

## 查看、导出和恢复

`report` 给出最近十份导入的中文表格。`history` 保留每次版本、日志哈希、决策和原因，`status` 显示当前生效版本、参数和等待下一段验证的通道。三者均可重定向到文件。

```sh
python3 onboard/daily.py --robot demo export data/demo-v1 --version 1
python3 onboard/daily.py --robot demo rollback 1
python3 onboard/daily.py --robot demo status
```

导出目录包含 `manifest.json`、逐通道的 CSV 参数和对应训练、验证记录标识。响应参数可交给 `response_id --predict` 或 `response_id --evaluate`，负载参数可交给 `current_id --evaluate` 并指定相同的 `--signal`，整包模型可交给 `onboard_energy_id predict` 或 `evaluate`。这些单项工具读取各自格式的测试段，详见[响应](../response/README.md)、[负载](README.md)和[能耗](../onboard_energy/README.md)。陀螺仪的校正值为原始读数减去 `bias_rad_s`。

一次导入使用一个 SQLite 事务。通过的通道一起生成新快照。回退会追加一个版本、清空待训练片段并保留历史和去重记录。v0 表示空库。默认文件为 `data/fleet/<机器人编号>.sqlite3`，可用全局选项 `--store` 更换目录。数据库含日志文件名、摘要、历史参数、评分及每通道最近一份压缩的训练数据，应按原始日志管理。仓库默认忽略 `data/`。

导出的快照也可以[生成 ONNX 部署包并用 C++ 验证](../deploy/README.md)。模型切换由部署端显式选择版本。
