# 电池端电压、功率和极化辨识

`battery_id` 从同步记录估计电池的有效开路电压、欧姆内阻及可选的一阶极化支路。输出的 CSV 由 [联合仿真](../../src/power.cpp) 直接读取。给电机模型用时，所有电压、电流和电阻应统一到同一电池包的端口。电气参数辨识以电流、SOC 和电池温度为已知输入。另有 thermal 子命令估计热容、散热系数并预测电池温度。

## 复现

在仓库根目录构建后执行。若仅需要本工具，`c++ -std=c++17 -O2 power/battery/main.cpp -o battery_id` 即可独立编译，下列命令中的可执行文件路径相应改为 `./battery_id`。

```sh
python3 power/battery/test.py build/battery_id --save data/battery/example
d=data/battery/example
./build/battery_id fit "$d/cold.csv" "$d/held.csv" "$d/battery.csv" --train "$d/hot.csv" --rc
./build/battery_id predict "$d/battery.csv" "$d/inputs.csv" > "$d/prediction.csv"
```

`fit` 的位置参数依次是训练记录、独立测试记录、输出模型。可重复传入 `--train` 追加不同温度或负载下的训练记录。各文件初始极化电压为零，宜从充分静置后开始记录。每个样本权重相等，采样频率和记录长度会影响各工况对拟合的贡献。测试数据仅评分。程序拒绝训练文件重复、训练和测试文件相同或模型覆盖输入。

fit 与 predict 的输入第一行为 `time,soc,temperature,current,voltage`。时间为严格递增的秒数，SOC 为 0 到 1 的小数，温度为电池传感器读数（℃），电流单位 A，**放电为正，充电或回馈为负**，端电压单位 V。`predict` 可省略最后一列及相应表头。不要混用三相电流、控制器母线电流与包含辅助负载的整包电流。

- 默认同时拟合 SOC 和温度对开路电压及内阻的影响。`--isothermal` 去掉温度项，适用于温度几乎不变的训练集。`--fixed-resistance` 进一步把内阻设为与 SOC 和温度无关的常数，电压模型仍保留 SOC 项。
- `--rc` 增加一阶极化。默认在 0.1 至 300 秒间搜索时间常数，可用 `--tau-min` 和 `--tau-max` 更改。要识别时间常数，电流应有覆盖相应时间尺度的变化和恢复段。最优值贴近边界会告警。
- `fit` 逐段报告端电压与端功率 RMSE、实测与预测净能量，以及预测放出和回收的 Wh。按前一帧功率乘实际采样间隔积分，末帧不外推。放出量与回收量均取正，净能量等于两者之差。回收量是到达电池端口的电能，不等于最终储存的化学能。
- `predict` 逐帧输出有效开路电压、内阻、极化压降、预测端电压、端功率、纯串联内阻热功率与是否处于训练范围。电压列即使存在也不会反馈到预测。模型会提示超出训练温度或 SOC 区间的样本。区间内也可能存在没有覆盖的工况组合。

## 模型与边界

令 s 为 SOC，T 为电池温度，I 为端电流，Vₚ 为极化压降。拟合文件各列名与下式一致，另保存训练范围。系数用 SI 单位，温度差用 ℃。

```text
E  = ocv + ocv_soc (s − 0.5) + ocv_temp (T − 25)
R  = r0  + r0_soc  (s − 0.5) + r0_temp  (T − 25)
V  = E − I R − Vₚ
P  = V I
a  = exp(−Δt / tau)
Vₚ[k+1] = a Vₚ[k] + (1 − a) rp I[k]
```

电流按左端保持。固定 tau 后，先生成单位极化电阻的滤波电流，再用 Givens QR 一次求出线性系数。启用 RC 模式后，在 log(tau) 上粗搜，再以黄金分割细化最佳区间。候选模型须通过秩检查、正内阻及正开路电压检查。省略极化时输出 rp=0、tau=1，tau 仅占位。模型接口见 [model.hpp](model.hpp)。

温度和 SOC 需要独立变化。若电池只在放电末期变热，程序即使通过秩检查，也可能把 SOC 曲率误认为温度效应。建议在相近 SOC 下对比多个温度和不同电流，并用另外一条任务轨迹验收。模型采用局部线性近似和一个固定时间常数，不含滞回、老化、低 SOC 拐点及 BMS 限制。辨识出的系数是端口等效量，不能直接推断材料热力学系数、允许放电功率或温度阈值。

## 识别电池包热容和散热系数

另准备两段带环境温度的同步记录，第一行为 `time,soc,temperature,current,ambient`。与电气记录相比，最后一列改为环境温度（℃）。温度列仍为电池传感器的实测值。电气模型以先前的 `fit` 结果为准，热参数用新的训练记录拟合，测试记录仅评分。

```sh
d=data/battery/example
./build/battery_id thermal "$d/profile.csv" "$d/heat_train.csv" "$d/heat_test.csv"
```

采用与联合仿真相同的单节点热模型。C 为热容（J/K），h 为散热系数（W/K），热时间常数为 C/h。电流和环境温度按前一帧保持，极化状态仍从零开始，初始温度取各段第一帧。

```text
Q = I² R + Vₚ² / rp           # rp=0 时去掉第二项，单位 W
T[k+1] = T[k] + (1 − exp(−Δt h / C)) (T_ambient + Q / h − T[k])
```

拟合时先用训练温度计算 R 和热源。给定热时间常数后，预测温度可拆成初温与环境驱动的基线，加上滤波热源乘 1/h。用最小二乘求出 1/h，在 1 至 86,400 秒范围内优化热时间常数。若结果贴近搜索边界或两个参数的局部灵敏度难以区分，则拒绝输出。宜包含显著升温及冷却过程。环境温度应独立测量，不能直接拿电池温度代替。

训练和测试评分都从初始温度向前递推，后续由预测温度计算内阻，实测温度只用于比较。输出 `capacity_J_K` 与 `cooling_W_K` 可填入联合仿真的 battery 配置项，`tau_s` 是热时间常数，区别于电压极化的 tau。`initial_hold_rmse_C` 是固定首帧温度的对照，`thermal_rmse_C` 是模型预测误差，均不计首帧。`extrapolated` 统计电气模型训练区间以外的输入步数。

合成测试在不同环境温度下独立训练和评分，热容真值 285 J/K、散热系数真值 1.6 W/K，恢复值分别约 285.135 J/K 和 1.59992 W/K。留出温度 RMSE 从保持初温的 2.172 ℃ 下降至 0.0122 ℃。该测试还人为改变测试段后续温度，检查模型是否偷用了观测。此模型未单独区分电芯内部温度、壳温以及测温探头延迟。下文的公开数据实验仅验证电压和功率预测，没有验证热容或散热系数。

## 公开单体实验

```sh
python3 power/battery/public.py build/battery_id
```

[验证脚本](public.py) 使用 Python 标准库下载五份 CSV，校验原数据集发布的 SHA-256。若已有原始 CSV，可传 `--raw 目录`。网络不可用时，所需文件为 567_US06.csv、556_US06.csv、551_US06.csv、576_HWFET.csv、556_HWFET.csv。默认将原始文件缓存于 data/battery/raw，转换后的数据、四组模型和逐段结果放入 data/battery。

数据来自 Philip Kollmeyer、Carlos Vidal、Mina Naguib、Michael Skells（2020）[LG 18650HG2 Li-ion Battery Data and Example Deep Neural Network xEV SOC Estimator Script, Mendeley Data V3](https://doi.org/10.17632/cp3473x7xv.3)，采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。脚本也可从[字节一致的镜像](https://github.com/ArpanBiswas99/Battery-State-of-Charge-Estimation/tree/486d31407fff83f831ac65dc01cba1949a94172c/dataset/LG_HG2_data)取回。处理保留 TABLE 驾驶阶段，按 Prog Time 排除重复时间，反转电流符号，以满电起步和名义容量 3 Ah 计算 SOC 代理值 `1 + Capacity/3`，首次低于 0.2 时截断。SOC 代理不补偿实际容量或温度影响。

只用标称 10 ℃ 和 40 ℃ 的 US06 驾驶记录联合训练，合计 65,073 帧。每种模型在三个测试文件上的参数文件逐字节一致。下表为[留出实验](results.csv)的端电压 RMSE，单位 mV。列名中的“有温度项”表示显式用电池实测温度校正 E、R，未启用时仍有 SOC 项。

| 留出记录 | 无温度项 R | 有温度项 R | 无温度项 1-RC | 有温度项 1-RC |
|---|---:|---:|---:|---:|
| US06，25 ℃ | 41.51 | 41.75 | 31.07 | 31.10 |
| HWFET，10 ℃ | 39.75 | 30.65 | 48.06 | 20.08 |
| HWFET，40 ℃ | 50.87 | 21.27 | 36.42 | 17.36 |

**温度修正在两条 HWFET 上改善明显，在 25 ℃ 的 US06 上没有降低电压误差。** 1-RC 模型加入温度项后，10 ℃ 与 40 ℃ 的 HWFET 端功率 RMSE 分别从 0.138 降到 0.056 W、从 0.097 降到 0.041 W。10 ℃ 的 HWFET 有 2,315/46,546 帧温度低于训练下界，最低 8.833 ℃，训练下界 9.149 ℃，仍全部计入评分。

这些结果只反映一节 LG HG2 单体在给定电流和温度下的端口预测。各记录使用的驾驶工况与温度组合有限，未经电池包、整车或机器人实测验证。不要直接将此单体标定文件作为机器人整包参数。

[离线合成测试](test.py) 还覆盖非等间隔采样、不同温度、回馈、参数精度、能量积分、只读输入预测、测试电压扰动、错误单位范围、非有限数值、重复时间与数据秩不足。
