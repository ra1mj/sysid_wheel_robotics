# Pegasus 四足机器人跨轨迹验证

[六份记录](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448/datasets/pegasus)与[模型](https://github.com/iit-DLSLab/sim2real-robot-identification/blob/253bf7ca53ca3519c20b58c27a8676a014441448/robot_model/pegasus/pegasus.xml)来自 IIT DLS Lab 的同一提交。这个实验检查同一个 C++ 辨识器能否用于另一种四足机器人，尤其是测试轨迹速度参数高于训练集时的角度预测。

## 复现

从仓库根目录运行，先按[主文档](../README.md)构建 `sysid`，确保 Python 已安装 NumPy 和与 C++ 相同版本的 MuJoCo。

```sh
python pegasus/verify.py ./build/sysid
```

脚本仅对固定版本的文件进行转换。它先校验 Git blob 哈希，再直接读取 Torch ZIP 中的数组，用 pickletools 检查 PD 增益，不执行 pickle。所有下载、CSV、模型和拟合报告都放在 `data/pegasus/`。默认运行四组实验，逐条结果写入该目录的 `results.csv`。只准备数据可加 `--prepare-only`。

也可以单独运行其中一组。

```sh
p=data/pegasus
./build/sysid --params "$p/bounds.txt" --huber 0.02 --out "$p/upstream_huber" \
  --train "$p/excitation_2.csv" --train "$p/excitation_3.csv" \
  "$p/upstream.xml" "$p/excitation_1.csv" \
  "$p/excitation_4.csv" "$p/excitation_5.csv" "$p/excitation_6.csv"
```

## 实验设置

- 12 个关节，每段 4800 帧，步长 0.005 秒。第 1、2、3 段共同拟合，激励速度系数依次为 0.5、0.4、0.6。第 4、5、6 段只评分，速度系数依次为 0.7、0.8、0.9。六段的激励随机种子各不相同。
- 参照上游 [common.py](https://github.com/iit-DLSLab/sim2real-robot-identification/blob/253bf7ca53ca3519c20b58c27a8676a014441448/sysid_mujoco/common.py)，固定基座，关闭碰撞，去掉基座传感器与关键帧。保留力矩限幅与关节范围，按照记录采用 Kp=120、Kd=6 的位置控制器，目标速度均为 0。
- 每段从实测首帧独立初始化，后续仅重放目标位置，完整回放 24 秒。目标函数只使用角度误差。LM 最多 20 轮，分别使用平方损失与阈值 0.02 rad 的 Huber 损失。验证时载入各次输出的 `fitted.mjb`，通过 Python MuJoCo 单独重放三条测试轨迹，核对角度和速度 RMSE。
- `upstream` 保留源 XML 已有的关节参数。`uniform` 将所有关节的阻尼、附加惯量、干摩擦初值分别设为 0.2、0.5、3。两组使用相同的搜索范围，依次为 [0, 7]、[0, 2.5]、[0, 14]。其他模型参数保持一致。

## 结果

下表是三条测试记录的合并 RMSE。各段长度相同，所以对三段 RMSE 的平方取均值再开根号。所有实验均以原始误差评分，包括训练使用 Huber 损失的实验。详见[逐段结果](results.csv)。

| 初值 | 训练损失 | 初始角度 rad | 拟合后角度 rad | 降幅 | 初始角速度 rad/s | 拟合后角速度 rad/s |
|---|---|---:|---:|---:|---:|---:|
| 统一 | 平方 | 0.051041 | 0.010000 | 80.41% | 0.539417 | 0.124362 |
| 统一 | Huber | 0.051041 | 0.009953 | 80.50% | 0.539417 | 0.124042 |
| 上游 | 平方 | 0.012051 | 0.009992 | 17.09% | 0.132789 | 0.124276 |
| 上游 | Huber | 0.012051 | 0.009947 | 17.46% | 0.132789 | 0.123972 |

从上游初值出发，Huber 比平方损失的合并角度 RMSE 低约 0.45%。两种方法都改善了全部三条测试轨迹的角度预测，但第 5 段角速度误差都略有上升。四次拟合的局部灵敏度秩均为 36/36，右前腿大腿关节 `FR_thigh_joint` 的阻尼都达到下界 0。边界值可能反映未建模效应，不能据此推断该关节无阻尼。

本实验只验证固定基座的公开记录回放。上游 XML 原有参数可能使用过这些记录，无法确认其原始标定数据划分。未进行新硬件试验或足地接触验证。
