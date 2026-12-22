# BMI088 三档 GPR · 扑旋翼机架 22001

MicoAir H743 V2 保留 BMI270 诊断，飞行选源和补偿目标沿用 BMI088。陀螺仪设备号 `6684690`，加速度计设备号 `6946834`。补偿只改变 BMI088 陀螺仪的部分轴。Yaw、加速度计、CH15、机架分配与控制器增益均不由此开关修改。

## 当前模型与采集

此版本已换用修翼后 `baseline2.0.ulg` 的双轴冻结模型。两档共享同一 Pitch 相位及系数。Pitch 模型 `0e6b8f3d381fbda5` 使用 7 阶，Roll 模型 `8bf5410c05dae010` 使用 6 阶，运行时不重新训练。训练基频 15.142 Hz，配置允许 14.617–15.708 Hz，实测训练频带仅 15.117–15.208 Hz，不能据此保证全频带性能。

- 来源日志 SHA-256 为 `8e8ccdaef16e0cc918dfeadbcaab9e2145412ed0558c20a7a3c849f00d94280b`，采集固件 `ae2809f`，CH10 全程低位。
- 训练程序 `Offline_GPR` 的 `training_channel_change` 版本 `6349086`。共用 wy 相位，28 个聚类中心，18–41.25 秒训练，41.55–50.10 秒选阶，50.40–63 秒留出评估。训练使用 255 个合格周期，留出 143 个合格周期。离线验证不包含机体闭环、功耗或目标板实时负载。
- 正式比较需采用新数据。A 为低位原始输出，B 为中位 Pitch，C 为高位 Pitch + Roll。以实际锁相及 applied_mode 分组，单独检查姿态跟踪、力矩指令和平均电功率。

后续若再次改变机体构型，建议单独采集新的训练数据。地面验证完成后，首份训练日志全程保持 CH10 低位，`GPR_ENABLE=1`，`SDLOG_PROFILE=257`。此时继续跟踪、预测并保留原始数据，不实际扣除。取稳定悬停段的 BMI088 `sensor_gyro_fifo`，X、Y 乘以 scale 作为 Roll、Pitch 的训练输入。离线选段需核对 `apply_mode=0`、`applied_mode=0` 和原始计数一致，剔除起降和明显调杆。另留独立的未补偿数据验证模型。原始采集不要求旧模型先锁相。

## 三档开关

飞控读取校准后的 `rc_channels.channels[9]`。发射机需要将一个物理三段开关输出到 CH10。固件不会改变发射机通道映射。以下数值适用于本版本的 `GPR_ENABLE=1`。

| CH10 归一化值 | 模式码 | 允许作用的轴 |
| --- | --- | --- |
| ≤ −0.5 | 0 OFF | 全部原样通过，跟踪继续 |
| −0.5 到 +0.5 之间，不含端点 | 1 PITCH | 仅 Y |
| ≥ +0.5 | 2 ROLL+PITCH | X、Y |

上电、重新启用或信号失效后需先收到有效低位。升档要求同一目标档位跨越至少 50 ms 的新遥控帧。降档在处理到该帧时立即生效。信号丢失、缺少 CH10、非有限值、时间戳无效或数据超过 100 ms 都撤销许可，恢复后先回低位。切换档位不会重置相位。实际扣除还要求状态新鲜、锁相、算法许可和采样有效。失锁期间旁路，若仍在中高位并恢复有效锁相，可自动恢复相应补偿。

## 台架核对与状态

刷写前备份参数，使用与 MicoAir H743 V2 匹配的自定义 PX4 包，断开动力电池。地面检查请拆桨，隔离扑翼动力，保持未解锁。参考 [PX4 v1.17 固件安装](https://docs.px4.io/v1.17/en/config/firmware) 和 [执行机构检查](https://docs.px4.io/v1.17/en/config/actuators)。

```text
param show SYS_AUTOSTART
param show GPR_ENABLE
param show SDLOG_PROFILE
listener sensor_selection
listener rc_channels
gpr_learning status
```

确认机架 22001、BMI088 选源和 CH10 方向。若需变更参数，在未解锁时设置 `param set GPR_ENABLE 1` 和 `param set SDLOG_PROFILE 257`，保存并重启后复查。出厂默认 `GPR_ENABLE=0`，此时停止 GPR 采集、预测和补偿，三档都不扣除。

每个位置停稳后重新运行 `gpr_learning status`，按低、中、高、中、低检查 `CH10 mode` 应为 0、1、2、1、0。台架无周期振动时 `locked` 和 `tracking permits` 为 0 属正常现象。用 `logger on`、`logger off` 短录检查日志，实飞训练前务必将 CH10 置低。该检查只验证选档，无法替代实机振动和闭环验证。

## ULog 与复现

- `gpr_phase_state.apply_mode` 为通过遥控有效性和升档确认后的选择。旧字段 `apply_enabled` 在 1、2 档都为真。原有 `compensation_allowed` 表示算法许可，`locked` 和 `correlation` 反映 Pitch 跟踪质量，不单独评价 Roll 的匹配程度。
- `gpr_gyro_raw.applied_mode` 记录在 `timestamp_sample` 实际执行的模式，0 为旁路，1 为仅 Pitch，2 为 Roll 和 Pitch。舍入到计数后，即使实际执行过补偿，单个样点也可能没有数值变化。
- `raw_samples[0:samples]` 保存扣除前的 Pitch 计数，`predicted[0:samples]` 保存同步 Pitch 预测值。新增 `raw_roll_last` 和 `predicted_roll_last` 只对应包末样点。计数乘 `scale` 转为 rad/s，预测量已经是 rad/s。只在 `prediction_valid` 为真时分析预测。观测到的 BMI088 通常每包一个样点。若一包多点，低位可用 FIFO 中完整的 X、Y，不要把 Roll 包末字段当作整包数组。
- 按 `device_id` 和 `timestamp_sample` 对齐 `sensor_gyro_fifo` 与 `gpr_gyro_raw`。默认日志配置已包含两个 GPR 主题，若使用自定义 `etc/logging/logger_topics.txt` 需检查上述主题是否保留。
- 更换模型时更新 `src/lib/gpr_compensation/periodic_gpr_model.hpp`。编译期检查要求双轴模型、Pitch 参考、Yaw 禁用。此机型的标称陀螺仪采样间隔为 1000 µs。更新模型后需重新构建与验证。

```sh
make micoair_h743-v2_default
python3 src/modules/gpr_learning/test/run_ch10_abc.py
python3 src/modules/gpr_learning/test/run_ch10_abc.py /path/to/baseline.ulg
```

主机测试使用标准 C++ 编译器和生成的 uORB 结构体，模拟同步发布与订阅。可选回放要求全程关闭补偿的单样点 BMI088 日志，依赖 pyulog 和 NumPy。主机回放保留日志缺口，不模拟飞控调度、整机响应和功耗。

## 样本与时间

`PX4Gyroscope::updateFIFO()` 先做传感器轴旋转，并统计原始整数样本的饱和次数。`GprCompensator` 从同一批数据取得各轴的原始计数，按下式恢复第 `j` 个点的采样时刻并计算补偿。`dt` 以微秒计，`scale` 是每个计数对应的 rad/s。

```text
t[j] = timestamp_sample - round((samples - 1 - j) * dt)
prediction[j] = offline_gpr::predict(phase(t[j]))
out[axis][j] = saturate_int16(round(in[axis][j] - prediction[j][axis] / scale))
```

上式逐轴应用于启用的分量，未启用轴原样通过。有有效相位时，驱动保存参考轴预测及其原始计数，并将 Roll 包末原始计数和预测一起送入 `gpr_gyro_raw`。允许补偿且 CH10 应用状态生效时修改所选通道，否则直接发布原始整数。公共 `sensor_gyro_fifo` 和梯形聚合得到的 `sensor_gyro` 共用这些输出样本，跨包积分沿用上一个实际输出点。估计器和角速度控制器从原公共链路读取结果。

**发布失败风险**：驱动直接在 FIFO 上逐轴扣除预测，保存参考轴原始计数和 Roll 包末计数。如果 `gpr_gyro_raw` 发布失败，后台会缺少这一包观测。驱动记录错误并重置本地相位，但不会回滚任何轴。当前包已补偿的样本仍会进入公共陀螺仪链路，后续采样须等到新的有效相位初始化后才能恢复补偿。

FFT 和互相关在 `GPRLearning::Run()` 所在的工作队列里执行，共用 IMU 采样时间轴。第一次 FFT 需要完整的频谱窗口，频率有效后以冻结模型匹配初始相位。后续互相关需要积满模型设置的观测周期，并按自己的间隔更新。驱动按相邻采样时刻之差推进相位，每条校正只应用一次。`gpr_phase_state` 分别记录心跳发布时间、最近观测采样时间、相位锚点时间和校正观测时间。

## 工程参数

`src/lib/gpr_compensation/GprConfig.hpp` 集中设置设备号、窗口容量、连续性阈值、调度、超时和锁定滞回。`sensor_gyro_fifo` 的设备号 `6684690`（`0x660012`）对应此板 SPI2 的 BMI088 陀螺仪，板级启动使用 `-R 6`，FIFO 标称采样间隔为 1000 µs。

当前配置使用 4096 点 FFT。频谱窗口内保留实测点，去均值、加 Hann 窗，再用三个相邻频点细化主峰。在线连续性阈值为标称采样间隔的 1.5 倍，时间倒退或跨过阈值时重新积累窗口。采样观测超时或跟踪任务心跳过期时停止扣除。离线训练可局部插值并使用更细的补零频率网格，回放覆盖率需结合这项差异解读。

跟踪历史与 FFT 工作区在模块启动时一次性分配，当前为 96 KiB，另有 32 包的内部 uORB 队列。板上执行耗时、可用堆和实飞补偿覆盖率需在目标飞控上测量。

## 与论文的方法对照

对照 Qian 等人的 [Learning Periodic Patterns and Developing Internal Models for Avian-Inspired Flapping-Wing State Estimation](https://ieeexplore.ieee.org/document/11349694/)，§II 和 §IV-A。

| 环节 | 继承的做法和差异 | 来源 |
| --- | --- | --- |
| 数据与学习 | 保留有限阶傅里叶周期核和相位域回归。论文在飞行中用滚动数据、圆周聚类和周期 GPR 更新加速度和角速度模型。本工程训练 FIFO 的模型所选通道（`wx` / `wy` / `wz`），按整周期去均值、独立拟合并按原始完整度融合，导出冻结的 schema 3 模型。 | 共享相位、多轴独立建模、固定频率悬停、离线训练与加权融合是此前约定。三阶配置、权重空间求解、Clenshaw 求值是此前实现。 |
| 频率 | 均采用滑窗基 2 FFT。论文在 `az` 与 `wy` 上使用 512 点和 1–8 Hz 实验频带，可融合两路估频。在线模块只用相位参考轴，以 1.28 s 实测窗口去均值、加 Hann 窗，补零至 4096 点并在 8–19 Hz 搜索，用三点插值估计峰位。补偿另外受模型适用频带约束。 | 单通道、FFT、限制补零长度并用三点插值是此前约定。具体窗口、谱峰质量判据和频带取自交付模型和工程配置。 |
| 相位 | 沿用单极低通、按时间差积分和互相关纠偏（式 11–12）。本工程用冻结模型对齐初相位，用一周期历史实测参考轴与当时生成的预测比较。两路去均值，峰值按重叠样本求和，相关质量按能量归一化。校正乘增益后按角度与单步推进量限幅。 | 初始化与校正的总体方法及使用历史预测是此前约定。归一化质量、限幅顺序、相位代号和一次性命令是工程实现。 |
| 补偿及下游 | 都使用“测量减预测”。论文将去振信号送入姿态估计，并进一步研究内部平动模型。本工程在公共 FIFO 出口对各启用轴分别扣除预测，复用 PX4 的估计器、角速度反馈和控制分配。 | 公共 FIFO 出口、两路共享与按锁定许可旁路为此前约定。会话、滞回、超时和断点数值为 v1.14.3 工程配置。 |
