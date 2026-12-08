# BMI088 单 IMU GPR · 扑旋翼机架 22001

模块用固定频率悬停数据训练得到的 schema 3 模型，从目标陀螺仪 FIFO 的 y 轴角速度中扣除相位可重复的周期分量。操作者在适用的悬停工况下发出启用请求，软件依据频带、相位锁定和采样连续性决定何时扣除。

MicoAir H743 V2 的两颗板载 IMU 都启动。BMI270 继续发布原始传感器数据，可用 `bmi270 status` 或 `listener` 做诊断。姿态估计和控制按设备号使用 BMI088 陀螺仪 `6684690` 和加速度计 `6946834`。GPR 只处理 BMI088 陀螺仪。原始陀螺仪以 1000 Hz 采样，logger 按设备号保存 BMI088 FIFO，实例编号由发布顺序决定。

基线采集时设置 `GPR_ENABLE=0` 和 `GPR_APPLY=0`，将 `SDLOG_PROFILE` 设为 `257` 后保存、重启。用 `listener sensor_selection` 核对实际选源，并在 `sensor_gyro_fifo` 中检查 BMI088 的 `dt ≈ 1000 µs`。在未解锁状态可以用 `logger on`、`logger off` 短录台架 ULog。扑旋翼机架为 SD 写入配置 128 KiB 缓冲。先检查短日志的样本完整度，再采目标工况的悬停段。

内置模型来自旧 500 µs 数据。当前 1000 µs FIFO 会按采样间隔跳过该模型。离线模型需用当前固件录到的 1000 µs BMI088 数据重新训练。更新模型后先用 `GPR_ENABLE=1`、`GPR_APPLY=0` 观察预测。

## 编译、启停和更新模型

MicoAir H743 V2 的默认板级配置已启用 `CONFIG_MODULES_GPR_LEARNING=y`，构建命令为 `make micoair_h743-v2_default`。使用标准 `rcS` 启动的固件会自动运行 `gpr_learning`。`GPR_ENABLE` 和 `GPR_APPLY` 的出厂默认值均为 `0`。

| PX4 命令 | 作用 |
| --- | --- |
| `param set GPR_ENABLE 1` | 启用采集、跟踪和预测；是否实际扣除还取决于 `GPR_APPLY` 和原有算法许可。 |
| `param set GPR_APPLY 0` | 关闭实际扣除；跟踪和预测继续，预测补偿值仍供日志记录，公共陀螺仪链路输出原始样本。 |
| `param set GPR_APPLY 1` | 允许实际扣除；仅在 `GPR_ENABLE=1` 且满足原有锁定、有效性与超时条件时应用。 |
| `gpr_learning status` | 查看模型编号、目标设备、当前频率、相位误差、相关度、锁定状态、算法扣除许可和人工应用开关。 |
| `param set GPR_ENABLE 0` | 退出跟踪，驱动收到禁用状态后，后续样本按原始计数发布。 |
| `gpr_learning stop` / `gpr_learning start` | 停止或启动整个模块。重新启动后读取当前参数，重新建立相位。 |

同一架样机、同一传感器更新模型时，将离线结果中的 `px4/periodic_gpr_model.hpp` 覆盖到 `src/lib/gpr_compensation/periodic_gpr_model.hpp`，重新编译、刷写。系数、阶数、训练频率、允许频带和模型相关的跟踪参数都随这个文件更新。

## 补偿应用开关与日志验证

`GPR_ENABLE` 控制跟踪会话，`GPR_APPLY` 只控制最终是否从目标陀螺仪 y 轴样本中扣除预测值。两个参数均可运行时修改，无需重启。单独切换 `GPR_APPLY` 不清空历史、不重置相位、不重新建立会话；驱动收到更新后的状态后，按 FIFO 包切换应用方式，已经发布的样本不回改。

| `GPR_ENABLE` | `GPR_APPLY` | 实际效果 |
| --- | --- | --- |
| 0 | 0 或 1 | 停止跟踪和预测，不应用补偿；不会持续生成新的预测日志。 |
| 1 | 0 | 正常运行跟踪与预测，满足锁定条件也不扣除；用于先观察补偿值。 |
| 1 | 1 | 正常运行跟踪与预测，满足原有算法许可及驱动有效性检查时才扣除；失锁或超时仍旁路。 |

先执行 `param set GPR_APPLY 0`，再执行 `param set GPR_ENABLE 1`，在适用工况下采集日志。确认预测补偿的幅度、方向、相位和锁定稳定性后，执行 `param set GPR_APPLY 1` 允许应用。需要停止应用但继续观察时，执行 `param set GPR_APPLY 0`。

默认日志配置新增以下两个主题，按其发布频率记录，无需另建补偿消息：

- `gpr_gyro_raw`：`y[0:samples]` 是扣除前的原始整数计数，乘以 `scale` 得到 rad/s；`predicted_y[0:samples]` 是各真实采样时刻生成的预测补偿值，单位 rad/s。`prediction_valid` 为 false 时，不能把该包当作完整有效的预测。尚未初始化相位或数据中断期间不保证有有效预测。
- `gpr_phase_state`：`apply_enabled` 回显人工应用开关，`compensation_allowed` 保留原有算法许可含义；关闭人工开关时，算法许可仍可能为 true，便于检查是否已具备应用条件。`locked`、`correlation` 和 `phase_error_rad` 可用于分析跟踪质量。

`predicted_y` 表示模型计算值，不代表已经实际扣除。关闭应用时实际扣除为零；开启后仍须通过原有检查，实际整数输出还受舍入和 int16 饱和影响。如需逐点核对实际输出，可同时启用 `sensor_gyro_fifo` 日志，按目标 `device_id` 和采样时间与原始值比较。默认主题仅在 logger 正在记录时写入 ULog；若 SD 卡使用自定义 `etc/logging/logger_topics.txt` 替代默认列表，需在该文件中另行加入上述主题。

## 样本与时间

`PX4Gyroscope::updateFIFO()` 先做传感器轴旋转，并统计原始整数样本的饱和次数。`GprCompensator` 从同一批数据取得原始 y，按下式恢复第 `j` 个点的采样时刻并计算补偿。`dt` 以微秒计，`scale` 是每个计数对应的 rad/s。

```text
t[j] = timestamp_sample - round((samples - 1 - j) * dt)
prediction[j] = predict_oscillation(phase(t[j]))
y_out[j] = saturate_int16(round(y_raw[j] - prediction[j] / scale))
```

有有效相位时，驱动保存该时刻实际生成的预测，和原始 y 一起送入 `gpr_gyro_raw`。允许补偿且 `GPR_APPLY=1` 时修改 y，否则直接发布原始整数。公共 `sensor_gyro_fifo` 和梯形聚合得到的 `sensor_gyro` 共用这些输出样本，跨包积分沿用上一个实际输出点。估计器和角速度控制器从原公共链路读取结果。

FFT 和互相关在 `GPRLearning::Run()` 所在的工作队列里执行，共用 IMU 采样时间轴。第一次 FFT 需要完整的频谱窗口，频率有效后以冻结模型匹配初始相位。后续互相关需要积满模型设置的观测周期，并按自己的间隔更新。驱动按相邻采样时刻之差推进相位，每条校正只应用一次。`gpr_phase_state` 分别记录心跳发布时间、最近观测采样时间、相位锚点时间和校正观测时间。

## 工程参数

`src/lib/gpr_compensation/GprConfig.hpp` 集中设置设备号、窗口容量、连续性阈值、调度、超时和锁定滞回。`sensor_gyro_fifo` 的设备号 `6684690`（`0x660012`）对应此板 SPI2 的 BMI088 陀螺仪，板级启动使用 `-R 6`，FIFO 标称采样间隔为 1000 µs。

当前配置使用 4096 点 FFT。频谱窗口内保留实测点，去均值、加 Hann 窗，再用三个相邻频点细化主峰。在线连续性阈值为标称采样间隔的 1.5 倍，时间倒退或跨过阈值时重新积累窗口。采样观测超时或跟踪任务心跳过期时停止扣除。离线训练可局部插值并使用更细的补零频率网格，回放覆盖率需结合这项差异解读。

跟踪历史与 FFT 工作区在模块启动时一次性分配，当前为 96 KiB，另有 32 包的内部 uORB 队列。板上执行耗时、可用堆和实飞补偿覆盖率需在目标飞控上测量。

## 与论文的方法对照

对照 Qian 等人的 [Learning Periodic Patterns and Developing Internal Models for Avian-Inspired Flapping-Wing State Estimation](https://ieeexplore.ieee.org/document/11349694/)，§II 和 §IV-A。

| 环节 | 继承的做法和差异 | 来源 |
| --- | --- | --- |
| 数据与学习 | 保留有限阶傅里叶周期核和相位域回归。论文在飞行中用滚动数据、圆周聚类和周期 GPR 更新加速度和角速度模型。本工程只训练 FIFO 的 `wy`，按整周期去均值、独立拟合并按原始完整度融合，导出冻结的 schema 3 模型。 | 单通道、固定频率悬停、离线训练与加权融合是此前约定。三阶配置、权重空间求解、Clenshaw 求值是此前实现。 |
| 频率 | 均采用滑窗基 2 FFT。论文在 `az` 与 `wy` 上使用 512 点和 1–8 Hz 实验频带，可融合两路估频。在线模块只用 `wy`，以 1.28 s 实测窗口去均值、加 Hann 窗，补零至 4096 点并在 8–19 Hz 搜索，用三点插值估计峰位。补偿另外受模型适用频带约束。 | 单通道、FFT、限制补零长度并用三点插值是此前约定。具体窗口、谱峰质量判据和频带取自交付模型和工程配置。 |
| 相位 | 沿用单极低通、按时间差积分和互相关纠偏（式 11–12）。本工程用冻结模型对齐初相位，用一周期历史实测 `wy` 与当时生成的预测比较。两路去均值，峰值按重叠样本求和，相关质量按能量归一化。校正乘增益后按角度与单步推进量限幅。 | 初始化与校正的总体方法及使用历史预测是此前约定。归一化质量、限幅顺序、相位代号和一次性命令是工程实现。 |
| 补偿及下游 | 都使用“测量减预测”。论文将去振信号送入姿态估计，并进一步研究内部平动模型。本工程在公共 FIFO 出口只减 `wy`，复用 PX4 的估计器、角速度反馈和控制分配。 | 公共 FIFO 出口、两路共享与按锁定许可旁路为此前约定。会话、滞回、超时和断点数值为 v1.14.3 工程配置。 |
