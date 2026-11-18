# GPR_Learning · PX4 v1.14.3

模块用固定频率悬停数据训练得到的 schema 3 模型，从目标陀螺仪 FIFO 的 y 轴角速度中扣除相位可重复的周期分量。操作者在适用的悬停工况下发出启用请求，软件依据频带、相位锁定和采样连续性决定何时扣除。

## 编译、启停和更新模型

在目标飞控的 `.px4board` 配置中加入 `CONFIG_MODULES_GPR_LEARNING=y`。使用标准 `rcS` 启动的固件会自动运行 `gpr_learning`。`GPR_ENABLE` 的出厂默认值为 `0`。

| PX4 命令 | 作用 |
| --- | --- |
| `param set GPR_ENABLE 1` | 发出启用请求，积累原始样本，完成频率和相位确认后才允许扣除。 |
| `gpr_learning status` | 查看模型编号、目标设备、当前频率、相位误差、相关度、锁定状态和扣除许可。 |
| `param set GPR_ENABLE 0` | 退出跟踪，驱动收到禁用状态后，后续样本按原始计数发布。 |
| `gpr_learning stop` / `gpr_learning start` | 停止或启动整个模块。重新启动后读取当前参数，重新建立相位。 |

同一架样机、同一传感器更新模型时，将离线结果中的 `px4/periodic_gpr_model.hpp` 覆盖到 `src/lib/gpr_compensation/periodic_gpr_model.hpp`，重新编译、刷写。系数、阶数、训练频率、允许频带和模型相关的跟踪参数都随这个文件更新。

## 样本与时间

`PX4Gyroscope::updateFIFO()` 先做传感器轴旋转，并统计原始整数样本的饱和次数。`GprCompensator` 从同一批数据取得原始 y，按下式恢复第 `j` 个点的采样时刻并计算补偿。`dt` 以微秒计，`scale` 是每个计数对应的 rad/s。

```text
t[j] = timestamp_sample - round((samples - 1 - j) * dt)
prediction[j] = predict_oscillation(phase(t[j]))
y_out[j] = saturate_int16(round(y_raw[j] - prediction[j] / scale))
```

有有效相位时，驱动保存该时刻实际生成的预测，和原始 y 一起送入 `gpr_gyro_raw`。允许补偿时修改 y，否则直接发布原始整数。公共 `sensor_gyro_fifo` 和梯形聚合得到的 `sensor_gyro` 共用这些输出样本，跨包积分沿用上一个实际输出点。估计器和角速度控制器从原公共链路读取结果。

FFT 和互相关在 `GPRLearning::Run()` 所在的工作队列里执行，共用 IMU 采样时间轴。第一次 FFT 需要完整的频谱窗口，频率有效后以冻结模型匹配初始相位。后续互相关需要积满模型设置的观测周期，并按自己的间隔更新。驱动按相邻采样时刻之差推进相位，每条校正只应用一次。状态消息分别记录心跳发布时间、最近观测采样时间、相位锚点时间和校正观测时间。

## 工程参数

`src/lib/gpr_compensation/GprConfig.hpp` 集中设置设备号、窗口容量、连续性阈值、调度、超时和锁定滞回。设备号 `6684690` 来自训练日志的 `sensor_gyro_fifo[0]`。板级移植时要核对驱动发布的设备号、旋转后的 y 轴和 `scale` 与训练输入一致。

当前配置使用 4096 点 FFT。频谱窗口内保留实测点，去均值、加 Hann 窗，再用三个相邻频点细化主峰。在线连续性阈值为标称采样间隔的 1.5 倍，时间倒退或跨过阈值时重新积累窗口。采样观测超时或跟踪任务心跳过期时停止扣除。离线训练可局部插值并使用更细的补零频率网格，回放覆盖率需结合这项差异解读。

跟踪历史与 FFT 工作区在模块启动时一次性分配，当前为 96 KiB，另有 32 包的内部 uORB 队列。POSIX 验证覆盖软件行为，板上执行耗时和可用内存需在目标固件上测量。
