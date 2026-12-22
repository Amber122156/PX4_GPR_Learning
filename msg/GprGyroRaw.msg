# 驱动到跟踪任务的内部通道：相位参考轴的原始计数和当时实际生成的历史预测。
uint64 timestamp                 # 本消息发布时刻，us
uint64 timestamp_sample          # FIFO 最后一个点的采样时刻，us
uint64 session_id                # 本次启用会话，回显跟踪状态中的值
uint32 device_id
uint32 phase_epoch               # 回显驱动收到的初始化代号；预测无效时也回显，以通知该代号已失效
float32 dt                       # FIFO 内相邻样本间隔，us
float32 scale                    # 整数计数到 rad/s 的转换系数
float32[32] predicted            # 各采样时刻生成的周期预测，rad/s；禁止事后重算
int16[32] raw_samples            # 扣除前的原始计数
uint8 samples
bool prediction_valid            # 本包预测均有效；尚未初始化或数据中断时为 false

# Roll companion for the sample at timestamp_sample. BMI088 normally publishes one sample per packet.
float32 predicted_roll_last      # rad/s; valid only when prediction_valid
int16 raw_roll_last              # Roll counts before subtraction, at timestamp_sample
uint8 applied_mode               # actual subtraction at timestamp_sample: 0 off, 1 pitch, 2 roll+pitch

uint8 ORB_QUEUE_LENGTH = 32
