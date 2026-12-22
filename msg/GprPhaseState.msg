# 跟踪任务到驱动的最新状态；心跳不能改变采样时间或重复施加相位校正。
uint64 timestamp                 # 状态/心跳发布时间，us
uint64 timestamp_sample          # 最近处理的真实采样时刻，us；用于观测新鲜度
uint64 session_id                # 每次启用生成的新会话
uint64 phase_anchor_timestamp    # 初始相位对应的采样时刻，不能随心跳更新
uint64 correction_timestamp      # 本次互相关窗口末采样时刻，us
uint32 device_id
uint32 phase_epoch               # 每次重新初始化递增；0 表示没有相位
uint32 correction_id             # 每条新校正递增；驱动仅应用一次
float32 frequency_hz             # 低通后的跟踪频率
float32 phase_anchor_rad         # phase_anchor_timestamp 对应的模型相位
float32 phase_error_rad          # 未乘增益、未限幅的互相关误差
float32 correlation              # 当前互相关质量
bool enabled                     # 操作者请求：允许采集原始历史
bool phase_initialized
bool locked                      # 跟踪器的滞回锁定状态
bool compensation_allowed        # 当前观测有效且锁定；不等同于 enabled
bool apply_enabled               # CH10 应用开关生效状态；不影响跟踪、预测或算法许可

uint8 MODE_OFF = 0
uint8 MODE_PITCH = 1
uint8 MODE_ROLL_PITCH = 2
uint8 apply_mode                 # CH10 request after RC validation, independent of phase lock
