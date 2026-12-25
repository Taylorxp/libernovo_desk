# GP2AP04VT 纯逻辑

驱动私有的 [gp2ap04vt_logic.h](gp2ap04vt_logic.h) 提供三槽 TOF 的地址、距离滤波、过近判定、有效偏移和校准轮询规则。

逻辑不访问 I2C、GPIO、FreeRTOS 或日志，可在主机测试中直接编译。移植层负责输入真实寄存器样本并执行上述规则。

逻辑层最多支持三槽，实际槽数由 TOF 驱动按 `CONFIG_APP_TOF_SENSOR_COUNT` 传入，当前配置为 1。
