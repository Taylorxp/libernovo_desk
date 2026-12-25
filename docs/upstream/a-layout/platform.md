> A @ fb06f62 原始层级说明（历史归档，路径、路由和任务不描述本仓）。当前入口见 [目标架构](../../ARCHITECTURE.md)。

# 平台层

`od2_platform` 是 OD2 新板唯一的板级硬件入口，负责 UART、GPIO、ADC、I2C1、TOF 菊花链和 M0603 供电桥安全电平。

应用层不得直接包含 ESP-IDF GPIO、UART、ADC 或 I2C 驱动头文件。引脚和产品运动边界统一定义在 `od2_board.h`。

平台初始化为每一项资源返回独立结果；UART1、UART2、限位、ADC 或 TOF 单项失败时，其他模块仍继续启动并记录故障。

上电必须先确保 M0603 AIN1/AIN2/BIN1/BIN2 为低电平，再初始化电机供电桥。GPIO3 和 GPIO46 属于 strap 脚，修改时必须复核启动电平。
