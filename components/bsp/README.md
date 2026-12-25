# OD2 板级平台

`od2_platform` 集中管理 OD2 新板所有硬件资源：

- UART1 JCB35N、UART2 M0603。
- GPIO41 低有效原点限位。
- M0603 供电桥安全电平和 nFAULT；电机电流由串口反馈解析，不使用 ADC。
- 压力膜 A=GPIO16、B=GPIO15；GPIO16 固定用作双路压力 ADC，不再承担 M0603 电流采样。
- I2C1 GPIO38/39；GPIO40 仅在多 TOF 配置时作为菊花链控制。

平台初始化返回每项资源状态，不因一个 UART 或 ADC 失败终止其他模块。`od2_platform_tray_bridge_safe()` 可重复调用，用于启动失败和停机时恢复断桥安全态。

GPIO3/46 为 strap 引脚，GPIO47/48 为 M0603 串口，任何新功能不得复用这些引脚。
