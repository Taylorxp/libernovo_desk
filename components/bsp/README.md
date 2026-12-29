# OD2 板级平台

BSP 的公开接口在 include，板卡配置和实际资源所有者在 src。板级启动编排优先尝试断桥安全电平，再依次准备 UART1、UART2、限位和 ADC；各资源独立报告状态，不因一个失败终止其他模块。断桥预检失败不代表物理安全态成立，实际电机启动仍执行原安全检查及故障回收。

| 所有者 | 职责 |
|---|---|
| board_cfg.h | OD2 板级管脚，只允许 BSP 引用 |
| bsp_uart.c / bsp_gpio.c / bsp_i2c.c | 固定资源基础原语；UART / I2C 删除失败保持待清理状态 |
| bsp_desk.c | UART1 JCB35N 字节通道，9600 8N1 |
| bsp_tray_m0603b223.c | UART2 115200 8N1、供电桥上电时序及安全回收 |
| bsp_tray_limit.c | GPIO41 低有效限位，独立可重启 |
| bsp_keypad.c | GPIO5 DIO / GPIO6 CLK 开漏线与等待，不含 GN1650 协议 |
| bsp_pressure_film.c | ADC2 A=GPIO16/B=GPIO15，32 次转换截尾均值及原始饱和位 |
| bsp_tof.c | I2C1 GPIO38/39，GPIO40 多槽链路 |
| bsp_serial_port.c | USB Serial/JTAG |

设备初始化/回收由对应驱动串行调用；禁止采样在途时释放资源。板卡启动只准备资源，不开电机桥；电机驱动初始化检查安全配置、nFAULT，然后使能，失败尝试断桥并回收 UART2。GPIO3/46 为 strap 引脚。所有协议、运动范围和业务状态均不属于 BSP。
