# 模块命名空间与产品身份边界

C 没有原生命名空间，公开文件、函数、类型和常量使用**职责前缀**；不把产品名称当作通用代码的命名空间。目录决定 owner；前缀必须与 owner 对应。通用 C 排版仍遵循 B 的 [编码规范](coding_style.md)，不修改 B 规范原件。

| 所有者 | 命名规则 | 例子 |
|---|---|---|
| 应用契约、Control、Exchange、Tasks | `app_` / `APP_` | [app_control.c](../../components/application/core/app_control.c)、[app_exchange.c](../../components/application/exchange/app_exchange.c)、[app_task_table.c](../../components/application/tasks/src/core/app_task_table.c)、`app_command_t`、`APP_ENDPOINT_CONTROL` |
| 独立业务模块 | 专属职责前缀 | [gear.c](../../components/application/core/gear.c)、[command_history.c](../../components/application/core/command_history.c)、[pressure_guard.c](../../components/application/domain_services/pressure_guard.c)、[follow_service.c](../../components/application/domain_services/follow_service.c)、[keyboard_service.c](../../components/application/domain_services/keyboard_service.c)（历史 Keyboard 指小桌板，不是实体手控） |
| Device / 能力契约 | `device_`、具体能力或适配器名 | [device_ports.h](../../components/common/contracts/include/device_ports.h)、[tray_device.h](../../components/hardware/device/include/tray_device.h)、[m0603_device_adapter.c](../../components/hardware/device/m0603_device_adapter.c) |
| Driver | `drv_<器件>_` 或器件私有模块前缀 | [drv_m0603_link.c](../../components/drivers/m0603/drv_m0603_link.c)、[drv_m0603_config.c](../../components/drivers/m0603/drv_m0603_config.c)、[drv_gn1650.c](../../components/drivers/gn1650/drv_gn1650.c)；原 JCB35N、GP2AP04VT 私有模块保留型号前缀 |
| BSP | `bsp_` | [bsp_platform.c](../../components/bsp/src/bsp_platform.c)、[bsp_serial_port.c](../../components/bsp/src/bsp_serial_port.c) |
| 接入 | `ble_access_`、`ble_direct_`、`ble_mesh_`、`ble_ota_`、`d2_serial_protocol_` | [ble_direct_protocol.c](../../components/application/access/ble/ble_direct_protocol.c)、[ble_ota_jobs.c](../../components/application/access/ble/ble_ota_jobs.c)、[d2_serial_protocol.c](../../components/application/access/diagnostics/d2_serial_protocol.c) |
| Network SDK owner | `net_ble_`、`net_npl_` | [net_ble_host.c](../../components/services/network/net_ble_host.c)、[net_ble_session.c](../../components/services/network/net_ble_session.c)、[net_ble_unpair.c](../../components/services/network/net_ble_unpair.c) |
| Middleware | 原独立机制前缀 | [OSAL](../../components/middleware/osal/)、[IPC](../../components/middleware/ipc/)、[Platform](../../components/middleware/platform/)、[Storage](../../components/middleware/storage/)、[config_store.c](../../components/middleware/storage/config_store.c) |

## 产品名可以出现在哪里

- 真实产品身份、硬件文档、产品构建产物名（例如 `od2_new.bin`）仍属于 OD2；不将另一产品身份或升级包引入本仓。
- 保持原 NVS namespace、键、数据类型、版本、校验与写入顺序：`od2_prefs`、`od2_press`、`od2_m0603`、`od2_ble`、`od2_ota`。不为代码改名做 NVS 双写/迁移。
- 型号、硬件版本和设备 ID 格式统一由 [desk_ble_identity.h](../../components/middleware/desk_ble_protocol/include/desk_ble_identity.h) 定义。保持原 BLE 身份 `liber_od2`、硬件标识 `OD2_KEYBOARD`、旧动作事件码、旧错误字符串及 D2 线上各字段；旧 USB 提示符也保持。上位机协议中这些字符串不是代码标识符。产品数据仍由原各自 owner 封装，不新建一个包办所有模块的配置文件。
- 历史 Git/原始文档及供应商代码保持原样；主机历史差分测试只把旧源码中的名称映射成现名，保持原数值、算法和接口数据，生产不加载旧符号别名。

## 应用任务的诊断名称

任务资源与执行关系没有变化。原 `od2_control`、`od2_fast`、`od2_bg` 显示名分别为 `app_control`、`app_fast`、`app_bg`，其余三条 `m0603_link`、`tof_service`、`usb_console` 不变。日志标签同步按职责命名；现场脚本若按旧任务名过滤，需改为现名。五类 diag 命令、实际状态字段语义、资源大小及优先级不变。

## 防止回退

[架构门禁](../../tools/py/architecture_check.py) 检查自有 C/H 中的标识符、文件名和 include，不允许新建产品前缀。外部字符串和注释不属于 C 标识符，不能通过修改线协议消除产品名称。公开符号需具备 owner 前缀、避免冲突；模块私有 static 保持 B 的下划线后缀规则。

命名迁移以 4c2108e 为对照，239 个自有 C/H 的非注释词法 token 经职责映射、include 排序、诊断字面量改名归一后相同；64 项结构审查候选一一对应。主机差分和构建结果见 [验收矩阵](../VERIFICATION.md)。不据此声称真实机电安全或并发时延已完成实机验证。
