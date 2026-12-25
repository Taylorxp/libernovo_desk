# GP2AP04VT vendor api（vendored，禁止修改）

本目录四个文件（`gp2ap04vt_api.c/h`、`gp2ap04vt_firmware.c/h`）为 SHARP GP2AP04VT
ToF 传感器的厂商参考实现（api 版本 `gp2ap04vt_api_v104`，固件 `gp2ap04vt_v108i.hex`），
从 ESPHome 工程 `develop_code/od1/components/tof/gp2ap04vt_tof/api/` **原样复制**。

- **一律不允许修改**，保持 vendored 原样（与 `components/third_party/` 同一规则）。
  若发现问题必须改动厂商代码才能解决，先向用户说明改动原因、影响面与替代方案，
  经用户审核同意后方可修改。
- 移植胶水（`HAL_Delay()`、`gp2ap_i2c_read()`、`gp2ap_i2c_write()`）由同级目录外的
  `drv_gp2ap04vt_porting.c` 提供；厂商 `.c` 内的 `"./xxx.h"` 相对 include 在本目录内
  自然成立，无需任何改动。
- 驱动编排见 `../drv_gp2ap04vt_init.c` / `../drv_gp2ap04vt_measurement.c`，
  公共接口见 [`drv_gp2ap04vt.h`](../include/drv_gp2ap04vt.h)。
