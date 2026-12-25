> A @ fb06f62 原始层级说明（历史归档，路径、路由和任务不描述本仓）。当前入口见 [目标架构](../../ARCHITECTURE.md)。

# 协议层

协议层只保留当前产品使用的编解码实现，不依赖应用状态或硬件驱动。

- `desk_ble`：BLE 直连 Protobuf 帧、消息、身份和 LegacyObject 转换。
- `ble_mesh_protocol`：Mesh 档位 Vendor Model 七字节载荷。
- `jcb35n_protocol`：JCB35N 命令帧和反馈解析。
- `m0603b223_protocol`：M0603B223 命令帧和遥测解析。
- `cjson`：冻结的 cJSON 第三方源码，只服务 LegacyObject。

修改线协议时应保持包名、字段编号和线上字节兼容，并在用户验证后单独提交协议变更。
