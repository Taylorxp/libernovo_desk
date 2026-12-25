# OD2 Protobuf schema

[desk_ble_v1.proto](desk_ble_v1.proto) 定义 BLE Direct 的线上消息字段；对应 C 编解码位于 [desk_ble](../components/middleware/desk_ble_protocol/)，产品请求映射、会话和回执位于 [od2_ble](../components/application/access/ble/)。修改时必须同时核对字段号、类型、历史客户端及向量；内部结构变化不是改变外部字节的理由。

兼容 schema 含有不在本产品中声明或执行的消息，例如氛围灯。不能从“字段存在”推断功能启用；见[详细功能目录](../docs/FUNCTIONS.md)。Mesh 七字节载荷与 USB D2 均不是 DeskMessage。
