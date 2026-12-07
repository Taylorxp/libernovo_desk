# OD2 Protobuf Schema

`desk_ble_v1.proto` 是 BLE 直连协议的权威可读定义。运行时编解码位于 `protocol/desk_ble`，两者必须保持字段编号和兼容语义一致。

当前产品只实现桌面、小桌板、跟随、联动、档位、记忆、诊断和 OTA 能力。氛围灯及其他未使用消息保留在兼容 schema 中，但不会被本工程声明或执行。
