# BLE Mesh 档位协议

档位 Vendor Model 载荷固定七字节：长度 0x07、小端 32 位 TID、命令类型、档位。

命令类型 0x01 为 SET，0x02 为 STATUS；档位范围 1～4。长度、类型和档位任一非法时整体拒绝。

[载荷代码](ble_mesh_protocol.c)仅做纯编解码，不依赖 ESP-IDF、Mesh 模型或应用状态。
