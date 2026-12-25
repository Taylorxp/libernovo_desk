# 桌面 BLE Protobuf 协议复用组件，只包含纯编解码和 LegacyObject 转换。
idf_component_register(
    SRCS "desk_ble_frame.c"
         "desk_ble_message.c"
         "desk_ble_identity.c"
         "desk_ble_legacy.c"
    INCLUDE_DIRS "."
    REQUIRES cjson)
