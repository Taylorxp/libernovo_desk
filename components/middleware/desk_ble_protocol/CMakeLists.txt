idf_component_register(
    SRCS
        "desk_ble_frame.c"
        "desk_ble_identity.c"
        "desk_ble_legacy.c"
        "desk_ble_message.c"
        "desk_ble_wire.c"
    INCLUDE_DIRS "include"
    REQUIRES cjson)
