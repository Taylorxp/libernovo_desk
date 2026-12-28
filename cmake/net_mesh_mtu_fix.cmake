# 按连接 MTU 修补 Mesh GATT 分段，并把 Mesh 扩展广播统一改为随机身份地址。
idf_component_get_property(net_bt_library bt COMPONENT_LIB)
set(app_mesh_adapter "$ENV{IDF_PATH}/components/bt/esp_ble_mesh/core/nimble_host/adapter.c")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${app_mesh_adapter}")
file(READ "${app_mesh_adapter}" app_adapter_source)
# 统一 Windows 与 Unix 行尾，确保精确函数匹配不受检出格式影响。
string(REPLACE "\r\n" "\n" app_adapter_source "${app_adapter_source}")

set(app_original_mtu_function [=[uint16_t bt_mesh_gatt_get_mtu(struct bt_mesh_conn *conn)
{
    return ble_att_preferred_mtu();
}]=])
set(app_fixed_mtu_function [=[uint16_t bt_mesh_gatt_get_mtu(struct bt_mesh_conn *conn)
{
    uint16_t mtu = ble_att_mtu(conn->handle);
    return mtu != 0 ? mtu : BLE_ATT_MTU_DFLT;
}]=])
string(FIND "${app_adapter_source}" "${app_original_mtu_function}" app_mtu_function_offset)
if(app_mtu_function_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh MTU implementation")
endif()
string(REPLACE "${app_original_mtu_function}" "${app_fixed_mtu_function}" app_adapter_source
               "${app_adapter_source}")

# PB-ADV、PB-GATT 和 Proxy 共用该扩展广播入口，地址类型改为 NimBLE 随机身份。
set(app_original_ext_own_addr [=[    adv_params.own_addr_type = BLE_OWN_ADDR_PUBLIC;]=])
set(app_fixed_ext_own_addr [=[    adv_params.own_addr_type = BLE_OWN_ADDR_RANDOM;]=])
string(FIND "${app_adapter_source}" "${app_original_ext_own_addr}" app_ext_own_addr_offset)
if(app_ext_own_addr_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh extended advertising address implementation")
endif()
string(REPLACE "${app_original_ext_own_addr}" "${app_fixed_ext_own_addr}" app_adapter_source
               "${app_adapter_source}")

# BLE 5.0 通用扩展广播入口原先把零初始化当公共地址，这里显式绑定随机身份。
set(app_original_ble_ext_addr [=[    adv_params.primary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.secondary_phy = BLE_MESH_ADV_PHY_1M;

    if (param->own_addr_type == BLE_MESH_ADDR_PUBLIC_ID ||]=])
set(app_fixed_ble_ext_addr [=[    adv_params.primary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.secondary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.own_addr_type = BLE_OWN_ADDR_RANDOM;

    if (param->own_addr_type == BLE_MESH_ADDR_PUBLIC_ID ||]=])
string(FIND "${app_adapter_source}" "${app_original_ble_ext_addr}" ble_access_ext_addr_offset)
if(ble_access_ext_addr_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh BLE extended advertising implementation")
endif()
string(REPLACE "${app_original_ble_ext_addr}" "${app_fixed_ble_ext_addr}" app_adapter_source
               "${app_adapter_source}")

set(app_patched_adapter "${CMAKE_BINARY_DIR}/net_mesh_mtu/adapter.c")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/net_mesh_mtu")
set(app_existing_adapter_source "")
if(EXISTS "${app_patched_adapter}")
    file(READ "${app_patched_adapter}" app_existing_adapter_source)
endif()
if(NOT "${app_existing_adapter_source}" STREQUAL "${app_adapter_source}")
    file(WRITE "${app_patched_adapter}" "${app_adapter_source}")
endif()

get_target_property(net_bt_sources ${net_bt_library} SOURCES)
set(app_patched_sources)
set(app_adapter_count 0)
foreach(app_source IN LISTS net_bt_sources)
    string(REPLACE "\\" "/" app_normalized_source "${app_source}")
    if(app_normalized_source MATCHES "(^|/)esp_ble_mesh/core/nimble_host/adapter[.]c$")
        list(APPEND app_patched_sources "${app_patched_adapter}")
        math(EXPR app_adapter_count "${app_adapter_count} + 1")
    else()
        list(APPEND app_patched_sources "${app_source}")
    endif()
endforeach()
if(NOT app_adapter_count EQUAL 1)
    message(FATAL_ERROR "Expected exactly one NimBLE Mesh adapter source, found ${app_adapter_count}")
endif()
set_property(TARGET ${net_bt_library} PROPERTY SOURCES "${app_patched_sources}")
target_include_directories(${net_bt_library} PRIVATE
                           "$ENV{IDF_PATH}/components/bt/esp_ble_mesh/core/nimble_host")
