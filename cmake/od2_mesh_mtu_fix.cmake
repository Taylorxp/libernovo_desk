# 按连接 MTU 修补 Mesh GATT 分段，并把 Mesh 扩展广播统一改为随机身份地址。
idf_component_get_property(od2_bt_library bt COMPONENT_LIB)
set(od2_mesh_adapter "$ENV{IDF_PATH}/components/bt/esp_ble_mesh/core/nimble_host/adapter.c")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${od2_mesh_adapter}")
file(READ "${od2_mesh_adapter}" od2_adapter_source)
# 统一 Windows 与 Unix 行尾，确保精确函数匹配不受检出格式影响。
string(REPLACE "\r\n" "\n" od2_adapter_source "${od2_adapter_source}")

set(od2_original_mtu_function [=[uint16_t bt_mesh_gatt_get_mtu(struct bt_mesh_conn *conn)
{
    return ble_att_preferred_mtu();
}]=])
set(od2_fixed_mtu_function [=[uint16_t bt_mesh_gatt_get_mtu(struct bt_mesh_conn *conn)
{
    uint16_t mtu = ble_att_mtu(conn->handle);
    return mtu != 0 ? mtu : BLE_ATT_MTU_DFLT;
}]=])
string(FIND "${od2_adapter_source}" "${od2_original_mtu_function}" od2_mtu_function_offset)
if(od2_mtu_function_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh MTU implementation")
endif()
string(REPLACE "${od2_original_mtu_function}" "${od2_fixed_mtu_function}" od2_adapter_source
               "${od2_adapter_source}")

# PB-ADV、PB-GATT 和 Proxy 共用该扩展广播入口，地址类型改为 NimBLE 随机身份。
set(od2_original_ext_own_addr [=[    adv_params.own_addr_type = BLE_OWN_ADDR_PUBLIC;]=])
set(od2_fixed_ext_own_addr [=[    adv_params.own_addr_type = BLE_OWN_ADDR_RANDOM;]=])
string(FIND "${od2_adapter_source}" "${od2_original_ext_own_addr}" od2_ext_own_addr_offset)
if(od2_ext_own_addr_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh extended advertising address implementation")
endif()
string(REPLACE "${od2_original_ext_own_addr}" "${od2_fixed_ext_own_addr}" od2_adapter_source
               "${od2_adapter_source}")

# BLE 5.0 通用扩展广播入口原先把零初始化当公共地址，这里显式绑定随机身份。
set(od2_original_ble_ext_addr [=[    adv_params.primary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.secondary_phy = BLE_MESH_ADV_PHY_1M;

    if (param->own_addr_type == BLE_MESH_ADDR_PUBLIC_ID ||]=])
set(od2_fixed_ble_ext_addr [=[    adv_params.primary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.secondary_phy = BLE_MESH_ADV_PHY_1M;
    adv_params.own_addr_type = BLE_OWN_ADDR_RANDOM;

    if (param->own_addr_type == BLE_MESH_ADDR_PUBLIC_ID ||]=])
string(FIND "${od2_adapter_source}" "${od2_original_ble_ext_addr}" od2_ble_ext_addr_offset)
if(od2_ble_ext_addr_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF Mesh BLE extended advertising implementation")
endif()
string(REPLACE "${od2_original_ble_ext_addr}" "${od2_fixed_ble_ext_addr}" od2_adapter_source
               "${od2_adapter_source}")

set(od2_patched_adapter "${CMAKE_BINARY_DIR}/od2_mesh_mtu/adapter.c")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/od2_mesh_mtu")
set(od2_existing_adapter_source "")
if(EXISTS "${od2_patched_adapter}")
    file(READ "${od2_patched_adapter}" od2_existing_adapter_source)
endif()
if(NOT "${od2_existing_adapter_source}" STREQUAL "${od2_adapter_source}")
    file(WRITE "${od2_patched_adapter}" "${od2_adapter_source}")
endif()

get_target_property(od2_bt_sources ${od2_bt_library} SOURCES)
set(od2_patched_sources)
set(od2_adapter_count 0)
foreach(od2_source IN LISTS od2_bt_sources)
    string(REPLACE "\\" "/" od2_normalized_source "${od2_source}")
    if(od2_normalized_source MATCHES "(^|/)esp_ble_mesh/core/nimble_host/adapter[.]c$")
        list(APPEND od2_patched_sources "${od2_patched_adapter}")
        math(EXPR od2_adapter_count "${od2_adapter_count} + 1")
    else()
        list(APPEND od2_patched_sources "${od2_source}")
    endif()
endforeach()
if(NOT od2_adapter_count EQUAL 1)
    message(FATAL_ERROR "Expected exactly one NimBLE Mesh adapter source, found ${od2_adapter_count}")
endif()
set_property(TARGET ${od2_bt_library} PROPERTY SOURCES "${od2_patched_sources}")
target_include_directories(${od2_bt_library} PRIVATE
                           "$ENV{IDF_PATH}/components/bt/esp_ble_mesh/core/nimble_host")
