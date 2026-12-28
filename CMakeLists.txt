# OD2 新工程构建入口，按平台、协议、驱动和应用分层组织组件。
cmake_minimum_required(VERSION 3.16)

include("${CMAKE_CURRENT_LIST_DIR}/features.cmake")
if(NOT (CONFIG_APP_TOF_SENSOR_COUNT GREATER 0 AND CONFIG_APP_TOF_SENSOR_COUNT LESS 4))
    message(FATAL_ERROR "CONFIG_APP_TOF_SENSOR_COUNT must be 1..3")
endif()

# Register exact component roots; layer directories are not components.
include("${CMAKE_CURRENT_LIST_DIR}/cmake/app_component_paths.cmake")
set(EXTRA_COMPONENT_DIRS)
foreach(component_path IN LISTS APP_COMPONENT_PATHS)
    list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/${component_path}")
endforeach()

# 将 ESP-IDF merge-bin 的输出固定为可直接从 0x0 烧录的完整镜像。
set(ENV{ESP_MERGE_BIN_OUTPUT} "${CMAKE_BINARY_DIR}/factory.bin")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(od2_new)

# Mesh 与 NimBLE 共存时修补实际连接 MTU 分段和 Mesh 扩展广播随机地址。
if(CONFIG_BT_NIMBLE_ENABLED AND CONFIG_BLE_MESH)
    include("${CMAKE_CURRENT_LIST_DIR}/cmake/net_mesh_mtu_fix.cmake")
endif()

if(CONFIG_BT_NIMBLE_ENABLED)
    include("${CMAKE_CURRENT_LIST_DIR}/cmake/net_npl_try_post.cmake")
endif()

# 修复旧 I2C 驱动超时复位时未先屏蔽中断导致的中断看门狗。
include("${CMAKE_CURRENT_LIST_DIR}/cmake/bsp_i2c_fsm_reset_fix.cmake")

# 默认构建依赖 merge-bin，使 IDE 编译按钮同步生成 factory.bin。
add_custom_target(factory ALL DEPENDS merge-bin)
