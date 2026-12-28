# 在构建目录修补旧 I2C 驱动的超时复位顺序，避免关闭时钟后中断线持续触发。
idf_component_get_property(app_driver_library driver COMPONENT_LIB)
set(bsp_i2c_source "$ENV{IDF_PATH}/components/driver/i2c/i2c.c")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${bsp_i2c_source}")
file(READ "${bsp_i2c_source}" bsp_i2c_driver_source)
string(REPLACE "\r\n" "\n" bsp_i2c_driver_source "${bsp_i2c_driver_source}")

set(app_original_fsm_reset [=[    //to reset the I2C hw module, we need re-enable the hw
    i2c_hw_disable(i2c_num);]=])
set(app_fixed_fsm_reset [=[    i2c_ll_disable_intr_mask(i2c_context[i2c_num].hal.dev, I2C_LL_INTR_MASK);
    i2c_ll_clear_intr_mask(i2c_context[i2c_num].hal.dev, I2C_LL_INTR_MASK);
    //to reset the I2C hw module, we need re-enable the hw
    i2c_hw_disable(i2c_num);]=])
string(FIND "${bsp_i2c_driver_source}" "${app_original_fsm_reset}" app_fsm_reset_offset)
if(app_fsm_reset_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF I2C FSM reset implementation")
endif()
string(REPLACE "${app_original_fsm_reset}" "${app_fixed_fsm_reset}" bsp_i2c_driver_source
               "${bsp_i2c_driver_source}")

set(app_patched_i2c "${CMAKE_BINARY_DIR}/bsp_i2c_fix/i2c.c")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/bsp_i2c_fix")
set(app_existing_i2c_source "")
if(EXISTS "${app_patched_i2c}")
    file(READ "${app_patched_i2c}" app_existing_i2c_source)
endif()
if(NOT "${app_existing_i2c_source}" STREQUAL "${bsp_i2c_driver_source}")
    file(WRITE "${app_patched_i2c}" "${bsp_i2c_driver_source}")
endif()

get_target_property(app_driver_sources ${app_driver_library} SOURCES)
set(app_patched_driver_sources)
set(bsp_i2c_count 0)
foreach(app_source IN LISTS app_driver_sources)
    string(REPLACE "\\" "/" app_normalized_source "${app_source}")
    if(app_normalized_source MATCHES "(^|/)driver/i2c/i2c[.]c$")
        list(APPEND app_patched_driver_sources "${app_patched_i2c}")
        math(EXPR bsp_i2c_count "${bsp_i2c_count} + 1")
    else()
        list(APPEND app_patched_driver_sources "${app_source}")
    endif()
endforeach()
if(NOT bsp_i2c_count EQUAL 1)
    message(FATAL_ERROR "Expected exactly one legacy I2C driver source, found ${bsp_i2c_count}")
endif()
set_property(TARGET ${app_driver_library} PROPERTY SOURCES "${app_patched_driver_sources}")
