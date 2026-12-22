# 在构建目录修补旧 I2C 驱动的超时复位顺序，避免关闭时钟后中断线持续触发。
idf_component_get_property(od2_driver_library driver COMPONENT_LIB)
set(od2_i2c_source "$ENV{IDF_PATH}/components/driver/i2c/i2c.c")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${od2_i2c_source}")
file(READ "${od2_i2c_source}" od2_i2c_driver_source)
string(REPLACE "\r\n" "\n" od2_i2c_driver_source "${od2_i2c_driver_source}")

set(od2_original_fsm_reset [=[    //to reset the I2C hw module, we need re-enable the hw
    i2c_hw_disable(i2c_num);]=])
set(od2_fixed_fsm_reset [=[    i2c_ll_disable_intr_mask(i2c_context[i2c_num].hal.dev, I2C_LL_INTR_MASK);
    i2c_ll_clear_intr_mask(i2c_context[i2c_num].hal.dev, I2C_LL_INTR_MASK);
    //to reset the I2C hw module, we need re-enable the hw
    i2c_hw_disable(i2c_num);]=])
string(FIND "${od2_i2c_driver_source}" "${od2_original_fsm_reset}" od2_fsm_reset_offset)
if(od2_fsm_reset_offset EQUAL -1)
    message(FATAL_ERROR "Unsupported ESP-IDF I2C FSM reset implementation")
endif()
string(REPLACE "${od2_original_fsm_reset}" "${od2_fixed_fsm_reset}" od2_i2c_driver_source
               "${od2_i2c_driver_source}")

set(od2_patched_i2c "${CMAKE_BINARY_DIR}/od2_i2c_fix/i2c.c")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/od2_i2c_fix")
set(od2_existing_i2c_source "")
if(EXISTS "${od2_patched_i2c}")
    file(READ "${od2_patched_i2c}" od2_existing_i2c_source)
endif()
if(NOT "${od2_existing_i2c_source}" STREQUAL "${od2_i2c_driver_source}")
    file(WRITE "${od2_patched_i2c}" "${od2_i2c_driver_source}")
endif()

get_target_property(od2_driver_sources ${od2_driver_library} SOURCES)
set(od2_patched_driver_sources)
set(od2_i2c_count 0)
foreach(od2_source IN LISTS od2_driver_sources)
    string(REPLACE "\\" "/" od2_normalized_source "${od2_source}")
    if(od2_normalized_source MATCHES "(^|/)driver/i2c/i2c[.]c$")
        list(APPEND od2_patched_driver_sources "${od2_patched_i2c}")
        math(EXPR od2_i2c_count "${od2_i2c_count} + 1")
    else()
        list(APPEND od2_patched_driver_sources "${od2_source}")
    endif()
endforeach()
if(NOT od2_i2c_count EQUAL 1)
    message(FATAL_ERROR "Expected exactly one legacy I2C driver source, found ${od2_i2c_count}")
endif()
set_property(TARGET ${od2_driver_library} PROPERTY SOURCES "${od2_patched_driver_sources}")
