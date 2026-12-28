# app_log 组件：项目统一日志接口与当前 ESP-IDF 后端适配。
include("${CMAKE_CURRENT_LIST_DIR}/../../../features.cmake")

if(CONFIG_APP_LOG_BACKEND STREQUAL "ESP_IDF")
  set(APP_LOG_REQUIRES log)
elseif(CONFIG_APP_LOG_BACKEND STREQUAL "NONE")
  set(APP_LOG_REQUIRES)
else()
  message(FATAL_ERROR
    "CONFIG_APP_LOG_BACKEND must be ESP_IDF or NONE")
endif()

idf_component_register(SRCS "src/app_status_name.c" INCLUDE_DIRS "include" REQUIRES ${APP_LOG_REQUIRES} PRIV_REQUIRES contracts esp_common)
target_compile_definitions(${COMPONENT_LIB} PUBLIC "CONFIG_APP_LOG_BACKEND_${CONFIG_APP_LOG_BACKEND}=1")
