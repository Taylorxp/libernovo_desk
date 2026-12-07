# OD2 系统通知组件使用静态资源提供发布订阅、请求响应和定时事件。
idf_component_register(
    SRCS "sys_notify.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts freertos log)
