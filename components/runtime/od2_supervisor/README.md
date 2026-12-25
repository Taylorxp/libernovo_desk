# 组件监督

`od2_supervisor` 保存每个组件的 READY/FAILED 状态、最近一次 ESP-IDF 错误和稳定 OS 错误码。

`od2_supervisor_record()` 在失败时通过 `od2_sys_notify` 发布 `OD2_COMPONENT_INIT_FAILED`，不停止系统启动，也不替换其他组件状态。

该模块用于定位可降级故障，不承担看门狗重启或组件自动恢复策略。
