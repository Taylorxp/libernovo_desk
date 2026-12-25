# 组件监督

`od2_supervisor` 保存每个组件的 READY/FAILED 状态、最近一次 ESP-IDF 错误和稳定 OS 错误码。

`od2_supervisor_record()` 更新本组件状态；失败时另经 `od2_exchange_fault()` 尝试将类型化故障交给 Direct。端点关闭/已满不保证立即通知，仍可查监督快照。不停止其他组件启动。

该模块用于定位可降级故障，不承担看门狗重启或组件自动恢复策略。
