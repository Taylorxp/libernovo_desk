# 跨模块固定容量数据契约，不依赖任何硬件或任务实现；档位换算为纯函数，无硬件依赖。
idf_component_register(SRCS "src/od2_contracts.c"
                       INCLUDE_DIRS "include")
