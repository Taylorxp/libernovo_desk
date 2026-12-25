#cjson 组件：vendored 第三方源码（cJSON v1.7.19，MIT），保持原样不进守卫扫描。
#零 ESP-IDF 依赖、无 REQUIRES；消费方以 #include "cJSON.h" 扁平拼写引入。
idf_component_register(SRCS "cJSON.c"
                       INCLUDE_DIRS ".")
