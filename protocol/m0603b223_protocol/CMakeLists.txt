# m0603b223_protocol 组件：M0603B223 串口无刷小桌板电机命令帧协议编解码（纯协议逻辑，零 IDF 依赖）。
# 帧构造与响应解析同传输无关；UART 收发等传输胶水留在 app_drivers 侧驱动文件。
# 本组件位于 components/protocols/ 共享协议编解码目录（根 CMakeLists.txt 以
# EXTRA_COMPONENT_DIRS 接入组件搜索路径），准入标准与共享算法目录相同：
# 零 IDF 依赖、host 可直编译、不得反向依赖业务或 BSP 组件。
idf_component_register(
  INCLUDE_DIRS "include"
  SRCS "src/m0603b223_proto.c"
)
