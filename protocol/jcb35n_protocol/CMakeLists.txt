# jcb35n_protocol 组件：JCB35N 升降桌 UART 命令帧协议编解码（纯协议逻辑，零 IDF 依赖）。
# 命令帧构造、校验和与响应流同步/校验/解码与传输无关，2026-10-22 自
# app_drivers/desk/jcb35n_desk 提炼；UART 收发等传输胶水留在 drv_jcb35n_cmd.c。
# 本组件位于 components/protocols/ 共享协议编解码目录（根 CMakeLists.txt 以
# EXTRA_COMPONENT_DIRS 接入组件搜索路径），准入标准与共享算法目录相同：
# 零 IDF 依赖、host 可直编译、不得反向依赖业务或 BSP 组件。
idf_component_register(
  INCLUDE_DIRS "include"
  SRCS "src/jcb35n_proto_frm.c" "src/jcb35n_proto_parse.c"
)
