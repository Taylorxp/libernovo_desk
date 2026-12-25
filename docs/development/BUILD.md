# Windows 开发与交付门禁

本项目固件使用 **ESP-IDF 6.0.3、ESP32-S3，A 的 sdkconfig.defaults、features.cmake 和 partitions.csv**。不要复制 B 的 sdkconfig、Flash 布局或工厂镜像。Git 管理源码与默认配置；本机生成的 `build/`、`sdkconfig` 不提交。保留旧的 sdkconfig 会覆盖默认值；比较基线时要记录实际生效的 `build/config/sdkconfig.json`，不要仅比较 defaults。

```bat
tools\windows\dev.cmd -IdfVer 6.0.3 build
tools\windows\dev.cmd -IdfVer 6.0.3 size
tools\windows\dev.cmd static
tools\windows\dev.cmd format
tools\windows\dev.cmd format-check
tools\windows\dev.cmd host
tools\windows\dev.cmd -IdfVer 6.0.3 check
```

- `build`：用官方 EIM 安装的指定版本环境，或已激活且版本一致的 IDF 环境，执行 `idf.py -B build -DIDF_TARGET=esp32s3 build` 并核对产物描述中的芯片与工程名，不探测 COM、不烧录、不监视。不同安装根可传 `-IdfToolsPath`，新建干净构建目录可传 `-BuildDir`。不支持其它 SDK 版本自动回退。默认 EIM 根 `C:\Espressif`。若手动激活，请确保 CMake、Ninja、Xtensa 与 Python/IDF 来自同一安装。
- `static`：按 B 的条件尾注要求检查全部自有 C/H；对长函数（正文 >60 行）、可变静态对象（C 文件 >5 个）及大实现文件（>600 行，职责审查信号而非硬性拆文件指标），要求说明并匹配文件内容指纹；检查静态 CMake 直接依赖环、基础层逆向引用和 JCB35N/M0603 私有协议 include。无法识别间接函数指针、所有运行时竞争或动态生成的 CMake 依赖。可用 `python tools/py/check_code_structure.py --report` 查看完整候选，不能通过修改指纹代替审查。
- `format`：修改自有 C/H 的条件尾注并按原样引入的 B 根配置批量格式化。仅在明确需要批量整理时运行；普通补丁只改涉及文件。与 B 本机入口一致，优先 EIM 的 esp-clang 19，退回 PATH 时仍要求 clang-format 主版本 19，避免 20/22 产生不同排版。SDK 编译器版本与格式化器版本独立。
- `format-check`：同一文件集运行 `clang-format --dry-run --Werror`，不改文件。扫描 `components/`、`main/`（含新建未提交文件）；核对原始基线内容指纹（只归一化换行）后，仅跳过 cJSON 两个文件和 SHARP GP2AP04VT 四个原厂文件；移植胶水、应用协议和设备驱动不跳过。
- `host`：运行 `tools/verification/check_*.py` 中可重复的主机合同测试。需 Python 3.10+、C11 主机 GCC/Clang（含 pthreads，如已安装的 MSYS2 UCRT64 GCC）及本地 A 基线历史；不自动拉远端。验证实际 C 控制/交换/OTA 作业及 NVS writer 兼容，FreeRTOS、设备、NVS 和无线 SDK 的替身不替代实机。
- `check`：静态、格式、固件构建、工作区及暂存区 `git diff --check`；任一失败即非零退出。提交后若版本来自 Git describe，重跑一次核对最终固件身份。
- 编译和静态通过只能证明构建/静态约束；BLE 互操作、Mesh、OTA 回滚、真实电机/压力膜/测距安全、时间抖动和历史最低堆必须另记验证条件。没有 host/实机实测时不得写成“测试全部通过”。

排版和通用语言规范从 B `f84945a8` 引入；结构量化与条件尾注算法基于其同名工具，组件图、板级边界、源码枚举与启动脚本为此仓适配。不依赖 A/B 的绝对源码路径。

## 可选 GitLab Runner

此独立仓的 CI 只在 GitLab 页面主动创建流水线、再手动运行验证任务时执行该仓的 `check` 与 `host`；需要标签为 `od-desk` 的自有 Windows Runner、完整 Git 历史、上述 IDF 和 host 工具链。普通 push/tag 不触发发布；该文件没有 release、上传或设备操作。A 的原发布方案可用基线 `fb06f62:.gitlab-ci.yml` 查阅，不沿用旧 runner 的 IDF 6.0.1 路径。上述本地命令和 runner 实际运行是两类证据，后者未执行。
