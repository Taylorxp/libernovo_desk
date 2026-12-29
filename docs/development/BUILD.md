# Windows 开发与交付门禁

本项目使用 **ESP-IDF 6.0.3、ESP32-S3**，沿用 A 的 `sdkconfig.defaults` 和 `partitions.csv`；`features.cmake` 负责本产品的构建开关。不要复制 B 的 sdkconfig、Flash 布局或工厂镜像。Git 管理源码与默认配置；本机生成的 `build/`、`sdkconfig` 不提交。保留旧的 sdkconfig 会覆盖默认值；比较基线时要记录实际生效的 `build/config/sdkconfig.json`，不要仅比较 defaults。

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
- `static`：先运行 B 风格硬约束检查（Doxygen 文件头、`#pragma once`、具名 typedef、静态状态命名），再按 B 的条件尾注要求检查全部自有 C/H；对长函数（正文 >60 行）、可变静态对象（C 文件 >5 个）及大实现文件（>600 行，职责审查信号而非硬性拆文件指标），要求说明并匹配文件内容指纹；检查静态 CMake 直接依赖环、基础层逆向引用和 JCB35N/M0603 私有协议 include。无法识别间接函数指针、所有运行时竞争或动态生成的 CMake 依赖。可用 `python tools/py/check_code_structure.py --report` 查看完整候选，不能通过修改指纹代替审查。
- `format`：修改自有 C/H 的条件尾注并按原样引入的 B 根配置批量格式化。仅在明确需要批量整理时运行；普通补丁只改涉及文件。与 B 本机入口一致，优先 EIM 的 esp-clang 19，退回 PATH 时仍要求 clang-format 主版本 19，避免 20/22 产生不同排版。SDK 编译器版本与格式化器版本独立。
- `format-check`：同一文件集运行 `clang-format --dry-run --Werror`，不改文件。扫描 `components/`、`main/`（含新建未提交文件）；核对原始基线内容指纹（只归一化换行）后，仅跳过 cJSON 两个文件和 SHARP GP2AP04VT 四个原厂文件；移植胶水、应用协议和设备驱动不跳过。
- `host`：运行 `tools/verification/check_*.py` 中可重复的主机合同测试。需 Python 3.10+、C11 主机 GCC/Clang（含 pthreads，如已安装的 MSYS2 UCRT64 GCC）及本地 A 基线历史；不自动拉远端。验证实际 C 控制/交换/OTA 作业及 NVS writer 兼容，FreeRTOS、设备、NVS 和无线 SDK 的替身不替代实机。
- `check`：静态、格式、固件构建、工作区及暂存区 `git diff --check`；任一失败即非零退出。提交后若版本来自 Git describe，重跑一次核对最终固件身份。
- 编译和静态通过只能证明构建/静态约束；BLE 互操作、Mesh、OTA 回滚、真实电机/压力膜/测距安全、时间抖动和历史最低堆必须另记验证条件。没有 host/实机实测时不得写成“测试全部通过”。

排版和通用语言规范从 B `f84945a8` 引入；结构量化与条件尾注算法基于其同名工具，组件图、板级边界、源码枚举与启动脚本为此仓适配。不依赖 A/B 的绝对源码路径。

## 平台适配配置与验收边界

- 默认固件为 ESP32-S3 / ESP-IDF 6.0.3，OSAL 生产组件选择 `CONFIG_OSAL_BACKEND_FREERTOS`。Host 合同中使用独立后端类型或受控替身，不允许把 Host 的无阻塞时钟/队列替身当作目标运行时。
- [features.cmake](../../features.cmake) 中 `CONFIG_APP_LOG_BACKEND` 默认 `ESP_IDF`，可由独立 CMake 构建目录的 cache 指定 `NONE`（例如 `-DCONFIG_APP_LOG_BACKEND=NONE`）；非法值配置即失败。NONE 只关闭本仓统一日志；USB 协议/控制台输出、SDK 自身的日志和保护逻辑不由此开关控制，默认交付仍使用 ESP_IDF 后端。
- [无 SDK 编译门禁](../../tools/verification/check_portable_modules.py)：用已安装 GCC/Clang，按真实组件公开/私有 include 路径，在没有 SDK 和 SDK 桩的情况下编译每个上层 C 文件与独立公开头，分别检查 Mesh 开关；同时拒绝隐藏在条件编译内的 SDK 头、裸接口和直接 CMake 平台依赖。这是语法/类型可移植性，不是另一款板卡的整机链接。
- 迁移模块时核对真实依赖与 include，不把 SDK native 类型/句柄放入公共 OD2 契约；NVS 键名、类型、旧记录读入长度、提交次序和原始失败值须使用生产接口与替身差分。无线/OTA Port 仍要核对会话、生存期、原生错误和真实设备回归。主机合同无法替代无线互操作、Flash 断电或实机时延。

## 可选 GitLab Runner

此独立仓的 CI 只在 GitLab 页面主动创建流水线、再手动运行验证任务时执行该仓的 `check` 与 `host`；需要标签为 `od-desk` 的自有 Windows Runner、完整 Git 历史、上述 IDF 和 host 工具链。普通 push/tag 不触发发布；该文件没有 release、上传或设备操作。A 的原发布方案可用基线 `fb06f62:.gitlab-ci.yml` 查阅，不沿用旧 runner 的 IDF 6.0.1 路径。上述本地命令和 runner 实际运行是两类证据，后者未执行。

通用编码规范和 `.clang-format` 与 B `f84945a8` 保持原字节一致；本仓不复制另一产品的架构/硬件配置。`check_style_contracts.py --self-test` 还可验证规则的正反用例。静态检查不代替每次评审对函数职责、参数、完整 Doxygen、状态同步和安全契约的人工判断。

## 文件作用域状态门禁

B §4.4 在本项目按自有 C 文件最多 5 个可变 static 对象执行硬门禁；日志 TAG 指针本身必须只读。运行 `python tools/py/check_style_contracts.py --self-test` 验证 5/6 个对象、只读 TAG 的正反例。归并必须依据职责、初值、生命周期和同步范围；详见 [静态状态规范](static_state_ownership.md)。

## 精简与反过度设计评审

- 在改动前核对生产调用链、SDK 回调/条件编译、测试、配置、外部协议与历史记录；无生产引用仅是候选，不等于可删。
- 已有职责内优先复用真实接口；没有新增业务需求，不增设通用包装、配置开关、框架或中间执行线程。共享纯算法须具备同一边界语义，拒绝宽松化校验。
- 保留明确生命周期/所有权、跨任务短锁、独立停止、设备反馈有效性、校准/异常回滚及必要移植接口。优化热路径必须区分源码操作与目标机数据，缩栈/合线程需经 P5 测量。
- 评审按问题实际影响排序，给出可复现情形、源文件、最小变更、回归证据和未验证项；先通过现有 check/host 再分类提交。详见 [反过度设计专项](lean_audit.md)。

### 故障符号与固件一一对应

同名 app BIN 不能确定匹配的 ELF。交付/台架时保留本次构建的 app BIN、未剥离 ELF、map 与 Git/SDK 版本记录。在已激活的 IDF 环境中离线运行 `esptool --chip esp32s3 image-info <app.bin>` 并检查其中的 ELF SHA-256 是否与 Windows `Get-FileHash -Algorithm SHA256 <app.elf>` 一致，避免用重编译产物错定位 PC。保留原始 boot/PC 日志；OTA 回滚分别保存候选与已知良好镜像，不用恢复后启动的版本解释失败前的 PC。基线与本轮的实际配对保存在忽略路径 `build/lean-artifacts/` 下，以 Git 提交分目录，仅用于本地诊断；不是烧录/发布授权。
