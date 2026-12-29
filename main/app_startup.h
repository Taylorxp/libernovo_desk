/** @file app_startup.h @brief 产品组合根私有启动入口。 */
#pragma once

#include <stdbool.h>

/** @brief 依次装配产品并记录启动证据。 @return 正常或降级启动为 true；无法建立启动基础为 false。 @note 仅上电入口调用一次。 */
bool app_startup_start(void);
