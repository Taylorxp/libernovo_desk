/**
 * @file od2_hand_controller.h
 * @brief 声明手控器服务生命周期。
 */
#ifndef OD2_HAND_CONTROLLER_H
#define OD2_HAND_CONTROLLER_H

#include "od2_status.h"

od2_status_t od2_hand_controller_start(void);
void         od2_hand_controller_stop(void);

#endif /* !OD2_HAND_CONTROLLER_H */
