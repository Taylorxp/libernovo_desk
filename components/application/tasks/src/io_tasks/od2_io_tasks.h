/** @file od2_io_tasks.h @brief Tasks 内部三个 I/O 执行入口。 */
#pragma once

void od2_motor_task_run(void *context);
void od2_motor_task_wake(void);
void od2_tof_task_run(void *context);
void od2_usb_task_run(void *context);
