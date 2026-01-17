#ifndef APP_M3508_H
#define APP_M3508_H

#include "FreeRTOS.h"
#include "task.h"

/* 任务配置（可根据需求调整） */
#define M3508_TASK_STACK  512    // 任务栈大小（字节）
#define M3508_TASK_PRIO   2      // 任务优先级（0~31，数值越大优先级越高）

/* 函数声明（App层接口，供main函数调用） */
void app_m3508_task_create(void);  // 创建M3508控制任务

#endif /* APP_M3508_H */
