#ifndef DRV_CAN_H
#define DRV_CAN_H

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"

/* CAN帧结构体（通用） */
typedef struct {
    uint32_t std_id;  // 标准ID（0~0x7FF）
    uint8_t len;      // 数据长度（0~8）
    uint8_t data[8];  // 数据内容
} DRV_CAN_Frame_t;

/* 外部声明CAN接收队列（供BSP层调用） */
extern QueueHandle_t xCANQueue;

/* 函数声明（Driver层接口） */
uint8_t drv_can_init(uint32_t baudrate);  // CAN初始化（指定波特率）
uint8_t drv_can_send_frame(DRV_CAN_Frame_t *frame);  // 发送CAN帧
uint8_t drv_can_recv_frame_from_queue(DRV_CAN_Frame_t *frame);  // 从队列读取CAN帧

#endif /* DRV_CAN_H */
