#ifndef BSP_M3508_H
#define BSP_M3508_H

#include "drv_can.h"
#include <stdint.h>

/* 板级电机ID（与物理接线绑定，对应硬件接口） */
typedef enum {
    BSP_M3508_ID_1,  // 1号电机接口（接CAN ID 0x201）
    BSP_M3508_ID_2,  // 2号电机接口（接CAN ID 0x202）
    BSP_M3508_ID_3,  // 3号电机接口（接CAN ID 0x203）
    BSP_M3508_ID_4,  // 4号电机接口（接CAN ID 0x204）
    BSP_M3508_ID_MAX
} BSP_M3508_ID_t;

/* 板级原始反馈数据（直接解析CAN帧，未转换单位） */
typedef struct {
    int16_t  speed_rpm;    // 转速（rpm，M3508原生单位）
    uint16_t angle_raw;    // 角度（0~8191，C620电调协议）
    int16_t  current_mA;   // 电流（mA，原生单位）
    uint8_t  temp;         // 温度（℃）
    uint8_t  valid;        // 数据有效性（1=有效，0=无效）
} BSP_M3508_Feedback_t;

/* BSP层接口（向上屏蔽Driver层，向下调用CAN/PID驱动） */
uint8_t bsp_m3508_init(void);                                      // 板级初始化
uint8_t bsp_m3508_set_current(BSP_M3508_ID_t id, int16_t current); // 设置控制电流
uint8_t bsp_m3508_recv_feedback(void);                             // 读取并解析CAN反馈
uint8_t bsp_m3508_get_feedback(BSP_M3508_ID_t id, BSP_M3508_Feedback_t *fb); // 获取反馈

#endif /* BSP_M3508_H */
