#ifndef DEV_M3508_H
#define DEV_M3508_H

#include "drv_pid.h"
#include <stdint.h>
#include "bsp_m3508.h"
/* 抽象电机ID（逻辑功能，与硬件接口无关） */
typedef enum {
    DEV_M3508_LEFT,   // 左电机（逻辑功能）
    DEV_M3508_RIGHT,  // 右电机（逻辑功能）
    DEV_M3508_FRONT,  // 前电机（逻辑功能）
    DEV_M3508_BACK,   // 后电机（逻辑功能）
    DEV_M3508_ID_MAX
} DEV_M3508_ID_t;

/* 抽象反馈数据（工程单位，上层直接使用） */
typedef struct {
    float speed_rpm;   // 转速（rpm）
    float angle_deg;   // 角度（°，0~360）
    float current_A;   // 电流（A）
    float temp_c;      // 温度（℃）
    uint8_t valid;     // 数据有效性
} DEV_M3508_Feedback_t;

/* 电机控制结构体（封装双环PID和控制目标） */
typedef struct {
    DRV_PID_t speed_pid;    // 速度环PID（内环，调用通用PID）
    DRV_PID_t angle_pid;    // 角度环PID（外环，调用通用PID）
    BSP_M3508_ID_t bsp_id;  // 关联的板级ID（逻辑→物理映射）
    float target_speed;     // 目标转速（rpm）
    float target_angle;     // 目标角度（°）
    uint8_t init_flag;      // 初始化标志
} DEV_M3508_Handle_t;

/* DEV层接口（向上提供抽象控制，向下依赖BSP层） */
uint8_t dev_m3508_init(void);                                 // 抽象初始化
void    dev_m3508_set_pid_param(DEV_M3508_ID_t id, float speed_kp, float speed_ki, float speed_kd,
                                float angle_kp, float angle_ki, float angle_kd); // 设置PID参数
uint8_t dev_m3508_set_target_angle(DEV_M3508_ID_t id, float angle); // 设置目标角度
uint8_t dev_m3508_set_target_speed(DEV_M3508_ID_t id, float speed); // 设置目标转速
uint8_t dev_m3508_recv_feedback(void);                         // 读取反馈（透传BSP）
uint8_t dev_m3508_get_feedback(DEV_M3508_ID_t id, DEV_M3508_Feedback_t *fb); // 获取抽象反馈
void    dev_m3508_pid_calc(DEV_M3508_ID_t id);               // 双环PID计算

#endif /* DEV_M3508_H */
