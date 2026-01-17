#ifndef DRV_PID_H
#define DRV_PID_H

#include <stdint.h>
#include <stdbool.h>

/* PID工作模式（位置式/增量式，适配不同控制场景） */
typedef enum {
    DRV_PID_POSITION,  // 位置式（适合角度、位置控制）
    DRV_PID_VELOCITY,  // 增量式（适合转速、电流控制）
    DRV_PID_MODE_MAX
} DRV_PID_Mode_t;

/* 通用PID结构体（与电机类型完全解耦） */
typedef struct {
    DRV_PID_Mode_t mode;      // 工作模式
    float kp;                 // 比例系数
    float ki;                 // 积分系数
    float kd;                 // 微分系数
    float max_out;            // 输出限幅（防止过流/过压）
    float max_iout;           // 积分限幅（抑制积分饱和）
    float ref;                // 目标值（外部传入）
    float fdb;                // 反馈值（外部传入）
    float out;                // 计算输出值
    float err[3];             // 误差缓存：err[0]=当前, err[1]=上一次, err[2]=上两次
    float integral;           // 积分累计值
    bool is_init;             // 初始化标志
} DRV_PID_t;

/* 通用PID接口（无电机依赖，关节电机可直接调用） */
void drv_pid_init(DRV_PID_t *pid, DRV_PID_Mode_t mode, float kp, float ki, float kd, 
                  float max_out, float max_iout);
void drv_pid_set_param(DRV_PID_t *pid, float kp, float ki, float kd, 
                       float max_out, float max_iout);
float drv_pid_calc(DRV_PID_t *pid, float ref, float fdb);
void drv_pid_reset(DRV_PID_t *pid);

#endif /* DRV_PID_H */
