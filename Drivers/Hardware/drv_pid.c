#include "drv_pid.h"
#include <string.h>

/* PID初始化（指定模式和基础参数） */
void drv_pid_init(DRV_PID_t *pid, DRV_PID_Mode_t mode, float kp, float ki, float kd, 
                  float max_out, float max_iout) {
    if (pid == NULL || mode >= DRV_PID_MODE_MAX) return;

    memset(pid, 0, sizeof(DRV_PID_t));  // 清空结构体
    pid->mode = mode;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->is_init = true;
}

/* 运行中动态修改PID参数（调试用） */
void drv_pid_set_param(DRV_PID_t *pid, float kp, float ki, float kd, 
                       float max_out, float max_iout) {
    if (pid == NULL || !pid->is_init) return;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
}

/* PID核心计算（自动适配位置式/增量式） */
float drv_pid_calc(DRV_PID_t *pid, float ref, float fdb) {
    if (pid == NULL || !pid->is_init) return 0.0f;

    /* 更新目标值和反馈值 */
    pid->ref = ref;
    pid->fdb = fdb;
    pid->err[0] = ref - fdb;  // 计算当前误差

    float p_out = 0.0f, i_out = 0.0f, d_out = 0.0f;

    /* 位置式PID（输出与绝对位置相关，适合角度控制） */
    if (pid->mode == DRV_PID_POSITION) {
        p_out = pid->kp * pid->err[0];  // 比例项
        // 积分项（带限幅，防止积分饱和）
        pid->integral += pid->ki * pid->err[0];
        pid->integral = (pid->integral > pid->max_iout) ? pid->max_iout : pid->integral;
        pid->integral = (pid->integral < -pid->max_iout) ? -pid->max_iout : pid->integral;
        i_out = pid->integral;
        d_out = pid->kd * (pid->err[0] - pid->err[1]);  // 微分项（抑制震荡）
        pid->out = p_out + i_out + d_out;  // 总输出
    }
    /* 增量式PID（输出为变化量，适合转速控制） */
    else if (pid->mode == DRV_PID_VELOCITY) {
        p_out = pid->kp * (pid->err[0] - pid->err[1]);
        i_out = pid->ki * pid->err[0];
        d_out = pid->kd * (pid->err[0] - 2 * pid->err[1] + pid->err[2]);
        pid->out += p_out + i_out + d_out;  // 增量叠加
    }

    /* 输出限幅（统一处理） */
    pid->out = (pid->out > pid->max_out) ? pid->max_out : pid->out;
    pid->out = (pid->out< -pid->max_out) ? -pid->max_out : pid->out;

    /* 更新误差缓存（err[2]=上上次，err[1]=上次） */
    pid->err[2] = pid->err[1];
    pid->err[1] = pid->err[0];

    return pid->out;
}

/* PID状态重置（电机启停、故障恢复时用） */
void drv_pid_reset(DRV_PID_t *pid) {
    if (pid == NULL) return;

    pid->err[0] = pid->err[1] = pid->err[2] = 0.0f;
    pid->integral = 0.0f;
    pid->out = 0.0f;
    pid->ref = pid->fdb = 0.0f;
}
