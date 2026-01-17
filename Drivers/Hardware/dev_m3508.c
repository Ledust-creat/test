#include "dev_m3508.h"
#include "bsp_m3508.h"
#include "string.h"

/* 逻辑ID → 板级ID映射表（仅此处关联，上层无需修改） */
static const BSP_M3508_ID_t dev2bsp_map[DEV_M3508_ID_MAX] = {
    BSP_M3508_ID_1,  // 左电机 → 1号板级接口
    BSP_M3508_ID_2,  // 右电机 → 2号板级接口
    BSP_M3508_ID_3,  // 前电机 → 3号板级接口
    BSP_M3508_ID_4   // 后电机 → 4号板级接口
};

/* M3508固有参数（与硬件相关，抽象为常量） */
#define DEV_M3508_ANGLE_MAX  8191.0f   // 原始角度最大值
#define DEV_M3508_ANGLE_RATIO (360.0f / DEV_M3508_ANGLE_MAX) // 角度转换系数（raw→°）
#define DEV_M3508_MAX_SPEED  5000.0f   // 最大转速（rpm，M3508额定）
#define DEV_M3508_CURRENT_MAX  10.0f   // 最大电流（A）

/* 电机控制实例（全局唯一，管理所有逻辑电机） */
static DEV_M3508_Handle_t m3508_handle[DEV_M3508_ID_MAX] = {0};

/* 查找控制实例（内部工具函数） */
static DEV_M3508_Handle_t *dev_m3508_find_handle(DEV_M3508_ID_t id) {
    if (id >= DEV_M3508_ID_MAX || !m3508_handle[id].init_flag) {
        return NULL;
    }
    return &m3508_handle[id];
}

/* 抽象初始化（调用BSP层，完成硬件初始化和PID初始化） */
uint8_t dev_m3508_init(void) {
    /* 1. 初始化板级硬件（BSP层接口） */
    if (bsp_m3508_init() != 0) return 1;

    /* 2. 初始化每个逻辑电机的PID */
    for (uint8_t i = 0; i < DEV_M3508_ID_MAX; i++) {
        DEV_M3508_Handle_t *handle = &m3508_handle[i];
        handle->bsp_id = dev2bsp_map[i];  // 关联板级ID

        /* 初始化速度环PID（增量式，输出限幅=最大电流8192） */
        drv_pid_init(&handle->speed_pid, DRV_PID_VELOCITY,
                     1.2f, 0.1f, 0.05f, 8192.0f, 4096.0f);

        /* 初始化角度环PID（位置式，输出限幅=最大转速5000rpm） */
        drv_pid_init(&handle->angle_pid, DRV_PID_POSITION,
                     5.0f, 0.2f, 0.1f, 5000.0f, 2500.0f);

        handle->init_flag = 1;
        handle->target_speed = 0.0f;
        handle->target_angle = 0.0f;
    }

    return 0;
}

/* 设置双环PID参数（调试用，调用通用PID接口） */
void dev_m3508_set_pid_param(DEV_M3508_ID_t id, float speed_kp, float speed_ki, float speed_kd,
                             float angle_kp, float angle_ki, float angle_kd) {
    DEV_M3508_Handle_t *handle = dev_m3508_find_handle(id);
    if (handle == NULL) return;

    /* 配置速度环PID参数 */
    drv_pid_set_param(&handle->speed_pid, speed_kp, speed_ki, speed_kd,
                      8192.0f, 4096.0f);

    /* 配置角度环PID参数 */
    drv_pid_set_param(&handle->angle_pid, angle_kp, angle_ki, angle_kd,
                      5000.0f, 2500.0f);
}

/* 设置目标角度（角度环控制） */
uint8_t dev_m3508_set_target_angle(DEV_M3508_ID_t id, float angle) {
    DEV_M3508_Handle_t *handle = dev_m3508_find_handle(id);
    if (handle == NULL) return 1;

    /* 角度限幅（0~360°，符合实际需求） */
    angle = (angle < 0.0f) ? 0.0f : angle;
    angle = (angle > 360.0f) ? 360.0f : angle;
    handle->target_angle = angle;

    return 0;
}

/* 设置目标转速（速度环单独控制） */
uint8_t dev_m3508_set_target_speed(DEV_M3508_ID_t id, float speed) {
    DEV_M3508_Handle_t *handle = dev_m3508_find_handle(id);
    if (handle == NULL) return 1;

    /* 转速限幅（-额定~额定，防止超速） */
    speed = (speed < -DEV_M3508_MAX_SPEED) ? -DEV_M3508_MAX_SPEED : speed;
    speed = (speed > DEV_M3508_MAX_SPEED) ? DEV_M3508_MAX_SPEED : speed;
    handle->target_speed = speed;

    return 0;
}

/* 读取反馈（透传BSP层接口，屏蔽硬件细节） */
uint8_t dev_m3508_recv_feedback(void) {
    return bsp_m3508_recv_feedback();
}

/* 原始反馈→抽象反馈（单位转换，给上层提供工程单位） */
static void dev_m3508_convert_feedback(BSP_M3508_Feedback_t *bsp_fb, DEV_M3508_Feedback_t *dev_fb) {
    if (bsp_fb == NULL || dev_fb == NULL) return;

    dev_fb->speed_rpm = (float)bsp_fb->speed_rpm;
    dev_fb->angle_deg = (float)bsp_fb->angle_raw * DEV_M3508_ANGLE_RATIO;
    dev_fb->current_A = (float)bsp_fb->current_mA / 1000.0f;  // mA→A
    dev_fb->temp_c = (float)bsp_fb->temp;
    dev_fb->valid = bsp_fb->valid;
}

/* 获取抽象反馈数据（上层调用） */
uint8_t dev_m3508_get_feedback(DEV_M3508_ID_t id, DEV_M3508_Feedback_t *fb) {
    if (fb == NULL) return 1;
    DEV_M3508_Handle_t *handle = dev_m3508_find_handle(id);
    if (handle == NULL) return 2;

    /* 从BSP层获取原始数据 */
    BSP_M3508_Feedback_t bsp_fb;
    if (bsp_m3508_get_feedback(handle->bsp_id, &bsp_fb) != 0) return 3;

    /* 转换为工程单位 */
    dev_m3508_convert_feedback(&bsp_fb, fb);
    return 0;
}

/* 双环PID计算（核心控制逻辑：角度环→速度环→电流） */
void dev_m3508_pid_calc(DEV_M3508_ID_t id) {
    DEV_M3508_Handle_t *handle = dev_m3508_find_handle(id);
    if (handle == NULL) return;

    /* 1. 获取抽象反馈数据 */
    DEV_M3508_Feedback_t dev_fb;
    if (dev_m3508_get_feedback(id, &dev_fb) != 0 || dev_fb.valid == 0) return;

    /* 2. 角度环PID计算（外环：目标角度→目标转速） */
    float target_speed = drv_pid_calc(&handle->angle_pid, handle->target_angle, dev_fb.angle_deg);

    /* 3. 速度环PID计算（内环：目标转速→控制电流） */
    float control_current = drv_pid_calc(&handle->speed_pid, target_speed, dev_fb.speed_rpm);

    /* 4. 发送控制电流到BSP层（硬件执行） */
    bsp_m3508_set_current(handle->bsp_id, (int16_t)control_current);
}
