#include "bsp_m3508.h"
#include "gpio.h"
#include "string.h"

/* 板级映射：电机ID → CAN ID（与M3508电调配置一致） */
static const uint32_t bsp_m3508_can_id_map[BSP_M3508_ID_MAX] = {0x201, 0x202, 0x203, 0x204};

/* 硬件限制：M3508最大电流10A（对应C620电调指令值8192） */
#define BSP_M3508_MAX_CURRENT 8192

/* 板级反馈缓存（存储解析后的电机数据） */
static BSP_M3508_Feedback_t bsp_m3508_fb[BSP_M3508_ID_MAX] = {0};

/* 板级初始化（初始化CAN+硬件配置） */
uint8_t bsp_m3508_init(void) {
    /* 1. 初始化CAN外设（调用Driver层，上层无感） */
    if (drv_can_init(500000) != 0) return 1;

    /* 2. 使能CAN终端电阻（硬件依赖：PA10为终端电阻控制脚，高电平使能） */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);

    /* 3. 清空反馈缓存 */
    memset(bsp_m3508_fb, 0, sizeof(bsp_m3508_fb));
    return 0;
}

/* 设置电机控制电流（含硬件限幅，防止过流） */
uint8_t bsp_m3508_set_current(BSP_M3508_ID_t id, int16_t current) {
    if (id >= BSP_M3508_ID_MAX) return 1;

    /* 电流限幅（硬件保护，避免超过电机额定电流） */
    current = (current > BSP_M3508_MAX_CURRENT) ? BSP_M3508_MAX_CURRENT : current;
    current = (current < -BSP_M3508_MAX_CURRENT) ? -BSP_M3508_MAX_CURRENT : current;

    /* 封装CAN控制帧（C620电调协议：小端模式，电流占前2字节） */
    DRV_CAN_Frame_t tx_frame = {0};
    tx_frame.std_id = bsp_m3508_can_id_map[id];
    tx_frame.len = 8;
    tx_frame.data[0] = current & 0xFF;         // 电流低8位
    tx_frame.data[1] = (current >> 8) & 0xFF;  // 电流高8位

    /* 调用Driver层发送CAN帧 */
    return drv_can_send_frame(&tx_frame);
}

/* 内部函数：解析M3508 CAN反馈帧（C620协议） */
static uint8_t bsp_m3508_parse_frame(DRV_CAN_Frame_t *frame) {
    if (frame == NULL || frame->len != 8) return 1;

    /* 匹配电机ID（通过CAN ID关联板级ID） */
    BSP_M3508_ID_t motor_id = BSP_M3508_ID_MAX;
    for (uint8_t i = 0; i < BSP_M3508_ID_MAX; i++) {
        if (frame->std_id == bsp_m3508_can_id_map[i]) {
            motor_id = (BSP_M3508_ID_t)i;
            break;
        }
    }
    if (motor_id >= BSP_M3508_ID_MAX) return 2;  // 未匹配到电机

    /* 解析数据（严格遵循C620电调反馈协议） */
    bsp_m3508_fb[motor_id].speed_rpm = (int16_t)(frame->data[1] << 8 | frame->data[0]);
    bsp_m3508_fb[motor_id].angle_raw = (uint16_t)(frame->data[3] << 8 | frame->data[2]);
    bsp_m3508_fb[motor_id].current_mA = (int16_t)(frame->data[5] << 8 | frame->data[4]);
    bsp_m3508_fb[motor_id].temp = frame->data[6];
    bsp_m3508_fb[motor_id].valid = 1;  // 标记数据有效

    return 0;
}

/* 读取CAN队列并解析反馈（BSP层核心接口，屏蔽Driver调用） */
uint8_t bsp_m3508_recv_feedback(void) {
    DRV_CAN_Frame_t recv_frame;
    /* 调用Driver层读取队列，上层无需感知CAN细节 */
    uint8_t recv_status = drv_can_recv_frame_from_queue(&recv_frame);

    if (recv_status == 0) {
        return bsp_m3508_parse_frame(&recv_frame);  // 读取成功则解析
    } else if (recv_status == 2) {
        return 0;  // 队列空属于正常状态，返回成功
    } else {
        return recv_status;  // 参数错误返回异常
    }
}

/* 获取板级反馈数据（给DEV层调用） */
uint8_t bsp_m3508_get_feedback(BSP_M3508_ID_t id, BSP_M3508_Feedback_t *fb) {
    if (id >= BSP_M3508_ID_MAX || fb == NULL) return 1;
    if (bsp_m3508_fb[id].valid == 0) return 2;  // 数据无效

    /* 拷贝数据并清空有效标志（避免重复读取） */
    memcpy(fb, &bsp_m3508_fb[id], sizeof(BSP_M3508_Feedback_t));
    bsp_m3508_fb[id].valid = 0;
    return 0;
}
