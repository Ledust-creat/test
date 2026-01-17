#include "app_m3508.h"
#include "dev_m3508.h"

/* 静态任务内存（避免动态内存分配，减少碎片） */
static StackType_t m3508_task_stack[M3508_TASK_STACK];
static StaticTask_t m3508_task_obj;

/* M3508控制任务（10ms周期，与电调通信周期匹配） */
void app_m3508_task(void *param) {
    TickType_t xLastWakeTime = xTaskGetTickCount();

    /* 1. 初始化电机（仅调用DEV层接口，无底层依赖） */
    if (dev_m3508_init() != 0) {
//        HAL_UART_Transmit(&huart1, (uint8_t*)"M3508 Init Fail!\r\n", 18, 100);
        while (1) { HAL_Delay(100); }  // 初始化失败，死循环提示
    }
//    HAL_UART_Transmit(&huart1, (uint8_t*)"M3508 Init Success!\r\n", 21, 100);

    /* 2. 配置PID参数（示例：左电机参数，可通过上位机动态修改） */
    dev_m3508_set_pid_param(DEV_M3508_LEFT,
                            1.5f, 0.12f, 0.06f,  // 速度环PID（调试后参数）
                            5.5f, 0.25f, 0.12f); // 角度环PID（调试后参数）

    /* 3. 设置控制目标（左电机转到90°，右电机转速1000rpm） */
    dev_m3508_set_target_angle(DEV_M3508_LEFT, 90.0f);
    dev_m3508_set_target_speed(DEV_M3508_RIGHT, 1000.0f);

    /* 任务主循环（10ms周期，确保控制稳定性） */
    while (1) {
        /* 4. 读取电机反馈（DEV层接口） */
        dev_m3508_recv_feedback();

        /* 5. 执行双环PID计算（核心控制） */
        dev_m3508_pid_calc(DEV_M3508_LEFT);
        dev_m3508_pid_calc(DEV_M3508_RIGHT);

        /* 6. 调试：每100ms打印一次左电机数据（10个周期打印一次） */
        static uint8_t cnt = 0;
        if (++cnt >= 10) {
//            app_m3508_printf_feedback(DEV_M3508_LEFT);
            cnt = 0;
        }

        /* 严格10ms周期调度 */
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));
    }
}

/* 创建M3508控制任务（静态创建，内存可控） */
void app_m3508_task_create(void) {
    xTaskCreateStatic(app_m3508_task,
                      "M3508_Ctrl_Task",
                      M3508_TASK_STACK,
                      NULL,
                      M3508_TASK_PRIO,
                      m3508_task_stack,
                      &m3508_task_obj);
}
