#include "drv_can.h"
#include "gpio.h"

/* CAN句柄（需与CubeMX配置一致，此处以CAN1为例） */
extern CAN_HandleTypeDef hcan1;

/* CAN接收队列（深度10，存储CAN帧） */
QueueHandle_t xCANQueue = NULL;

/* CAN初始化（波特率：500Kbps常用，可修改） */
uint8_t drv_can_init(uint32_t baudrate) {
    /* 1. 初始化CAN接收队列 */
    xCANQueue = xQueueCreate(10, sizeof(DRV_CAN_Frame_t));
    if (xCANQueue == NULL) return 1;  // 队列创建失败

    /* 2. 配置CAN过滤器（单ID过滤，接收M3508反馈帧） */
    CAN_FilterTypeDef can_filter = {0};
    can_filter.FilterBank = 0;                // 过滤器组0
    can_filter.FilterMode = CAN_FILTERMODE_IDMASK;  // 掩码模式
    can_filter.FilterScale = CAN_FILTERSCALE_32BIT; // 32位过滤器
    can_filter.FilterIdHigh = 0x200 << 5;     // 过滤ID高16位（M3508反馈ID：0x201~0x204）
    can_filter.FilterIdLow = 0x0000;          // 过滤ID低16位
    can_filter.FilterMaskIdHigh = 0x7F0 << 5; // 掩码高16位（只匹配高4位：0x200）
    can_filter.FilterMaskIdLow = 0x0000;      // 掩码低16位
    can_filter.FilterFIFOAssignment = CAN_RX_FIFO0; // 匹配帧存入FIFO0
    can_filter.FilterActivation = ENABLE;     // 启用过滤器
    can_filter.SlaveStartFilterBank = 14;     // 从机过滤器起始组（单CAN无需修改）

    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter) != HAL_OK) return 2;

    /* 3. 启动CAN并开启接收中断 */
    if (HAL_CAN_Start(&hcan1) != HAL_OK) return 3;
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return 4;

    return 0;  // 初始化成功
}

/* 发送CAN帧（阻塞10ms，确保发送完成） */
uint8_t drv_can_send_frame(DRV_CAN_Frame_t *frame) {
    if (frame == NULL || frame->len > 8) return 1;

    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = frame->std_id;          // 目标ID
    tx_header.RTR = CAN_RTR_DATA;             // 数据帧
    tx_header.IDE = CAN_ID_STD;               // 标准ID
    tx_header.DLC = frame->len;               // 数据长度
    tx_header.TransmitGlobalTime = DISABLE;   // 不包含时间戳

    uint32_t tx_mailbox;
    /* 发送数据（阻塞10ms，避免一直等待） */
    if (HAL_CAN_AddTxMessage(&hcan1, &tx_header, frame->data, &tx_mailbox) != HAL_OK) return 2;

    /* 等待发送完成（超时10ms） */
    uint32_t timeout = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3) {
        if (HAL_GetTick() - timeout > 10) return 3;
    }

    return 0;  // 发送成功
}

/* 从队列读取CAN帧（超时10ms，兼容实时性） */
uint8_t drv_can_recv_frame_from_queue(DRV_CAN_Frame_t *frame) {
    if (frame == NULL) return 1;  // 参数错误

    /* 从队列读取数据，超时返回2，成功返回0 */
    if (xQueueReceive(xCANQueue, frame, pdMS_TO_TICKS(10)) == pdPASS) {
        return 0;
    } else {
        return 2;  // 队列空或超时
    }
}

/* CAN接收中断回调函数（HAL库自动调用，将帧存入队列） */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan1 || xCANQueue == NULL) return;

    DRV_CAN_Frame_t recv_frame = {0};
    CAN_RxHeaderTypeDef rx_header = {0};

    /* 读取接收FIFO中的帧 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, recv_frame.data) == HAL_OK) {
        recv_frame.std_id = rx_header.StdId;
        recv_frame.len = rx_header.DLC;

        /* 非中断上下文用xQueueSend，中断上下文必须用xQueueSendFromISR */
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSendFromISR(xCANQueue, &recv_frame, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);  // 触发任务切换
    }

    /* 重新开启接收中断（HAL库接收后需重新使能） */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}
