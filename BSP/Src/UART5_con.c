#include "UART5_con.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>

/* ========== 接收相关 ========== */
#define UART5_MAX_RECV_LEN  64

// 接收缓冲区
static uint8_t uart5_rx_buf[UART5_MAX_RECV_LEN] = {0};
static uint16_t uart5_recv_len = 0;

// 运行时红外按键值（中断持续更新）
volatile uint8_t uart5_ir_key = 0;

/* ========== 接收帧解析 ========== */

/**
 * @brief  在接收缓冲区中查找一帧完整数据
 * @param  start_idx: 搜索起始索引（会被更新）
 * @return 帧数据指针（跳过帧头），未找到返回 NULL
 */
static uint8_t* uart5_find_packet(uint16_t *start_idx)
{
    while (*start_idx < uart5_recv_len)
    {
        if (uart5_rx_buf[*start_idx] == UART5_HEAD) break;
        (*start_idx)++;
    }

    // 剩余数据不足一帧
    if (*start_idx >= uart5_recv_len) return NULL;
    if ((*start_idx + UART5_RX_FRAME_SIZE) > uart5_recv_len) return NULL;

    // 校验帧尾
    if (uart5_rx_buf[*start_idx + UART5_RX_FRAME_SIZE - 1] != UART5_TAIL)
    {
        (*start_idx)++;
        return NULL;
    }

    // 返回帧头之后的数据区
    uint8_t *packet = &uart5_rx_buf[*start_idx + 1];
    *start_idx += UART5_RX_FRAME_SIZE;
    return packet;
}

/* ========== 按键映射表（F103发来的原始值 → 重映射值） ========== */
static const uint8_t uart5_key_remap[18] = {
     0,   // 0  → 0
    12,   // 1  → 12
     9,   // 2  → 9
     6,   // 3  → 6
     3,   // 4  → 3
    11,   // 5  → 11
     8,   // 6  → 8
     5,   // 7  → 5
     2,   // 8  → 2
    10,   // 9  → 10
     7,   // 10 → 7
     4,   // 11 → 4
     1,   // 12 → 1
    13,   // 13 → 13 (不变)
    14,   // 14 → 14 (不变)
    15,   // 15 → 15 (不变)
    16,   // 16 → 16 (不变)
    17,   // 17 → 17 (不变)
};

/**
 * @brief  解析一帧数据，提取红外按键值并重映射
 * @param  data: 指向帧头之后的数据区
 *         布局: [ir_key(1)]
 */
static void uart5_parse_frame(uint8_t *data)
{
    uint8_t raw_key = data[0];
    if (raw_key < 18) {
        uart5_ir_key = uart5_key_remap[raw_key];
    } else {
        uart5_ir_key = raw_key;  // 超出范围保持原值
    }
}

/* ========== 初始化与中断 ========== */

/**
 * @brief  UART5 初始化：开启空闲中断 + 启动 DMA 接收
 */
void UART5_Con_Init(void)
{
    __HAL_UART_ENABLE_IT(&huart5, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart5, uart5_rx_buf, UART5_MAX_RECV_LEN);
//    printf("[UART5] Init OK\r\n");
}

/**
 * @brief  UART5 空闲中断处理（在 UART5_IRQHandler 中调用）
 *         仅解析 ir_key
 */
void UART5_Receive_Handler(UART_HandleTypeDef *huart)
{
    static uint16_t start_idx = 0;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStop(huart);

        uart5_recv_len = UART5_MAX_RECV_LEN - __HAL_DMA_GET_COUNTER(huart->hdmarx);
			
				//打印串口5收到的全部原始数据
//				printf("UART5 recv len: %d | data: ",uart5_recv_len);
//				for(uint16_t i = 0; i < uart5_recv_len; i++)
//				{
//						printf("%02X ",uart5_rx_buf[i]);//以十六进制输出，方便查看帧包头、校验位
//				}
//				printf("\r\n");
        // 逐帧解析
        while (1)
        {
            uint8_t *packet = uart5_find_packet(&start_idx);
            if (!packet) break;
            uart5_parse_frame(packet);
        }

        // 处理剩余数据
        if (start_idx < uart5_recv_len)
        {
            memmove(uart5_rx_buf, &uart5_rx_buf[start_idx], uart5_recv_len - start_idx);
            uart5_recv_len -= start_idx;
            start_idx = 0;
        }
        else
        {
            memset(uart5_rx_buf, 0, UART5_MAX_RECV_LEN);
            uart5_recv_len = 0;
            start_idx = 0;
        }

        // 重启 DMA 接收
        HAL_UART_Receive_DMA(huart, uart5_rx_buf, UART5_MAX_RECV_LEN);
    }
}
