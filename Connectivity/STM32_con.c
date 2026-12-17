#include "STM32_con.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>

// 全局变量
UART4_DataTypedef uart4_rx_data = {0};
UART4_DataTypedef uart4_tx_data = {0};

// 配置
#define UART4_MAX_RECV_LEN  64
#define UART4_FRAME_SIZE    22		//数据长度22字节，包头(1byte)+5个float数据(20byte)+包尾(1byte)
#define UART4_HEAD         0xEE //包头
#define UART4_TAIL         0xFF //包尾

// 接收缓冲区
uint8_t uart4_rx_buf[UART4_MAX_RECV_LEN] = {0};
uint16_t uart4_recv_len = 0;

//发送缓冲数组
static uint8_t tx_buf[UART4_FRAME_SIZE] = {0};

// 查找一帧完整数据
static uint8_t* uart4_find_packet(uint16_t* start_idx)
{
    while (*start_idx < uart4_recv_len)
    {
        if (uart4_rx_buf[*start_idx] == UART4_HEAD) break;
        (*start_idx)++;
    }

    if (*start_idx >= uart4_recv_len) return NULL;
    if ((*start_idx + UART4_FRAME_SIZE) > uart4_recv_len) return NULL;

    if (uart4_rx_buf[*start_idx + UART4_FRAME_SIZE - 1] != UART4_TAIL)
    {
        (*start_idx)++;
        return NULL;
    }

    uint8_t* packet = &uart4_rx_buf[*start_idx + 1];
    *start_idx += UART4_FRAME_SIZE;
    return packet;
}

// 解析 5 个 float 并存入接收数组
static uint8_t uart4_parse_float(uint8_t* bin, UART4_DataTypedef* data)
{
    memcpy(&data->f1, bin + 0, 4);
    memcpy(&data->f2, bin + 4, 4);
    memcpy(&data->f3, bin + 8, 4);
    memcpy(&data->f4, bin + 12, 4);
    memcpy(&data->f5, bin + 16, 4);
    return 1;
}

// 空闲中断处理
void UART4_Receive_Handler(UART_HandleTypeDef *huart)
{
    static uint16_t start_idx = 0;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStop(huart);

        uart4_recv_len = UART4_MAX_RECV_LEN - __HAL_DMA_GET_COUNTER(huart->hdmarx);

        while (1)
        {
            uint8_t* packet = uart4_find_packet(&start_idx);
            if (!packet) break;

            if (uart4_parse_float(packet, &uart4_rx_data))
            {
                   // 调试打印
//                printf("a=%.3f, b=%.3f, c=%.3f, d=%.3f, e=%.3f ",
//                    uart4_rx_data.f1,
//                    uart4_rx_data.f1,
//                    uart4_rx_data.f1,
//                    uart4_rx_data.f1,
//                    uart4_rx_data.f1);
            }
            else
            {
                printf("UART4 解析错误\r\n");
            }
        }

        // 剩余数据处理
        if (start_idx < uart4_recv_len)
        {
            memmove(uart4_rx_buf, &uart4_rx_buf[start_idx], uart4_recv_len - start_idx);
            uart4_recv_len -= start_idx;
            start_idx = 0;
        }
        else
        {
            memset(uart4_rx_buf, 0, UART4_MAX_RECV_LEN);
            uart4_recv_len = 0;
            start_idx = 0;
        }

        // 重启DMA接收
        HAL_UART_Receive_DMA(huart, uart4_rx_buf, UART4_MAX_RECV_LEN);
    }
}

// 初始化
void UART4_DMA_Init(void)
{
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart4, uart4_rx_buf, UART4_MAX_RECV_LEN);
}

// 发送一帧（全局变量 -> 串口）
void UART4_Send_Data(void) 
{
    tx_buf[0] = UART4_HEAD;

    memcpy(tx_buf + 1,  &uart4_tx_data.f1, 4);
    memcpy(tx_buf + 5,  &uart4_tx_data.f2, 4);
    memcpy(tx_buf + 9,  &uart4_tx_data.f3, 4);
    memcpy(tx_buf + 13, &uart4_tx_data.f4, 4);
    memcpy(tx_buf + 17, &uart4_tx_data.f5, 4);

    tx_buf[UART4_FRAME_SIZE - 1] = UART4_TAIL;

    HAL_UART_Transmit_DMA(&huart4, tx_buf, UART4_FRAME_SIZE);
}


