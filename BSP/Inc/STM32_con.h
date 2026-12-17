#ifndef __STM32_CON_H
#define __STM32_CON_H

#include "main.h"

// 5个 float 全局结构体
typedef struct
{
    float f1;
    float f2;
    float f3;
    float f4;
    float f5;
} UART4_DataTypedef;

// 全局变量：接收 / 发送
extern UART4_DataTypedef uart4_rx_data;
extern UART4_DataTypedef uart4_tx_data;

// 函数
void UART4_Receive_Handler(UART_HandleTypeDef *huart);
void UART4_DMA_Init(void);
void UART4_Send_Data(void);

#endif
