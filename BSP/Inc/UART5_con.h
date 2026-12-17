#ifndef __UART5_CON_H
#define __UART5_CON_H

#include "main.h"

/* ========== 接收帧定义（F103 -> 本板） ========== */
// 帧头(1) + ir_key(1) + 帧尾(1) = 3
#define UART5_RX_FRAME_SIZE    3
#define UART5_HEAD             0xAA
#define UART5_TAIL             0x55

/* ========== 运行时全局变量 ========== */
// 红外按键值（中断持续更新，任务直接读取）
extern volatile uint8_t uart5_ir_key;

/* ========== 函数声明 ========== */

// UART5初始化：开启空闲中断 + 启动DMA接收（仅接收红外按键值）
void UART5_Con_Init(void);

// 空闲中断处理（在 UART5_IRQHandler 中调用）
void UART5_Receive_Handler(UART_HandleTypeDef *huart);

#endif
