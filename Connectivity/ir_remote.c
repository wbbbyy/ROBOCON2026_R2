#include "ir_remote.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

IR_ReceiverTypeDef ir_rx = {0};

#define ARRAY_SIZE 12
#define FRAME_SIZE (ARRAY_SIZE + 2)

int8_t target_array[ARRAY_SIZE] = {0};
static uint8_t uart_tx_buffer[FRAME_SIZE];
static bool next_input_is_negative = false;

// 初始化，开启输入捕获中断
void IR_Init(TIM_HandleTypeDef *htim, uint32_t Channel) {
    HAL_TIM_IC_Start_IT(htim, Channel);
    ir_rx.state = 0;
    ir_rx.data_ready = false;
    ir_rx.last_time = 0;
    ir_rx.data_temp = 0;
    ir_rx.bit_count = 0;
    ir_rx.address = 0;
    ir_rx.command = 0;
    ir_rx.repeat_flag = false;
    memset(target_array, 0, sizeof(target_array));
}

// 核心状态机，在 HAL_TIM_IC_CaptureCallback 中调用
void IR_ProcessCapture(TIM_HandleTypeDef *htim, uint32_t current_time) {
    uint32_t diff_time;
    uint32_t arr_max = __HAL_TIM_GET_AUTORELOAD(htim);

    // 计算两次下降沿之间的时间差
    if (current_time >= ir_rx.last_time) {
        diff_time = current_time - ir_rx.last_time;
    } else {
        diff_time = (arr_max - ir_rx.last_time) + current_time + 1;
    }
    ir_rx.last_time = current_time;

    // 如果时间差超过最大周期重置状态机
    if (diff_time > 15000) {
//			printf ("diff_time=%d\n\r",diff_time);
        ir_rx.state = 0;
        return;
    }

    switch (ir_rx.state) {
        case 0: // 空闲状态，等待引导码
            if (diff_time >= NEC_START_MIN && diff_time <= NEC_START_MAX) {
                ir_rx.data_temp = 0;
                ir_rx.bit_count = 0;
                ir_rx.state = 1; // 引导码正确，进入数据接收状态
            } else if (diff_time >= NEC_REPEAT_MIN && diff_time <= NEC_REPEAT_MAX) {
                ir_rx.repeat_flag = true;
                ir_rx.data_ready = true;
//							printf("ready 1");
            }
            break;

        case 1: // 接收32位数据状态
            ir_rx.data_temp >>= 1; // LSB First

            if (diff_time >= NEC_BIT_1_MIN && diff_time <= NEC_BIT_1_MAX) {
                ir_rx.data_temp |= 0x80000000; // 收到逻辑 1
            } else if (diff_time >= NEC_BIT_0_MIN && diff_time <= NEC_BIT_0_MAX) {
                // 收到逻辑 0
            } else {
                ir_rx.state = 0; // 干扰数据，重置
                break;
            }

            ir_rx.bit_count++;
            if (ir_rx.bit_count >= 32) {
                uint8_t addr = (ir_rx.data_temp >> 0) & 0xFF;
                uint8_t addr_inv = (ir_rx.data_temp >> 8) & 0xFF;
                uint8_t cmd = (ir_rx.data_temp >> 16) & 0xFF;
                uint8_t cmd_inv = (ir_rx.data_temp >> 24) & 0xFF;

                if ((addr + addr_inv == 0xFF) && (cmd + cmd_inv == 0xFF)) {
                    ir_rx.address = addr;
                    ir_rx.command = cmd;
                    ir_rx.repeat_flag = false;
                    ir_rx.data_ready = true;
                }
                ir_rx.state = 0;
            }
            break;

        default:
            ir_rx.state = 0;
            break;
    }
}

// 键值映射函数：将命令码转换为实际按键数字
int8_t IR_GetButtonNumber(uint8_t command) {
    switch(command) {
        case 0x19: return 11;
        case 0x45: return 1;
        case 0x46: return 2;
        case 0x47: return 3;
        case 0x44: return 4;
        case 0x40: return 5;
        case 0x43: return 6;
        case 0x07: return 7;
        case 0x15: return 8;
        case 0x09: return 9;
        case 0x16: return 10;
        case 0x0D: return 12;

        case 0x18: return 13; // 上键
        case 0x1C: return 14; // OK键
        case 0x52: return 15; // 下键
        case 0x08: return 16; // 左键
        case 0x5A: return 17; // 右键

        default: return -1;  // 未知按键
    }
}

// 更新数组并触发串口6发送
void Update_Array_And_Send(int8_t key_val)
{
    static uint32_t last_valid_press_time = 0;
    uint32_t current_time = HAL_GetTick();

    // 防连发消抖
    if (current_time - last_valid_press_time < 250) {
        return;
    }
    last_valid_press_time = current_time;

    // 下键：数组全部清零
    if(key_val == 15)
    {
        memset(target_array, 0, sizeof(target_array));
//        printf("key15: clear array\n\r");

        // 清零后也发送一帧更新数据
        uart_tx_buffer[0] = 0xA2;
        memcpy(&uart_tx_buffer[1], target_array, ARRAY_SIZE * sizeof(int8_t));
        uart_tx_buffer[FRAME_SIZE - 1] = 0xB2;

        if (huart6.gState == HAL_UART_STATE_READY) {
            HAL_UART_Transmit_DMA(&huart6, uart_tx_buffer, FRAME_SIZE);
        }
        return;
    }

    // 拦截并处理负数修饰键
    if (key_val == 14) {
        next_input_is_negative = !next_input_is_negative;
//        printf("key14: negative toggle=%d\n\r", next_input_is_negative);
        return;
    }

    // 越界保护
    if (key_val < 1 || key_val > ARRAY_SIZE) {
        return;
    }

    // 存入数据
    if (next_input_is_negative) {
        target_array[key_val - 1] = -1;
        next_input_is_negative = false;
    } else {
        target_array[key_val - 1] = 1;
    }

    // 组装数据帧
    uart_tx_buffer[0] = 0xA2;
    memcpy(&uart_tx_buffer[1], target_array, ARRAY_SIZE * sizeof(int8_t));
    uart_tx_buffer[FRAME_SIZE - 1] = 0xB2;

    // 打印当前数组
    printf("array: [");
    for (int i = 0; i < ARRAY_SIZE; i++) {
        printf("%d", target_array[i]);
        if (i < ARRAY_SIZE - 1) printf(",");
    }
    printf("]\n\r");

    // 通过串口6 DMA发送
    if (huart6.gState == HAL_UART_STATE_READY) {
        HAL_UART_Transmit_DMA(&huart6, uart_tx_buffer, FRAME_SIZE);
    }
}
