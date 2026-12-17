#ifndef IR_REMOTE_H
#define IR_REMOTE_H

#include "main.h" // 包含HAL库相关头文件
#include <stdint.h>
#include <stdbool.h>
#include "usart.h"

// NEC协议时序标准 (单位: 微秒 us)
// 引导码: 9ms低 + 4.5ms高 = 13.5ms (13500us)
// 重复码: 9ms低 + 2.25ms高 = 11.25ms (11250us)
// 逻辑0: 560us低 + 560us高 = 1.12ms (1120us)
// 逻辑1: 560us低 + 1690us高 = 2.25ms (2250us)

#define NEC_START_MIN       13000
#define NEC_START_MAX       14000
#define NEC_REPEAT_MIN      10500
#define NEC_REPEAT_MAX      12000
#define NEC_BIT_0_MIN       800
#define NEC_BIT_0_MAX       1400
#define NEC_BIT_1_MIN       1900
#define NEC_BIT_1_MAX       2600

// 红外接收状态结构体
typedef struct {
    uint8_t  state;         // 状态机当前状态
    uint32_t last_time;     // 上一次下降沿的时间戳
    uint32_t data_temp;     // 正在接收的32位数据缓存
    uint8_t  bit_count;     // 已接收的数据位数
    
    uint8_t  address;       // 解析出的地址码
    uint8_t  command;       // 解析出的命令码
    bool     data_ready;    // 新数据就绪标志
    bool     repeat_flag;   // 重复按键标志 (长按时生效)
} IR_ReceiverTypeDef;

extern IR_ReceiverTypeDef ir_rx;
extern int8_t ir_button_value;  
// 函数声明
void IR_Init(TIM_HandleTypeDef *htim, uint32_t Channel);
void IR_ProcessCapture(TIM_HandleTypeDef *htim, uint32_t current_time) ;
int8_t IR_GetButtonNumber(uint8_t command);
void Update_Array_And_Send(int8_t key_val);

#endif

