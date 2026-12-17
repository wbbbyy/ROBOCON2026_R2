#ifndef __STAIR_TASK_H_
#define __STAIR_TASK_H_

#include <stdint.h>

#define Reached 65000

void Stair_Task_Contrl(void);
void Stair_Contrl (void);

float Find_Closest_Yaw_Target(float current_yaw);

//=============================================================================
// 光电门GPIO定义和触发条件配置
// 方便统一修改触发条件（高电平触发/低电平触发）
//=============================================================================
// 光电门GPIO引脚定义
#define GD_GPIO_PA1      GPIOA, GPIO_PIN_1    // 前光电1
#define GD_GPIO_PB11     GPIOB, GPIO_PIN_11   // 后光电2
#define GD_GPIO_PE9      GPIOE, GPIO_PIN_9    // 后光电4
#define GD_GPIO_PE11     GPIOE, GPIO_PIN_11   // 前光电3

// 光电门触发条件配置（修改这里即可改变触发方式）
// 0 = 低电平触发, 1 = 高电平触发
#define GD_TRIGGER_PA1   0   // 前光电1
#define GD_TRIGGER_PB11  1   // 后光电2
#define GD_TRIGGER_PE9   0   // 后光电4
#define GD_TRIGGER_PE11  0   // 前光电3

// 光电门全局状态变量
extern uint8_t GD_STATE_PA1;   // 前光电1状态 (0:未触发, 1:触发)
extern uint8_t GD_STATE_PB11;  // 后光电2状态 (0:未触发, 1:触发)
extern uint8_t GD_STATE_PE9;   // 后光电4状态 (0:未触发, 1:触发)
extern uint8_t GD_STATE_PE11;  // 前光电3状态 (0:未触发, 1:触发)

// 根据触发条件判断光电门是否触发
#define GD_CHECK_PA1()   ((HAL_GPIO_ReadPin(GD_GPIO_PA1 ) == GPIO_PIN_SET) ? GD_TRIGGER_PA1  : !GD_TRIGGER_PA1 )
#define GD_CHECK_PB11()  ((HAL_GPIO_ReadPin(GD_GPIO_PB11) == GPIO_PIN_SET) ? GD_TRIGGER_PB11 : !GD_TRIGGER_PB11)
#define GD_CHECK_PE9()   ((HAL_GPIO_ReadPin(GD_GPIO_PE9 ) == GPIO_PIN_SET) ? GD_TRIGGER_PE9  : !GD_TRIGGER_PE9 )
#define GD_CHECK_PE11()  ((HAL_GPIO_ReadPin(GD_GPIO_PE11) == GPIO_PIN_SET) ? GD_TRIGGER_PE11 : !GD_TRIGGER_PE11)


// 更新所有光电门状态（在任务中调用）
void GD_Update_All(void);
#endif
