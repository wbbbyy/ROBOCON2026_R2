#ifndef __OLED_SHOW_H_
#define __OLED_SHOW_H_

#include "main.h"
#include "stdio.h"
#include "math.h"
#include "oled.h"
#include "STM32_con.h"

void OLED_Show(void);
void Task_LEDshow(uint8_t Task_num);
void OLED_Show_Params(const char *status);  // 显示参数和状态到OLED

#endif
