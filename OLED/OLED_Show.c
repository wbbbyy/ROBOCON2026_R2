#include "OLED_Show.h"
#include "Chassis_Task.h"

int8_t Task1=0;
int8_t Task2=0;
int8_t Task3=0;
void OLED_Show(void)
{
////	printf(" %.1f|%.1f |%.1f |%.1f |%.1f \n\r",uart4_rx_data.f1,uart4_rx_data.f2,uart4_rx_data.f3,uart4_rx_data.f4,uart4_rx_data.f5);
//	char ShowStr[20];  // 存储字符串
//	// 清屏，准备刷新
//   OLED_NewFrame();
//
//	//在(0,0)位置显示
//	sprintf(ShowStr, "m=%.0f j=%.0f t=%d",uart4_rx_data.f1, uart4_rx_data.f4, HAL_GetTick()/1000);
//  OLED_PrintString(0, 0, ShowStr, &font14x14, OLED_COLOR_NORMAL);
//
//	//在(0,15)位置显示
//	sprintf(ShowStr, "Task1=%d tx-f4=%.0f",Task1,uart4_tx_data.f4);
//  OLED_PrintString(0, 15, ShowStr, &font14x14, OLED_COLOR_NORMAL);
//
//	//在(0,30)位置显示
//	sprintf(ShowStr, "Task2=%d  At=%d",Task2,At);
//  OLED_PrintString(0, 30, ShowStr, &font14x14, OLED_COLOR_NORMAL);
//
//	//在(0,45)位置显示
//	sprintf(ShowStr, "m1_pos=%.3f",motor[Motor1].para.pos);
//  OLED_PrintString(0, 45, ShowStr, &font14x14, OLED_COLOR_NORMAL);
//
//	// 把数据刷到屏幕上
//   OLED_ShowFrame();

}

//任务状态指示灯
void Task_LEDshow(uint8_t Task_num)
{
	if(Task_num == 1)
	{
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_10,GPIO_PIN_SET);
	}
	else if(Task_num == 2)
	{
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_10,GPIO_PIN_SET);
	}
	else if(Task_num == 3)
	{
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_10,GPIO_PIN_RESET);
	}
	else
	{
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin (GPIOF,GPIO_PIN_10,GPIO_PIN_SET);
	}

}



/**
 * @brief  在OLED上显示参数和当前状态
 * @param  status: 状态字符串，如 "Setting..." 或 "Running"
 *         - (0, 0): Location
 *         - (0,15): run_count
 *         - (0,30): TOTAL_RUN_COUNT
 *         - (0,45): 状态字符串
 */
void OLED_Show_Params(const char *status)
{
    char ShowStr[20];

    OLED_NewFrame();

    sprintf(ShowStr, "全局位置:%d", Location);
    OLED_PrintString(0, 0, ShowStr, &font14x14, OLED_COLOR_NORMAL);

    sprintf(ShowStr, "下一个矛头位置:%d", run_count);
    OLED_PrintString(0, 15, ShowStr, &font14x14, OLED_COLOR_NORMAL);

    sprintf(ShowStr, "Total Count:%d", TOTAL_RUN_COUNT);
    OLED_PrintString(0, 30, ShowStr, &font14x14, OLED_COLOR_NORMAL);

    OLED_PrintString(0, 45, (char *)status, &font14x14, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
}
