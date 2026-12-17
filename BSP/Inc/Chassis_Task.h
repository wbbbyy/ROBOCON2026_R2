#ifndef __CHASSIS_TASK_H_
#define __CHASSIS_TASK_H_
#include "main.h"

#define Green_LED_ON HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET)
#define Green_LED_OFF HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET)

void Global_Location(void);	//基于全局位置的底盘任务管理
void Chassis_Task_Init(void); // 从Flash参数初始化Location和run_count

// 武馆底盘状态机定义
typedef enum
{
    CHASSIS_NORMAL_MODE,      // 正常ROS控制
    CHASSIS_GO_PRE_POINT,     // 去【夹取准备定点】
    CHASSIS_YAW_LOCK_MODE,    // 平移夹取
    CHASSIS_WAIT_5S_MODE,     // 夹取后等待3秒，夹爪收到位
    CHASSIS_GO_DOCK_POINT,    // 去【对接定点】
    CHASSIS_WAIT_10S_MODE,    // 对接后等待10秒
    CHASSIS_FINISH_ALL        // 全部3轮完成

} chassis_state_e;

extern float vx, vy, vw;
extern int M;													 //全局变量，夹取矛头标志位
extern uint8_t mm;										 //矛头夹取完成标志位，1-完成，0-未完成
void wuguan_Task(void);								 //武馆任务


// 梅林底盘状态机定义
typedef enum
{
    MEILIN_WAIT_IR_MODE,        // 等待红外指令（定点→接收IR→按键13→进入ROS控制）
    MEILIN_ROS_CTRL_MODE,       // 正常ROS控制模式
    MEILIN_HIGH_SUCK_MODE,      // 高吸低模式（j=1触发）
    MEILIN_LOW_SUCK_MODE,       // 低吸高模式（j=3触发）
    MEILIN_WAIT_FEEDBACK_MODE   // 等待另一块板子反馈
} meilin_state_e;
extern float meilin_uart4_f4;					 //全局变量，吸取KFS标志位
void meilin_Task(void);								 //梅林任务
extern uint8_t H400_KFS;								//吸高400KFS时的标志位

extern uint8_t Location;							 //全局变量，车身位置
extern uint8_t run_count;              // 当前执行次数（1~3）
extern uint8_t TOTAL_RUN_COUNT;        // 总的夹取次数（按键2可设1~3）

#endif

