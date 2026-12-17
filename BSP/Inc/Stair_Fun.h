#ifndef __STAIR_FUN_H_
#define __STAIR_FUN_H_

#include "dj_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stdio.h"
#include "cmsis_os.h"
#include "math.h"

//模块化封装：PID参数结构体
typedef struct
{
    // 高度调节PID（4/5/6/7号电机：角度环+速度环）
    PID_Str AnglePID_Height[8];
    PID_Str SpeedPID_Height[8];
    // 行进控制PID（0/1/2/3号电机：速度环）
    PID_Str SpeedPID_Go[4];
	
} StairPID_Typedef;
extern  StairPID_Typedef StairPID;
/*初始化*/
void Stair_PID_Init(void);
void stair_motor_init(void);

/*功能函数*/
void Front_up(void);    	//收前腿
void Front_down(void);    //放前腿
void Front_Zero(void);  	//刚好触底
void Front_Zero_2(void);

void Back_up(void);    		//收后腿
void Back_down(void);     //放后腿
void Back_Zero(void);     //刚好触底
void Back_Zero_2(void);

void zhilun_up(void);			//收支轮
void zhilun_down(void);		//放支轮

void Mocalun_Speed(int SPeed);  //摩擦轮

/*手动模式*/
 void Stair_Task_Contrl_Remote(void);

#endif
