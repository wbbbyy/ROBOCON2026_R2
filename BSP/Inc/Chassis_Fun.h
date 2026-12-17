#ifndef __CHASSIS_FUN_H_
#define __CHASSIS_FUN_H_

#include "dj_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stdio.h"
#include "cmsis_os.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SBUS_con.h"

/*坐标参数结构体*/
typedef struct
{
    float speed_X;//X方向速度
    float speed_Y;//Y方向速度
    float speed_W;//角速度
    float speed_3508_K;//油门控制3508转速
}Chassis_Control;
extern Chassis_Control Chassis_Wheel;//结构体变量Chassis_Wheel，用于控制底盘xyw的运动

void chassis_control(float speed_X, float speed_Y, float speed_W);
void chassis_control_ROS(float speed_X, float speed_Y, float speed_W);
void chassis_control_2(float speed_X, float speed_Y, float speed_W);
void chassis_motor_pid_init(void);
void OmniWheel_Kinematics(float vx, float vy, float vw, float speed[4]);


#endif


