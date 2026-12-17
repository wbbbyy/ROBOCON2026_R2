#ifndef __MY_MOTOR_H_
#define __MY_MOTOR_H_

#include "pid.h"

typedef enum {
    MOTOR_3508,
    MOTOR_GM6020
} Motor_Type;//定义电机类型枚举



void Set_Speed(int A, uint8_t can_num, uint8_t num);//最终发送电机速度

/****************************** GM6020  *******************************/
void PID_Control_GM6020_Speed(PID_Str *PID, float want_speed, uint8_t can_num, uint8_t num);
void GM6020_Position(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num);
void GM6020_Position_2(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num);

/****************************** GM6020  *******************************/


/****************************** M3508 *******************************/
void PID_Control_Speed(PID_Str* PID, float want_speed, uint8_t can_num, uint8_t num);
void PID_Control_Speed_chassis(PID_Str* PID, float want_speed, uint8_t can_num, uint8_t num);
void PID_Control_Speed_ND(PID_Str* PID, float want_speed, uint8_t can_num, uint8_t num);
void PID_Control_Angle_Pro(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num);

void claw_arm_control_Speed(PID_Str* PID, float want_speed, uint8_t can_num_1, uint8_t num_1, uint8_t can_num_2, uint8_t num_2);
void claw_arm_control_Angle(PID_Str *PID_A, PID_Str *PID_B, float want_angle, motor_inf_Str* motor_1,  motor_inf_Str* motor_2, uint8_t can_num1, uint8_t num1, uint8_t can_num2, uint8_t num2);
/****************************** M3508 *******************************/

#endif
