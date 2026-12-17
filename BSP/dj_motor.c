#include "dj_motor.h"
#include "stdio.h"
#include "freertos.h"
#include "ROS_con.h"

extern PID_Str motor_pid[4];
/**
  * @brief  设置电机控制指令
  * @param  A: 控制指令值（3508为电流指令，GM6020为电压指令）
  * @param  can_num: CAN总线号（CAN1/CAN2）
  * @param  num: 电机编号（对应CAN ID）
  * @retval 无
  */
	//CAN_1 CAN_2都发送3508的电流值
void Set_Speed(int A, uint8_t can_num, uint8_t num)
{
    if (can_num == 1) {
        // 3508电机，通过数组设置对应的电流指令
        motor_cur[can_num][num].cur = A;
				Send_cur(CAN_2);
//					printf("A=%d",A);
    } else if (can_num == 0) {
        // GM6020电机，通过对应数组设置对应电压指令
        motor_cur[can_num][num].cur = A;
				Send_cur(CAN_1);
    }
}

/********************* GM6020 电机控制 *******************************/
/**
  * @brief  GM6020电机速度环PID控制
  * @param  PID: 速度环PID结构体指针
  * @param  want_speed: 目标速度
  * @param  can_num: CAN总线号（CAN1/CAN2）
  * @param  num: 电机编号（对应CAN ID）
  * @retval 无
  */
void PID_Control_GM6020_Speed(PID_Str *PID, float want_speed, uint8_t can_num, uint8_t num)
{
    PID->Exp = want_speed;
    PID->Mea = motor_inf[can_num][num].speed;
    PID_Update_Inc(PID);
    Set_Speed(PID->Out, can_num, num);
//		printf("%.1f ,%d ,%d \n\r ",want_speed , motor_inf[can_num][num].speed, (int)PID->Out);
//		  printf("PID->OMAX=%d \n\r",(int)PID->Omax);
}

/**
  * @brief  GM6020电机位置环PID控制（单圈角度）
  * @param  PID_A: 位置环PID结构体指针
  * @param  PID_B: 速度环PID结构体指针（位置环输出作为速度环输入）
  * @param  want_angle: 目标单圈角度
  * @param  motor: 电机信息结构体指针
  * @param  can_num: CAN总线号（CAN1/CAN2）
  * @param  num: 电机编号（对应CAN ID）
  * @retval 无
  */
void GM6020_Position(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num)
{
    motor->angle = motor_inf[can_num][num].angle;//当前角度值，一圈为0-8191，对应0~360度
		Get_ABS_angle(motor);//绝对角度值，即转的总角度值
    PID_A->Exp = want_angle;
    PID_A->Mea = motor->abs_angle;

//角度环PID计算 适配0-360度 单圈
		PID_Update_Pos_angle_6020(PID_A); 	
//    PID_Update_Pos_angle(PID_A);//备用
	
    PID_Control_GM6020_Speed(PID_B, PID_A->Out, can_num, num); 
//		printf("EXP_ang=%d, MEA_ang=%d,OUT_TO_V=%d\r\n",(int)PID_A->Exp,(int) motor->abs_angle,(int)PID_A->Out);

}

/**
  * @brief  GM6020电机位置环PID控制（绝对角度）
  * @param  PID_A: 位置环PID结构体指针
  * @param  PID_B: 速度环PID结构体指针（位置环输出作为速度环输入）
  * @param  want_angle: 目标绝对角度
  * @param  motor: 电机信息结构体指针
  * @param  can_num: CAN总线号（CAN1/CAN2）
  * @param  num: 电机编号（对应CAN ID）
  * @retval 无
  */
void GM6020_Position_2(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num)
{
    motor->abs_angle = motor_inf[can_num][num].abs_angle;
    PID_A->Exp = want_angle;
    PID_A->Mea = motor->abs_angle;
	
//	if(can_num==1&&num==0)printf("%.1f\r\n",motor->abs_angle);
//	if(can_num==1&&num==1)printf("%.1f\r\n",motor->abs_angle);
//	if(can_num==1&&num==2)printf("%.1f\r\n",motor->abs_angle);
//	if(can_num==1&&num==3)printf("%.1f\r\n",motor->abs_angle);
	
		PID_Update_Pos_2(PID_A);
    PID_Control_GM6020_Speed(PID_B, PID_A->Out, can_num, num);  //位置环输出作为速度环目标值
}
/****************************** GM6020 电机控制 *******************************/

/****************************** M3508 电机控制 *******************************/
/**
  * @brief  M3508电机速度环PID控制（带转向方向）
  * @param  PID: 速度环PID结构体指针
  * @param  want_speed: 目标速度
  * @param  can_num: CAN1 / CAN2
  * @param  num: 电机ID
  * @retval 无
  */
void PID_Control_Speed(PID_Str* PID, float want_speed, uint8_t can_num, uint8_t num)
{
    PID->Exp = want_speed * PID->turn_direction;
//		printf("exp_speed=%d,want_speed=%.1f,dir=%.1f,",(int)PID->Exp,want_speed,PID->turn_direction);
    PID->Mea = motor_inf[can_num][num].speed;
	  PID_Update_Pos_angle_3508(PID);//也使用位置式PID控制
		Set_Speed((int)PID->Out, can_num, num);
//		printf("%d, %d, %d  ",(int)PID->Exp,motor_inf[can_num][num].speed,(int)PID->Out);
//	if(PID==&motor_pid[0]){
//	printf("EXP_SPEED=%.2f ",want_speed * PID->turn_direction);
//	printf("MEA_SPEED=%df ",motor_inf[can_num][num].speed);
//	printf("PID->OMAX=%df   ",(int)PID->Omax);
//	printf("PID->OUT=%d  ",(int)PID->Out);
//		}
	
}
//调整之后给底盘保留的pid速度环控制
#define SPEED_FILTER_ALPHA 0.8f//低通滤波系数，越小滤波越强
void PID_Control_Speed_chassis(PID_Str* PID, float want_speed, uint8_t can_num, uint8_t num)
{
		static float last_motor_inf[2][8];
    PID->Exp = want_speed ;
    float filtered_speed = low_pass_filter(motor_inf[can_num][num].speed, SPEED_FILTER_ALPHA,&last_motor_inf[can_num][num]);
		PID->Mea = filtered_speed;
//		PID_Update_Pos_angle_3508(PID); //位置式PID
	  PID_Update_Inc_KF(PID);//带前馈力矩的增量式PID计算
		Set_Speed((int)PID->Out, can_num, num);
	
//		printf("%.2f ,%d ,%d  ",want_speed ,motor_inf[can_num][num].speed,(int)PID->Out);
//	if(PID==&motor_pid[0]){
//	printf("EXP_SPEED=%.2f   ",want_speed * PID->turn_direction);
//	printf("MEA_SPEED=%df ",motor_inf[can_num][num].speed);
//	printf("PID->OUT=%d  ",-(int)PID->Out);
//	printf("PID->OMAX=%df   ",(int)PID->Omax);
//		}
	
}
/**
  * @brief  M3508电机位置环PID控制（串级控制，绝对角度）
  * @param  PID_A: 位置环PID结构体指针
  * @param  PID_B: 速度环PID结构体指针（位置环输出作为速度环输入）
  * @param  want_angle: 目标绝对角度
  * @param  motor: 电机信息结构体指针
  * @param  can_num: CAN总线号（CAN1/CAN2）
  * @param  num: 电机ID
  * @retval 无
  */
void PID_Control_Angle_Pro(PID_Str *PID_A,PID_Str *PID_B, float want_angle, motor_inf_Str* motor, uint8_t can_num, uint8_t num)
{
    motor->angle = motor_inf[can_num][num].angle;//当前角度值，一圈为0-8191，对应0~360度
    Get_ABS_angle(motor);//绝对角度值，即转的总角度值
    PID_A->Exp = want_angle;
    PID_A->Mea = motor->abs_angle;
    PID_Update_Pos_angle_3508(PID_A);//位置式pid
	
//	printf(" %d, %.2f ,%d ",(int)PID_A->Exp,motor->abs_angle,(int)PID_A->Out);
	
    PID_Control_Speed(PID_B, PID_A->Out, can_num, num);//位置式速度环
//	printf("err=%d | ",(int)PID_A->Err);
//	printf("%d ,%d , %.3f ", num,motor->angle,motor->abs_angle);

}
/****************************** M3508 电机控制 *******************************/
