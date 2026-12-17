#ifndef __PID_H_
#define __PID_H_

#include "main.h"
#include "bsp_mcan.h"

#define max(x,y) (x>y?x:y)
#define min(x,y) (x<y?x:y)
#define limit(x,y,z) ((min(x,y))>z?(min(x,y)):(min(max(x,y),z)))   //限幅
#define limitt(x,a,b) (min(max(x,a),b))        //限幅  要求a<b
#define ABS(x)  ((x) > 0 ? (x) : -(x))   //取绝对值

typedef struct{
	float Kp;    //pid参数
	float Ki;
	float Kd;
	
	float Err;   //误差
	float Err1;
	float Err2; 
	
	float Isum;  //积分
	
	float Exp;   //期望值  测量值  输出值
	float Exp1;  //前一个期望值，用于前馈力矩
	float Mea;
	float Out;
	
	float Imax;  //积分限幅
	
	float Omin;  //输出限幅
	float Omax;
	float turn_direction;  //3508电机转动方向
	int turn_flag;//GM6020电机的转动方向
}PID_Str;
extern PID_Str motor_pid[4];
void PID_used_for_xunji_DM(PID_Str *PID);
void PID_Init(float Kp,float Ki,float Kd,float Imax,float Omin,float Omax,PID_Str *PID);//PID初始化
/****************************** M3508 驱动代码 *******************************/
void PID_Update_Inc(PID_Str *PID);
void PID_Update_Inc_KF(PID_Str *PID);
void PID_Update_Inc_for_wusua_motor(PID_Str *PID);//无刷电机不需要pid输出限制
void PID_Update_Pos_angle_3508(PID_Str *PID);

/****************************** M3508 驱动代码 *******************************/

/****************************** GM6020 驱动代码 *******************************/
void PID_Update_Pos_angle(PID_Str *PID);//单圈转动
void PID_Update_Pos(PID_Str *PID,float limit);
void PID_Update_Pos_6020(PID_Str *PID,float limit);
void PID_Update_Pos_angle_6020(PID_Str *PID);
void PID_Update_Pos_2(PID_Str *PID);
/****************************** GM6020 驱动代码 *******************************/

#endif
