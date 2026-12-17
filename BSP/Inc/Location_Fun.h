#ifndef __MAOTOU_DIANWEI_H_
#define __MAOTOU_DIANWEI_H_
#include <stdbool.h>

extern float VX,VY,VW;

//定点函数
void Chassis_Localization(float target_x, float target_y, float target_yaw);		//先旋转后移动	
void Chassis_Localization_2(float target_x, float target_y, float target_yaw);	//先走w，再走y，最后走x
void Chassis_Localization_3(float target_x, float target_y, float target_yaw);  //先走wx，后走y
 
 //判断到位函数
bool Chassis_IsArrived(float target_x, float target_y, float target_w);					//正常到位判断，三个值同时判断
bool Chassis_IsArrived_2(float target_x, float target_y, float target_w);				//这个的容差给的大一点，给对接的时候用
bool Chassis_IsArrived_3(float target_x, float target_y, float target_w);				//先判断wy，只要x到位就立即返回true
bool Chassis_IsArrived_4(float target_x, float target_y, float target_w);				//这个的容差给的稍微大一点，九宫格取放FKS时使用

#endif

