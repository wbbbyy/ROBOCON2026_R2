#ifndef __ROS_CON_H_
#define __ROS_CON_H_

#include "main.h"    // STM32主头文件，包含核心外设定义
#include "string.h"  // 字符串操作库（memcpy/strlen等）
#include "stdlib.h"  // 标准库（内存分配/数值转换等）
#include "usart.h"   // 串口驱动头文件，包含UART句柄/收发函数定义
#include "stdio.h"	 //标准库函数
#include "Chassis_Fun.h"

/************************************ 向ROS端反馈数据 开始******************************************/
// 发送数据结构体（和接收格式完全对应：9个float）
typedef struct
{
    float x;
    float y;
    float z;
    float w;
    float j;
    float m;
    float X;
    float Y;
    float Z;
} RosSendData_Typedef;

//发送数据缓冲区（外部可修改）
extern RosSendData_Typedef RosTxData;
void Ros_Send_Data(void);
/************************************ 向ROS端反馈数据 结束******************************************/

/************************************* ROS 数据解析 开始 *************************************/
typedef struct {
    float TransformVal[9];  // 存储x/y/z/w/j/m/X/Y/Z 9个浮点数据
} TF_Transform;
extern TF_Transform tf_transform; //接收数组

void Ros_Serial_Init(UART_HandleTypeDef *huart);
void Ros_Serial_Receive(UART_HandleTypeDef *huart);
static uint8_t bin_to_six_float(uint8_t* bin_data, float* out_x, float* out_y, float* out_z, 
                                float* out_w, float* out_j, float* out_m,float* out_X,float* out_Y,float* out_Z);
static uint8_t* find_packet(uint16_t* start_idx);
float low_pass_filter(float input, float alpha, float *last_value);
void ros_control_Calculate(void);
/************************************* ROS 数据解析 结束 *************************************/

#endif
