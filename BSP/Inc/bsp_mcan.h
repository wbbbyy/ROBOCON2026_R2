#ifndef __MINECAN_H__
#define __MINECAN_H__

#include "main.h"
#include "string.h"

// 外部声明CAN句柄（若需使用CAN1可取消CAN1注释）
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

// 数据字节拆分宏：提取32位数据的第0~3个字节（小端模式）
#define BYTE0(data)  (*((char *)(&data) + 0))
#define BYTE1(data)  (*((char *)(&data) + 1))
#define BYTE2(data)  (*((char *)(&data) + 2))
#define BYTE3(data)  (*((char *)(&data) + 3))	

// CAN总线编号宏定义：简化数组索引，提高可读性
#define CAN_1    0   // CAN1总线对应索引
#define CAN_2    1   // CAN2总线对应索引

// 绝对值宏
#define ABS(x) ((x) > 0 ? (x) : -(x))

/**
 * @brief 电机反馈参数结构体
 * @note 存储大疆电机（GM6020/M3508）CAN总线反馈的各类状态参数
 */
typedef struct{
    uint16_t angle;        // 电机编码器原始角度：0~8191（对应机械角度0~360°，12位分辨率）
    int16_t speed;         // 电机编码器转速（单位：rpm/圈内脉冲数，随电机型号定义）
    int16_t current;       // 电机实际输出电流（对应电机扭矩，含方向）
    uint8_t temperature;   // 电机绕组温度，单位：℃
    uint16_t old_angle;    // 上一帧编码器原始角度（用于计算绝对角度的帧间对比）
    float abs_angle;       // 电机累计绝对角度（单位：°，解决原始角度0~8191循环问题）
    uint8_t cnt;           // 角度累计计数（记录编码器圈数溢出次数，辅助绝对角度计算）
}motor_inf_Str;

/**
 * @brief 电机电流控制结构体
 * @note 存储向大疆电机发送的电流控制指令（电流值对应电机目标扭矩）
 */
typedef struct{
    int16_t cur;           // 电机目标控制电流（含正负方向，对应正反转扭矩）
}motor_cur_Str;

// 全局变量外部声明（供其他文件调用）
extern int ABS_angle;                          // 绝对角度相关全局标识/参数
extern motor_cur_Str motor_voltage[2][8];      // 电机电压控制指令数组[CAN总线][电机编号]
extern motor_cur_Str motor_cur[2][8];          // 电机电流控制指令数组[CAN总线][电机编号]
extern motor_inf_Str motor_inf[2][8];          // 电机反馈数据数组[CAN总线][电机编号]，最大支持2路CAN×8个电机

extern CAN_TxHeaderTypeDef TxHeader;           // CAN通用发送报头（ID、数据长度、帧类型等）
extern CAN_RxHeaderTypeDef RxHeader;           // CAN通用接收报头（存储接收帧的ID、数据长度等信息）
extern uint8_t RxData[8];                      // CAN通用接收数据缓冲区（最多8字节，符合CAN帧规范）

// 函数声明（CAN总线及电机控制相关接口）
void Dji_Motor_Init(void);                     // 大疆电机CAN控制初始化（含参数、指令缓冲区初始化,开启fifo接收中断，CAN过滤器配置）
void Send_voltage(uint8_t CAN_Num);            // 发送电机电压控制指令（指定CAN总线）
void Send_cur(uint8_t CAN_Num);                // 发送电机电流控制指令（指定CAN总线，核心控制接口）
void can_config_filter(void);                  // CAN总线过滤器配置（过滤指定电机ID，减少无效中断）
void Get_ABS_angle(motor_inf_Str *motor);      // 计算电机累计绝对角度（处理编码器角度循环，填充abs_angle）
uint8_t HAL_CAN_SendTxMessage(CAN_HandleTypeDef *hcan,uint32_t std_id, uint8_t aData[],uint16_t lengh); // 封装CAN发送函数

#endif 
