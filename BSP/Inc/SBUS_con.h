#ifndef  __SBUS_CON_H_
#define  __SBUS_CON_H_

#include "main.h"    // STM32主头文件，包含核心外设定义
#include "string.h"  // 字符串操作库（memcpy/strlen等）
#include "stdlib.h"  // 标准库（内存分配/数值转换等）
#include "usart.h"   // 串口驱动头文件，包含UART句柄/收发函数定义


/************************************* SBUS 遥控器数据解析 开始 *************************************/
// 遥控器拨码开关定义（注：拨码开关从遥控器最顶部往下拨动对应SWA~SWD）
#define SWA        SBusRemote.Channel[8]    // 顶部第一个拨码开关 SWA
#define SWB        SBusRemote.Channel[9]    // 第二个拨码开关 SWB
#define SWC        SBusRemote.Channel[10]   // 第三个拨码开关 SWC
#define SWD        SBusRemote.Channel[11]   // 第四个拨码开关 SWD

/* 遥控器摇杆通道定义 - 初始值1000，有效范围333~1666 */
#define left_ud    SBusRemote.Channel[1]    // 左摇杆 上下通道（上最大1666，下最小333）
#define left_lr    SBusRemote.Channel[0]    // 左摇杆 左右通道（左最大333，右最大1666）
#define right_ud   SBusRemote.Channel[2]    // 右摇杆 上下通道（上最大1666，下最小333）
#define right_lr   SBusRemote.Channel[3]    // 右摇杆 左右通道（左最大333，右最大1666）
/*超时时间定义  ms*/
#define SBUS_TIMEOUT_MS 200 
/**
 * @brief  SBUS遥控器数据结构体
 * @note   存储16个通道的原始数据，适配标准SBUS协议通道数
 */
typedef struct
{
    uint16_t Channel[16];  				 						// 16个通道数据，每个通道值范围333~1666
		uint8_t Flag;					 				 						//接收数据标志位
		uint32_t last_recv_time;       						// 最后一次收到有效数据的时间戳（ms）
}SBusRemote_t;

// 全局变量声明（外部文件可通过extern引用）
extern uint8_t SBus_Buf[30];       						// SBUS串口接收原始缓存数组
extern uint8_t SBusData[30];      						// SBUS数据处理后缓存数组
extern SBusRemote_t SBusRemote;    						// SBUS遥控器数据实例，存储解析后的各通道值

/*
 * @brief  SBUS串口接收数据回调处理函数
 * @param  huart: 串口句柄（如&huart1/&huart2，指定哪个串口接收SBUS数据）
 * @retval 无
 */
void SBus_Receive_Data(UART_HandleTypeDef *huart);

/**
 * @brief  解析SBUS原始数据，转换为通道有效值
 * @note   将SBus_Buf中的原始数据解析后，赋值到SBusRemote.Channel数组
 * @param  无
 * @retval 无
 */
void Get_SBusData(void);

void remote_died_control(void);//遥控器死区控制
void remote_control_Calculate(void);//遥控器数据转换
void SBus_Remote_Proc(void);//超时检测
/************************************* SBUS 遥控器数据解析 结束 *************************************/
#endif
