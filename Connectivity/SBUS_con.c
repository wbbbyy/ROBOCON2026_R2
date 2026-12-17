#include "SBUS_con.h"
#include "STM32_con.h"
#include "Chassis_Fun.h"

/************************************* SBUS 遥控器数据解析 开始 *************************************/
// SBUS接收相关全局变量
uint8_t SBus_Buf[30];        // SBUS DMA接收原始缓存
uint8_t SBusData[30];        // SBUS数据处理缓存（拷贝自原始缓存，防止DMA覆盖）
SBusRemote_t SBusRemote;     // SBUS遥控器解析后数据结构体实例


/**
 * @brief  解析SBUS原始数据为通道有效值
 * @note   按标准SBUS协议解析25字节数据，转换为16个通道的11位有效值(333~1666)
 * @param  无
 * @retval 无
 */
void Get_SBusData(void)
{
	// 先打印帧头，确认数据接收正常
	//    printf("SBusData[0] = 0x%02X  ", SBusData[0]);
	
	//  标记最后一次接收时间（更新时间戳）
        SBusRemote.last_recv_time = HAL_GetTick();
	//				printf ("SBus_rece_time=%d  ",SBusRemote.last_recv_time);
    if(SBusData[0] == 0x0F)  // 校验SBUS帧头（0x0F为有效帧头）
    {
        //From:https://blog.csdn.net/qq_31232793/article/details/80244211
        SBusRemote.Channel[0]  = ((SBusData[1]    |SBusData[2]<<8)                  & 0x07FF);
        SBusRemote.Channel[1]  = ((SBusData[2]>>3 |SBusData[3]<<5)                  & 0x07FF);
        SBusRemote.Channel[2]  = ((SBusData[3]>>6 |SBusData[4]<<2 |SBusData[5]<<10) & 0x07FF);
        SBusRemote.Channel[3]  = ((SBusData[5]>>1 |SBusData[6]<<7)                  & 0x07FF);
        SBusRemote.Channel[4]  = ((SBusData[6]>>4 |SBusData[7]<<4)                  & 0x07FF);
        SBusRemote.Channel[5]  = ((SBusData[7]>>7 |SBusData[8]<<1 |SBusData[9]<<9)  & 0x07FF);
        SBusRemote.Channel[6]  = ((SBusData[9]>>2 |SBusData[10]<<6)                 & 0x07FF);
        SBusRemote.Channel[7]  = ((SBusData[10]>>5|SBusData[11]<<3)                 & 0x07FF);
        SBusRemote.Channel[8]  = ((SBusData[12]   |SBusData[13]<<8)                 & 0x07FF);
        SBusRemote.Channel[9]  = ((SBusData[13]>>3|SBusData[14]<<5)                 & 0x07FF);
        SBusRemote.Channel[10] = ((SBusData[14]>>6|SBusData[15]<<2|SBusData[16]<<10)& 0x07FF);
        SBusRemote.Channel[11] = ((SBusData[16]>>1|SBusData[17]<<7)                 & 0x07FF);
        SBusRemote.Channel[12] = ((SBusData[17]>>4|SBusData[18]<<4)                 & 0x07FF);
        SBusRemote.Channel[13] = ((SBusData[18]>>7|SBusData[19]<<1|SBusData[20]<<9) & 0x07FF);
        SBusRemote.Channel[14] = ((SBusData[20]>>2|SBusData[21]<<6)                 & 0x07FF);
        SBusRemote.Channel[15] = ((SBusData[21]>>5|SBusData[22]<<3)                 & 0x07FF);

				//另一个遥控器映射
				uint16_t ch1=SBusRemote.Channel[2];
				uint16_t ch0=SBusRemote.Channel[3];
				uint16_t ch2=SBusRemote.Channel[1];
				uint16_t ch3=SBusRemote.Channel[0];
				uint16_t ch5=SBusRemote.Channel[7];
				uint16_t ch8=SBusRemote.Channel[9];
				uint16_t ch9=SBusRemote.Channel[8];
				uint16_t ch4=SBusRemote.Channel[5];
				uint16_t ch7=SBusRemote.Channel[6];
				
				SBusRemote.Channel[0] = ch0;
				SBusRemote.Channel[1] = ch1;
				SBusRemote.Channel[2] = ch2;
				SBusRemote.Channel[3] = ch3;
				SBusRemote.Channel[4] = ch4;
				SBusRemote.Channel[5] = ch5;
				SBusRemote.Channel[7] = ch7;
				SBusRemote.Channel[8] = ch8;
				SBusRemote.Channel[9] = ch9;
				
//				printf("CH0:%4d CH1:%4d CH2:%4d CH3:%4d "
//       "CH4:%4d CH5:%4d CH6:%4d CH7:%4d "
//       "CH8:%4d CH9:%4d CH10:%4d CH11:%4d "
//       "CH12:%4d CH13:%4d CH14:%4d CH15:%4d\r\n",
//       SBusRemote.Channel[0], SBusRemote.Channel[1],
//       SBusRemote.Channel[2], SBusRemote.Channel[3],
//       SBusRemote.Channel[4], SBusRemote.Channel[5],
//       SBusRemote.Channel[6], SBusRemote.Channel[7],
//       SBusRemote.Channel[8], SBusRemote.Channel[9],
//       SBusRemote.Channel[10], SBusRemote.Channel[11],
//       SBusRemote.Channel[12], SBusRemote.Channel[13],
//       SBusRemote.Channel[14], SBusRemote.Channel[15]);
						
    }
}

/**
 * @brief  SBUS串口IDLE中断接收回调函数
 * @note   基于DMA+IDLE中断实现SBUS数据接收，防止数据覆盖，兼容标准25字节SBUS帧
 * @param  huart: 串口句柄（指定接收SBUS数据的串口，如&huart2）
 * @retval 无
 */
void SBus_Receive_Data(UART_HandleTypeDef *huart)
{
	if(RESET != __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))   //检测到IDLE空闲中断（数据接收完成）
	{
		__HAL_UART_CLEAR_IDLEFLAG(huart);              //清除IDLE中断标志（必须清除，否则重复触发）
		memcpy(SBusData,SBus_Buf,25);                  //将DMA原始缓存数据拷贝到处理缓存，避免DMA覆盖
		Get_SBusData();                                //解析SBUS数据，转换为通道值 
		SBusRemote.Flag = 1;													 //数据有效，置位Flag=1
		memset(SBus_Buf,0,23);                         //清空DMA接收缓存
		HAL_UART_Receive_DMA(huart, SBus_Buf, 23);     //重新开启DMA接收，等待下一包数据 
	}
}
/*遥控器掉线保护控制*/
void SBus_Remote_Proc(void)
{
    // 超时检测：当前时间 - 最后接收时间 > 超时阈值，判定信号丢失
    if (HAL_GetTick() - SBusRemote.last_recv_time > SBUS_TIMEOUT_MS)
    {
        // 信号丢失，复位Flag=0（通知底盘控制信号无效）
        SBusRemote.Flag = 0;
        // 丢失时清空通道值，避免残留无效数据
        memset(SBusRemote.Channel, 0, sizeof(SBusRemote.Channel));
    }
}

/*遥控器死区控制*/
 void remote_died_control(void) {
	
    if (Chassis_Wheel.speed_X < 1100 && Chassis_Wheel.speed_X > 900)  Chassis_Wheel.speed_X = 1000;
    if (Chassis_Wheel.speed_Y < 1100 && Chassis_Wheel.speed_Y > 900)  Chassis_Wheel.speed_Y = 1000;
    if (Chassis_Wheel.speed_W < 1050 && Chassis_Wheel.speed_W > 950)  Chassis_Wheel.speed_W = 1000;
    if (Chassis_Wheel.speed_3508_K < 200)  Chassis_Wheel.speed_3508_K = 0;
}
 
/*遥控器数据转换*/
void remote_control_Calculate(void) 
{
    if (SBusRemote.Flag != 1){
//			printf  ("No effective SBusdata \n\r"); 
			return;
		}  // 未接收到有效数据则退出
//	printf ("effective SBusdata\n\r");

    Chassis_Wheel.speed_X = SBusRemote.Channel[2];   
    Chassis_Wheel.speed_Y = SBusRemote.Channel[3];    
    Chassis_Wheel.speed_W = SBusRemote.Channel[0];  
    Chassis_Wheel.speed_3508_K = SBusRemote.Channel[1];
		
    remote_died_control(); //遥控器死区控制

    // 通道值归一化处理，将原始值(333~1666)转换为实际控制量
//    Chassis_Wheel.speed_X = (Chassis_Wheel.speed_X == 1024) ? 0.0f : (Chassis_Wheel.speed_X - 1024) * 1.25f;	//-863~+802  
//    Chassis_Wheel.speed_Y = (Chassis_Wheel.speed_Y == 1024) ? 0.0f : (Chassis_Wheel.speed_Y - 1024) * 1.25f; 	//-863~+802
//    Chassis_Wheel.speed_W = (Chassis_Wheel.speed_W == 1024) ? 0.0f : (Chassis_Wheel.speed_W - 1024) * -1.0f; 	//-642~+691
//    Chassis_Wheel.speed_3508_K = (Chassis_Wheel.speed_3508_K < 400) ? 0.0f : (Chassis_Wheel.speed_3508_K - 400.0f) / (1811-400) * 2.44f;  // 0~2.44
	
		Chassis_Wheel.speed_3508_K = (Chassis_Wheel.speed_3508_K < 400) ? 0.0f : (Chassis_Wheel.speed_3508_K - 400.0f) / (1811-400) * 2.44f;  // 0~2.44
    Chassis_Wheel.speed_X = (Chassis_Wheel.speed_X == 1000) ? 0.0f : (Chassis_Wheel.speed_X - 1000) / 666.0f* Chassis_Wheel.speed_3508_K;	//0~2.44  
    Chassis_Wheel.speed_Y = (Chassis_Wheel.speed_Y == 1000) ? 0.0f : (Chassis_Wheel.speed_Y - 1000) / 666.0f* -Chassis_Wheel.speed_3508_K; //0~2.44
    Chassis_Wheel.speed_W = (Chassis_Wheel.speed_W == 1000) ? 0.0f : (Chassis_Wheel.speed_W - 1000) / 666.0f* -3.14f; 	//-3.14 ~ +3.14 rad/s
//		printf ("X:%f  Y:%f  W:%f",Chassis_Wheel.speed_X ,Chassis_Wheel.speed_Y,Chassis_Wheel.speed_W);
//		printf ("speed:%f\n\r",Chassis_Wheel.speed_3508_K);
}

/************************************* SBUS 遥控器数据解析 结束 *************************************/
