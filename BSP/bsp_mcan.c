
/*-----------------------------CAN_1 和 CAN_2 都向3508发送电流值-------------------------------------------*/
#include "bsp_mcan.h"
#include "main.h"
#include "stdio.h"
#include "can.h"

// CAN收发头结构体定义
CAN_TxHeaderTypeDef	TxHeader;      // CAN发送帧头
CAN_RxHeaderTypeDef	RxHeader;      // CAN接收帧头
// 大疆电机CAN总线映射 - CAN1控制GM6020，CAN2控制3508
#define DJI_can_1  hcan1           // CAN1 对应 M3508 电机
#define DJI_can_2  hcan2           // CAN2 对应 M3508 电机
 
//////////////////////////////////////////////////////////////////////////////////	 
//函数名称：Dji_Motor_Init
//函数作用：CAN滤波器配置，初始化大疆电机CAN通信
//入口参数：无
//返回值：无
//说    明：配置CAN1/CAN2滤波器，开启接收中断，初始化电机信息
//作    者：MrPKnight
//时    间：2022.06.08
//////////////////////////////////////////////////////////////////////////////////
void Dji_Motor_Init(void)
{
	CAN_FilterTypeDef filter;
	
   // 配置can1的滤波器
	filter.FilterBank=0;            // 滤波器编号0
	filter.FilterMode=CAN_FILTERMODE_IDMASK; // 掩码模式
	filter.FilterScale=CAN_FILTERSCALE_32BIT;// 32位滤波器宽度
	filter.FilterIdHigh=0x0000;     // 滤波器ID高位
	filter.FilterIdLow=0x0000;      // 滤波器ID低位
	filter.FilterMaskIdHigh=0x0000; // 滤波器掩码高位（接收所有报文）
	filter.FilterMaskIdLow=0x0000;  // 滤波器掩码低位
	filter.FilterFIFOAssignment=CAN_FILTER_FIFO0; // 映射到FIFO0
	filter.FilterActivation=ENABLE; // 使能滤波器
	filter.SlaveStartFilterBank = 14;  // 从滤波器14开始分配给从CAN（可适配GM6020）
	if(HAL_CAN_ConfigFilter(&DJI_can_1,&filter)!=HAL_OK)// 将配置应用到can1
	{
		Error_Handler();// 错误处理 打印error
	}
	HAL_CAN_Start(&DJI_can_1);// 启动can1外设，使其进入工作状态
	// 开启接收中断，当can1的fifo0中有新报文时，触发中断回调函数
	HAL_CAN_ActivateNotification(&DJI_can_1, CAN_IT_RX_FIFO0_MSG_PENDING);
	
   // 配置can2的滤波器 
	filter.FilterBank=14;           // 滤波器编号14
	filter.FilterMode=CAN_FILTERMODE_IDMASK;// 掩码模式
	filter.FilterScale=CAN_FILTERSCALE_32BIT;// 32位滤波器宽度
	filter.FilterIdHigh=0x0000;
	filter.FilterIdLow=0x0000;
	filter.FilterMaskIdHigh=0x0000;
	filter.FilterMaskIdLow=0x0000;
	filter.FilterFIFOAssignment=CAN_FILTER_FIFO0;// 映射到FIFO0
	filter.FilterActivation=ENABLE;
	filter.SlaveStartFilterBank = 14;
	if(HAL_CAN_ConfigFilter(&DJI_can_2,&filter)!=HAL_OK)
	{
		Error_Handler();
	}
	HAL_CAN_Start(&DJI_can_2);      // 启动CAN2
	HAL_CAN_ActivateNotification(&DJI_can_2, CAN_IT_RX_FIFO0_MSG_PENDING); // 开启CAN2接收中断
	
	motor_inf[CAN_1][0].cnt = 0;  // 上电电机圈数计数初始化为0
} 

//////////////////////////////////////////////////////////////////////////////////	 
//函数名称：CAN中断回调函数（HAL_CAN_RxFifo0MsgPendingCallback）
//函数作用：解析CAN1/CAN2接收的大疆电机反馈数据，更新电机信息
//入口参数：hcan - CAN句柄（&hcan1/&hcan2）
//返回值：无
//说    明：分别解析CAN_1 M3508(MotorNum=0-7)和CAN_2 M3508(MotorNum=0-7)反馈数据
//作    者：MrPKnight
//时    间：2022.06.08
//////////////////////////////////////////////////////////////////////////////////

// 定义二维数组存储电机信息 - [CAN号(0=CAN1,1=CAN2)][电机编号(0-7)]
motor_inf_Str motor_inf[2][8];

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{  
	static CAN_RxHeaderTypeDef  RxMessage; // 接收报头信息，如报文ID、数据长度等
	static uint8_t Data[8];                // 存储最多8字节的电机反馈数据
	uint8_t MotorNum ;                     // 标记当前是第几个电机

	/* GM3508电机数据解析 - CAN1 */
	if (hcan->Instance==DJI_can_1.Instance)
	{
		// 从can1的fifo0读取接收的报文，报头和数据存入对应变量
		HAL_CAN_GetRxMessage(&DJI_can_1,0,&RxMessage,Data);
		
		MotorNum = RxMessage.StdId - 0x201; // CAN_1 M3508反馈ID从0x201开始，为8个电机编号
		/*
		电机ID 001:MotorNum=0  反馈标识0X205
		电机ID 010:MotorNum=1  反馈标识0X206
		电机ID 011:MotorNum=2  反馈标识0X207
		电机ID 100:MotorNum=3  反馈标识0X208
		...
		四个电机控制标识都为0x1FF
		*/
		if( MotorNum >7 )return; // 电机编号超出范围，直接返回

		// 解析对应电机号的反馈数据：角度、速度、电流、温度
		motor_inf[CAN_1][MotorNum].angle = ((uint16_t)Data[0]<<8) + (uint16_t)Data[1];
		motor_inf[CAN_1][MotorNum].speed = ((int16_t)Data[2]<<8) + (int16_t)Data[3];
		motor_inf[CAN_1][MotorNum].current = ((int16_t)Data[4]<<8) + (int16_t)Data[5];
		motor_inf[CAN_1][MotorNum].temperature = Data[6];
		// 计算电机的绝对角度（电机编码12位循环，需累加至总旋转角度）
		Get_ABS_angle(&motor_inf[CAN_1][MotorNum]);
 //  printf("%.2f\r",motor_inf[CAN_1][MotorNum].angle);
	}

	
	/* 底盘M3508电机数据解析 - CAN2 */
	if (hcan->Instance==DJI_can_2.Instance)
	{
		HAL_CAN_GetRxMessage(&DJI_can_2,0,&RxMessage,Data);
		
		MotorNum = RxMessage.StdId - 0x201 ; // CAN_2 M3508反馈ID从0x201开始，为4个电机编号
		if( MotorNum >7 )return;

		// 解析M3508电机反馈数据：角度、速度、电流、温度
		motor_inf[CAN_2][MotorNum].angle = ((uint16_t)Data[0]<<8) + (uint16_t)Data[1];
		motor_inf[CAN_2][MotorNum].speed = ((int16_t)Data[2]<<8) + (int16_t)Data[3];
		motor_inf[CAN_2][MotorNum].current = ((int16_t)Data[4]<<8) + (int16_t)Data[5];
		motor_inf[CAN_2][MotorNum].temperature = Data[6];
		// 计算M3508电机绝对角度
		Get_ABS_angle(&motor_inf[CAN_2][MotorNum]);
	}
	
	// 该中断完成后，重新开启can1和can2的fifo0接收中断，等待下一包数据
	HAL_CAN_ActivateNotification(&DJI_can_2,CAN_IT_RX_FIFO0_MSG_PENDING);
	HAL_CAN_ActivateNotification(&DJI_can_1,CAN_IT_RX_FIFO0_MSG_PENDING);
}

//////////////////////////////////////////////////////////////////////////////////	 
//函数名称：Send_cur
//函数作用：发送电流值 控制两个通道的M3508电机 CAN_1 和 CAN_2	都使用这个函数发送电流值
//入口参数：CAN_Num - CAN总线号（CAN_1/CAN_2）
//返回值：无
//说    明：向指定CAN总线发送8个电机的电流指令，分0x200/0x1FF两个ID发送
//////////////////////////////////////////////////////////////////////////////////
// 存储电机电流指令的二维数组 - [CAN号][电机编号]
motor_cur_Str motor_cur[2][8];

void Send_cur(uint8_t CAN_Num)// 向指定的can通道发送电流数据
{	
	CAN_HandleTypeDef     Send_Can; // 发送用CAN句柄
	uint8_t msg[8];                 // 8字节发送缓存
		
	// 使用CAN_1或者CAN_2控制M3508
	if(CAN_Num == CAN_1 )  Send_Can = DJI_can_1;
	else if(CAN_Num == CAN_2  ) Send_Can = DJI_can_2;
		        
		
	// 拼接前4个电机的电流指令（ID:0x200）
	msg[0] = BYTE1(motor_cur[CAN_Num][0].cur);
	msg[1] = BYTE0(motor_cur[CAN_Num][0].cur);   
	msg[2] = BYTE1(motor_cur[CAN_Num][1].cur);
	msg[3] = BYTE0(motor_cur[CAN_Num][1].cur);    
	
	msg[4] = BYTE1(motor_cur[CAN_Num][2].cur);
	msg[5] = BYTE0(motor_cur[CAN_Num][2].cur);   
	msg[6] = BYTE1(motor_cur[CAN_Num][3].cur);
	msg[7] = BYTE0(motor_cur[CAN_Num][3].cur); 
	HAL_CAN_SendTxMessage(&Send_Can,0x200, msg,8);// 发送前四个电机（ID:0x200）

	// 拼接后4个电机的电流指令（ID:0x1FF）
	msg[0] = BYTE1(motor_cur[CAN_Num][4].cur);
	msg[1] = BYTE0(motor_cur[CAN_Num][4].cur);    
	msg[2] = BYTE1(motor_cur[CAN_Num][5].cur);
	msg[3] = BYTE0(motor_cur[CAN_Num][5].cur);     
	
	msg[4] = BYTE1(motor_cur[CAN_Num][6].cur);
	msg[5] = BYTE0(motor_cur[CAN_Num][6].cur);  
	msg[6] = BYTE1(motor_cur[CAN_Num][7].cur);
	msg[7] = BYTE0(motor_cur[CAN_Num][7].cur); 
	HAL_CAN_SendTxMessage(&Send_Can,0x1FF, msg,8);// 发送后四个电机（ID:0x1FF）
}


//////////////////////////////////////////////////////////////////////////////////	 
//函数名称：get_total_angle
//函数作用：大疆电机绝对角度计算（备用方法）
//入口参数：motor - 电机反馈参数结构体指针 motor_inf_Str *motor
//返回值：无（累加至motor->abs_angle）
//说    明：通过比较当前/历史角度，计算最小旋转增量，累加得到总角度
//////////////////////////////////////////////////////////////////////////////////
void get_total_angle(motor_inf_Str *motor){
	
	int res1, res2, delta;
	if(motor->angle < motor->old_angle){			// 当前角度小于上一次角度（跨圈）
		res1 = motor->angle + 8192 - motor->old_angle;	// 正跨圈，delta=+
		res2 = motor->angle - motor->old_angle;				// 负方向，delta=-
	}else{	// angle > last 正常旋转
		res1 = motor->angle - 8192 - motor->old_angle ;// 负跨圈	delta -
		res2 = motor->angle - motor->old_angle;				// 正方向	delta +
	}
	
	// 选择绝对值最小的增量（实际旋转角度）
	if(ABS(res1)<ABS(res2))
		delta = res1;
	else
		delta = res2;

	motor->abs_angle += delta; // 累加至绝对角度
	motor->old_angle = motor->angle; // 更新历史角度
}

//////////////////////////////////////////////////////////////////////////////////	 
//函数名称：Get_ABS_angle
//函数作用：DJI电机ABS绝对角度获取（主方法）
//入口参数：电机反馈参数结构体 motor_inf_Str *motor
//返回值：加载到电机反馈参数motor->abs_angle
//说    明：motor->cnt=3 清空ABS角度 函数放到对应CAN回调函数
//作    者：殷伦
//时    间：2023.05.10
//////////////////////////////////////////////////////////////////////////////////
void Get_ABS_angle(motor_inf_Str *motor)
{
	int err1,err2,err3,err;
	if(motor->cnt)// 上电初始化（cnt>0时执行）
	{
		motor->cnt--;
		motor->abs_angle=0;// 绝对角度先清零
		motor->old_angle=motor->angle;// 初始化历史角度为当前角度
	}
	// 计算三个角度偏差值，判断是否跨圈
	err1 = motor->angle - motor->old_angle;// 距离上次的角度差，即旋转的角度;;;;
	err2 = err1+8191;// 旋转的角度加一圈（8192个编码值，取8191）
	err3 = err1-8191;// 旋转的角度减一圈
	err  = ((ABS(err1)<ABS(err2)) ? err1 : err2);// 选择最小误差
	// 获取绝对角度：三个误差中绝对值最小的一个进行累加
	motor->abs_angle += ((ABS(err)<ABS(err3)) ? err : err3);
	motor->old_angle=motor->angle;// 上次的角度更新为当前角度
}

/*CAN发送数据，入口参数为要发送的数组指针，数据长度，返回0表示发送数据无异常，返回1表示传输异常*/
uint8_t HAL_CAN_SendTxMessage(CAN_HandleTypeDef *hcan,uint32_t std_id, uint8_t aData[],uint16_t lengh)
{
	uint32_t TxMailBox;          // 发送邮箱编号
	uint8_t FreeTxMailBoxNum;    // 空闲发送邮箱数量
	CAN_TxHeaderTypeDef TxHeader;// 发送帧头定义
	
	// 配置CAN发送帧头
	TxHeader.StdId = std_id;     // 标准帧ID
	TxHeader.DLC = lengh;        // 数据长度（1-8）
	TxHeader.IDE = CAN_ID_STD;   // 标准帧格式
	TxHeader.RTR = CAN_RTR_DATA; // 数据帧（非远程帧）
	TxHeader.TransmitGlobalTime = DISABLE; // 禁用全局时间戳
	

	FreeTxMailBoxNum = HAL_CAN_GetTxMailboxesFreeLevel(hcan);
    while(0 == FreeTxMailBoxNum) // 等待空闲邮箱，解决邮箱满溢问题
    {
        // 循环查询空闲邮箱数量，直到有空闲邮箱
        FreeTxMailBoxNum = HAL_CAN_GetTxMailboxesFreeLevel(hcan);
//				HAL_CAN_AbortTxRequest(hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);//邮箱满后手动清除邮箱，仅调试使用
//				printf("No FreeTxMail \n\r");
    }
 
   // 判断是否发送成功
   if (HAL_CAN_AddTxMessage(hcan, &TxHeader, aData, &TxMailBox) != HAL_OK)
   {
    /* Transmission request Error */
   
       Error_Handler(); // 发送失败，执行错误处理
   }
   return 1;
}
