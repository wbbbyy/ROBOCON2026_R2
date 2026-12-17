/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Chassis_Fun.h"
#include "ROS_con.h"
#include "SBUS_con.h"
#include "STM32_con.h"
#include "Stair_Fun.h"
#include "Stair_Task.h"
#include "Chassis_Task.h"
#include "Grid_Task.h"
#include "ir_remote.h"
#include "OLED_Show.h"
#include "UART5_con.h"
#include "Grid_Task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
int8_t ir_button_value = 0;  // 红外按键值全局变量
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId myTask02Handle;
osThreadId myTask03Handle;
osThreadId myTask04Handle;
osMessageQId myQueue01Handle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);
void StartTask04(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of myQueue01 */
  osMessageQDef(myQueue01, 16, uint16_t);
  myQueue01Handle = osMessageCreate(osMessageQ(myQueue01), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 1536);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of myTask02 */
  osThreadDef(myTask02, StartTask02, osPriorityNormal, 0, 1536);
  myTask02Handle = osThreadCreate(osThread(myTask02), NULL);

  /* definition and creation of myTask03 */
  osThreadDef(myTask03, StartTask03, osPriorityNormal, 0, 512);
  myTask03Handle = osThreadCreate(osThread(myTask03), NULL);

  /* definition and creation of myTask04 */
  osThreadDef(myTask04, StartTask04, osPriorityNormal, 0, 512);
  myTask04Handle = osThreadCreate(osThread(myTask04), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
	
	/*底盘控制任务 CAN1 1234*/
//	tf_transform.TransformVal[1]=1;//ros_y=+1,向左1m/s
//	tf_transform.TransformVal[0]=1;//ros_x=+1,向前1m/s
//	tf_transform.TransformVal[3]=3.14;//ros_w=+1,逆时针3.14rad/s（每秒半圈）
//				chassis_control_ROS(-0.5, 0, 0.0);//线速度最小0.1m/s，角速度0.3rad/s
//				chassis_control(-1, 0, 0.0);
  /* Infinite loop */
  for(;;)
  {
		Task_LEDshow(1);
		
    if(SBusRemote.Channel[8]>1600)//自动控制
			{
			
				Global_Location();
//				chassis_control_ROS(0.10, 0, 0);
				
			}

		else if(SBusRemote.Channel[8]<400)//遥控器控制
			{
//				chassis_control_ROS(-1.0, 0, 0);
				Green_LED_OFF;
				remote_control_Calculate();//遥控器数据转换，w ——> -w ,y ——> -y，直接输出xyw方向上的坐标
				chassis_control_2(Chassis_Wheel.speed_X,Chassis_Wheel.speed_Y,Chassis_Wheel.speed_W);//底盘电机赋值
				
			}		
			
		SBus_Remote_Proc();  // 超时检测和超时Flag复位	

			
    osDelay(10);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
	/* 上下楼梯控制任务 CAN2 1234 5678 */
  /* Infinite loop */
  for(;;)
  {
		Task_LEDshow(2);
		
		GD_Update_All();  // 读取所有光电门状态
    if(SBusRemote.Channel[8]>1600)//自动控制
			{		
//				if(SBusRemote.Channel[9]>1600)//手动测试上下楼梯全流程
//				{
////					printf("222");
//					grid_stair_trigger = 1;
//				}
//				else
//				{
////					printf("000");
//					grid_stair_trigger = 0;
//				}
		
		Stair_Task_Contrl();
		Stair_Contrl ();
			}

		else if(SBusRemote.Channel[8]<400)//遥控器控制
			{
				Front_up();
				Back_up();
				//摩擦轮
				if(SBusRemote.Channel[7]>1600)	//前进
				{
					Mocalun_Speed(4000);
				}
				else if(SBusRemote.Channel[7]<400)//后退
				{
					Mocalun_Speed(-4000); 
				}
				else															//停止运动
				{
					Mocalun_Speed(0);
				}
			}
		
    osDelay(10);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
	
	/*发送数据任务*/

  /* Infinite loop */
  for(;;)
  {	
//			if(SBusRemote.Channel[4]>1600)
//			{
//				meilin_uart4_f4=2;
//			}
//		else if(SBusRemote.Channel[4]<300)
//			{
//				meilin_uart4_f4=-1;
//			}else
//			{
//				meilin_uart4_f4=0;
//			}
		
				Task_LEDshow(3);
				/*---------发送给另一块32的数据---------*/
				uart4_tx_data.f1=M;														//STM发送的第1个标志位M,夹取矛头标志位
				uart4_tx_data.f2=Location;										//全局位置
				uart4_tx_data.f3=1;	
				/*
				uart4_tx_data.f4: 发送非零值（tf_transform.TransformVal[4]（j） 或 grid_uart4_f4）
				武馆区域，j标志位始终为零 ---> 进入梅林区域，由ROS控制j标志位 +1或+3 --> 进入梅九宫格区域 j=+1
				*/
				if (meilin_uart4_f4 != 0)
				{
						uart4_tx_data.f4 = meilin_uart4_f4; 										//接收到ros吸取指令后的梅林吸取标志位，反馈置1后置零（+1 +3 +4）
				}
				else if (Location >= 3 && Location <= 4 && tf_transform.TransformVal[4] != 0)//只有在九宫格区域并且发送的j标志位非零时(九宫格区域不用ROS控制了)
				{
						uart4_tx_data.f4 = tf_transform.TransformVal[4];         //九宫格吸取，反馈置1后置零（+2）
				}
				else if (grid_uart4_f4 != 0)
				{
						uart4_tx_data.f4 = grid_uart4_f4;         								//九宫格放置和吸取，发送完一次后就置零
				}
				else
				{
          
						uart4_tx_data.f4 = 0;
				}		
				uart4_tx_data.f5=1;	
				UART4_Send_Data();//发送给另一块板子


				/*---------发送给ROS的数据---------*/
				//反馈标志位
				RosTxData.x = uart4_rx_data.f4;	//吸取KFS完成反馈1，放置完成反馈-1

				//红外数据来源：UART5接收F103发来的ir_key
				if (uart5_ir_key != 0) 																	// UART5收到有效按键值
				 {
					Green_LED_OFF;
				  ir_button_value = (int8_t)uart5_ir_key;  							// 更新全局变量
//					printf("key=%d\n\r",ir_button_value);
					uart5_ir_key = 0; 																			// 处理完毕，清零
				 }
				 else																										// 无有效按键值
				 {
					 ir_button_value = 0; 																// 置按键值为0
					 if (huart6.gState == HAL_UART_STATE_READY) 					// 进入梅林区域后发送红外数据后不会再抢占串口
						{
							Ros_Send_Data();																	// 发送反馈数据（梅林区域时的吸取反馈）
						}
				 }
//				 printf("KEY=%d",ir_button_value);
				 
    osDelay(10);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the myTask04 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void const * argument)
{
  /* USER CODE BEGIN StartTask04 */
		/* OLED显示任务：实时显示参数值和运行状态 */
		osDelay(100);  // 等待OLED上电完成

  /* Infinite loop */
  for(;;)
  {
			Task_LEDshow(4);
			OLED_Show_Params("Running");
	    osDelay(500);
  }
  /* USER CODE END StartTask04 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
