#include "Chassis_Task.h"
#include "main.h"
#include "angle_pid.h"
#include "ROS_con.h"
#include "Location_Fun.h"
#include "Grid_Task.h"
#include "Stair_Task.h"
#include "STM32_con.h"
#include "FreeRTOS.h"
#include "ir_remote.h"

uint8_t Location = 1; //1-武馆, 2-梅林, 3-九宫格(上斜坡), 4-九宫格(已上完)

void Global_Location(void)	//基于全局位置的底盘任务管理
{
//	printf("Location=%d",Location);
	switch(Location)
	{
		//武馆区域
		case 1:
		{
				wuguan_Task();
				break ;
		}


		//梅林区域
		case 2:
		{
				meilin_Task();
				break ;
		}


		//九宫格区域
		case 3:
		case 4:
		{
				Grid_Task();
				break ;
		}

		default :
			printf("NO Locations \n\r");
			chassis_control_ROS(0,0,0);
		break ;
	}
}



/*
----------------------------------------------- 武馆底盘控制任务 START ------------------------------------------------------------
输入传感器 ：光电阀门 PA2
						 雷达坐标 XYW
*/
chassis_state_e chassis_state = CHASSIS_NORMAL_MODE;  // 状态机

uint8_t TOTAL_RUN_COUNT = 3; // 总的夹取次数，按键2可设置1~3
uint8_t  run_count = 1;      // 当前执行次数

/**
 * @brief  使用按键设置的参数初始化任务变量
 *         在按键设置完成后、osKernelStart() 之前调用
 */
void Chassis_Task_Init(void)
{
    printf("[Task] Chassis init: Location=%d run_count=%d\r\n", Location, run_count);
}

// 夹取准备定点（到位后开始夹取）
#define x1 0.324f
#define y1 -0.283f
float PRE_X1 = x1,  PRE_Y1 = y1,  PRE_W1 = 4.7316f;
float PRE_X2 = 0.535,  PRE_Y2 = -0.285,  PRE_W2 = 4.7072f;
float PRE_X3 = 0.731,  PRE_Y3 = -0.281,  PRE_W3 = 4.7333f;

//float PRE_X1 = x1,  PRE_Y1 = y1,  PRE_W1 = 3.14f;
//float PRE_X2 = x1+0.2,  PRE_Y2 = y1,  PRE_W2 = 3.14f;
//float PRE_X3 = x1+0.4,  PRE_Y3 = y1,  PRE_W3 = 3.14f;

// 对接定点（5秒后去这里）
#define x_dock 0.62f
#define y_dock 0.8f
#define w_dock 1.5708f
float DOCK_X1 = x_dock,  DOCK_Y1 = y_dock,  DOCK_W1 = w_dock;
float DOCK_X2 = x_dock,  DOCK_Y2 = y_dock,  DOCK_W2 = w_dock;
float DOCK_X3 = x_dock,  DOCK_Y3 = y_dock,  DOCK_W3 = w_dock;


int M=0;									//发送给另一块板子的夹取标志位

static float target_yaw;	//平移夹取时的目标值
static float target_x;		//平移夹取时的目标值
float target_x_pos = 0.0f;//准备夹取点的x位置变量
uint32_t delay_tick;

float vx, vy, vw;					//全局速度变量


void wuguan_Task(void)
{
    uint8_t photo_sensor_ok = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET);

    switch (chassis_state)
    {
        // ==========================
        // 开始夹取
        // ==========================
        case CHASSIS_NORMAL_MODE:
        {

            vx = 0;
            vy = 0;
            vw = 0;

//					if(ir_button_value==13)	//夹取指令
					if(run_count<=TOTAL_RUN_COUNT) //还有未夹取的矛头
					{
						Green_LED_OFF;        //正在运行中
				  	// 从第1次开始,进行定点
            chassis_state = CHASSIS_GO_PRE_POINT;
					}
					else //夹取完成
					{
						chassis_state = CHASSIS_FINISH_ALL;
					}
            break;
        }

        // ==========================
        // 去夹取准备点
        // ==========================
        case CHASSIS_GO_PRE_POINT:
        {

//					printf("pre_point ");

            // 自动匹配当前次数的准备点，先走xw，最后走y
            if(run_count == 1)      Chassis_Localization_3(PRE_X1, PRE_Y1, PRE_W1);
            else if(run_count == 2) Chassis_Localization_3(PRE_X2, PRE_Y2, PRE_W2);
            else if(run_count == 3) Chassis_Localization_3(PRE_X3, PRE_Y3, PRE_W3);
					  vy = VY;
            vx = VX;
            vw = VW;

            // 夹取矛头位置判断
            bool arrived = false;
            if(run_count == 1)      arrived = Chassis_IsArrived_3(PRE_X1, PRE_Y1, PRE_W1);
            else if(run_count == 2) arrived = Chassis_IsArrived_3(PRE_X2, PRE_Y2, PRE_W2);
            else if(run_count == 3) arrived = Chassis_IsArrived_3(PRE_X3, PRE_Y3, PRE_W3);

            if(arrived)
            {
								M=1;
							Green_LED_ON;
								printf("Arrived !\n\r");
                target_yaw = 1.57f;
                if(run_count == 1)      target_x = PRE_X1;
                else if(run_count == 2) target_x = PRE_X2;
                else if(run_count == 3) target_x = PRE_X3;

                chassis_state = CHASSIS_WAIT_5S_MODE;
								delay_tick = HAL_GetTick();
            }
            break;
        }

        // ==========================
        // 平移夹取（前向PID控距）
        // ==========================
					#define GRIPPER_FORWARD_DIST  0.248f   // 平移夹取前向目标距离 (m)
        case CHASSIS_YAW_LOCK_MODE:
        {
            float current_front_dist = tf_transform.TransformVal[5];  // 前方距离传感器
            float current_x = tf_transform.TransformVal[6];           // 当前全局X
            float current_yaw = tf_transform.TransformVal[8];         // 当前偏航角

            // 前向PID控距（替代固定速度）
            vx = -PosX_PID_Calc(&x_pid, GRIPPER_FORWARD_DIST, current_front_dist, 1);

            // PID 控制X轴位置（不变）
            vy = -PosX_PID_Calc(&y_pid, target_x, current_x, 1);

            // PID 锁定航向角（不变）
            vw = Angle_PID_Calc(&yaw_pid, target_yaw, current_yaw, 1) * 0.5f;
            vw = fabsf(vw) < 0.02f ? 0.0f : vw;

            // 死区限制
            if (fabsf(vx) < 0.01f) vx = 0.0f;
            if (fabsf(vy) < 0.01f) vy = 0.0f;

            // 距离+角度到位判断
            if (fabsf(current_front_dist - GRIPPER_FORWARD_DIST) < 0.01f
                && fabsf(current_yaw - target_yaw) < 0.0174f * 1)  // 1cm && 1°
            {
                chassis_state = CHASSIS_WAIT_5S_MODE;
                delay_tick = HAL_GetTick();
            }
            break;
        }

        // ==========================
        // 等待5秒，夹取流程完成后去对接点
        // ==========================
        case CHASSIS_WAIT_5S_MODE:
        {
            vx = 0; vy = 0; vw = 0;
//						printf("x=%.4f , y=%.4f , w=%.3f \n\r",tf_transform.TransformVal[6],tf_transform.TransformVal[7],tf_transform.TransformVal[8]);
            if(HAL_GetTick() - delay_tick >= 4500)
            {
							Green_LED_OFF;
                chassis_state = CHASSIS_GO_DOCK_POINT;
								delay_tick = HAL_GetTick();
            }
            break;
        }
        // ==========================
        // 去对接点
        // ==========================
        case CHASSIS_GO_DOCK_POINT:
        {
//					printf("Dock ");
            if(run_count == 1)      Chassis_Localization(DOCK_X1, DOCK_Y1, DOCK_W1);
            else if(run_count == 2) Chassis_Localization(DOCK_X2, DOCK_Y2, DOCK_W2);
            else if(run_count == 3) Chassis_Localization(DOCK_X3, DOCK_Y3, DOCK_W3);
						vy = VY;
            vx = VX;
            vw = VW;

            bool dock_arrived = false;
            if(run_count == 1)      dock_arrived = Chassis_IsArrived_2(DOCK_X1, DOCK_Y1, DOCK_W1);//容差较大的定点判断
            else if(run_count == 2) dock_arrived = Chassis_IsArrived_2(DOCK_X2, DOCK_Y2, DOCK_W2);
            else if(run_count == 3) dock_arrived = Chassis_IsArrived_2(DOCK_X3, DOCK_Y3, DOCK_W3);

            if(dock_arrived)
            {
                chassis_state = CHASSIS_WAIT_10S_MODE;
                delay_tick = 0;
            }
            break;
        }

        // ==========================
        // 接收到13后 → 等5s → 自动进入下一步(夹取下一个矛头或等待梅林数据进入梅林)
        // ==========================
        case CHASSIS_WAIT_10S_MODE:
        {
            static uint8_t wait_2s_flag = 0;  // 0=等待13, 1=等待5s延时

            vx = 0; vy = 0; vw = 0;

            if(wait_2s_flag == 0)
            {
                Green_LED_ON;         //正在接收红外
                if(ir_button_value==13)  //放开夹爪后，等5s进入下一步
                {
                    Green_LED_OFF;        //停止接收
                    M = -1;               //等待完成，放开夹爪
                    delay_tick = HAL_GetTick();
                    wait_2s_flag = 1;
                    printf("Button 13 received, waiting 5s...\n\r");
                }
            }
            else
            {
                // 非阻塞等待5s，让R1走开
                if(HAL_GetTick() - delay_tick >= 5000)
                {
                    wait_2s_flag = 0;
                    if(run_count >= TOTAL_RUN_COUNT)
                    {
                        // 全部次数完成
                        chassis_state = CHASSIS_FINISH_ALL;
                        delay_tick = HAL_GetTick();
                    }
                    else
                    {
                        // 次数+1，执行下一轮
                        run_count++;
                        chassis_state = CHASSIS_GO_PRE_POINT;
                    }
                }
            }
            break;
        }

        // ==========================
        // 全部结束，进入梅林区域
        // ==========================
        case CHASSIS_FINISH_ALL:
        {
            vx = 0; vy = 0; vw = 0;
						delay_tick= 0;
						Location = 2;//进入梅林区域
            chassis_state = CHASSIS_NORMAL_MODE;
            break;
        }
    }

//		printf ("vx:%f  vy:%f  vw:%f  \n\r",vx,vy,vw);
		//统一传入参数 vx向前为+，vy向左为+，逆时针旋转vw为+,输入参数单位为国际单位
    chassis_control_ROS(vx, vy, vw);
}


/************************************武馆底盘控制任务 END*********************************************/



/*************************************梅林底盘控制任务 START******************************************/

/*--------- 梅林等待红外定点 ---------*/
#define MEILIN_WAIT_IR_X    0.0f
#define MEILIN_WAIT_IR_Y    0.0f
#define MEILIN_WAIT_IR_W    0.0f

meilin_state_e meilin_state = MEILIN_WAIT_IR_MODE;	// 全局状态变量（先等待红外指令）

float meilin_uart4_f4 = 0.0f;                 			// 梅林任务需要发送到uart4的f4值
uint32_t meilin_task_tick = 0;
uint8_t meilin_wait_feedback_flag = 0;
static uint8_t meilin_ir_step = 0;                  // MEILIN_WAIT_IR_MODE子步骤：0=定点移动, 1=等待红外

float vx_m = 0.0f, vy_m = 0.0f, vw_m = 0.0f; // 梅林-底盘速度
static float target_w_m;        // 梅林-锁定最近航向角
static float target_x_m;        // 梅林-前方距离目标值
static float j=0;
uint8_t H400_KFS=0;								//吸高400KFS时的标志位
uint8_t H=0;
void meilin_Task(void)
{
    float Current_yaw = tf_transform.TransformVal[8];					 // 当前偏航角
    float Current_front_dist_m = tf_transform.TransformVal[5]; // 梅林-前方障碍物距离
    switch (meilin_state)
    {
        // -------------------------- 等待红外指令（定点→接收IR→按键13→ROS控制）--------------------------
        case MEILIN_WAIT_IR_MODE:
        {
					
					meilin_state = MEILIN_ROS_CTRL_MODE;//进入ROS导航阶段
            // 阶段0：导航到等待红外定点,暂定对接点
            if(meilin_ir_step == 0)
            {
								Green_LED_OFF; 
                Chassis_Localization(x_dock, y_dock, w_dock);
                vx_m = VX;
                vy_m = VY;
                vw_m = VW;

                if(Chassis_IsArrived_2(x_dock, y_dock, w_dock))
                {
                    vx_m = 0; vy_m = 0; vw_m = 0;
                    meilin_ir_step = 1;
                    printf("Meilin wait-IR point reached, waiting IR key...\n\r");
                }
            }
            // 阶段1：等待红外按键，发送给ROS，按键13→进入ROS控制模式
            else
            {
//							printf("111");
                Green_LED_ON;         //正在接收红外
                vx_m = 0; vy_m = 0; vw_m = 0;

                int8_t ir_key = (int8_t)ir_button_value;
                if(ir_key != 0)
                {
										Green_LED_OFF;
                    Update_Array_And_Send(ir_key);  // 组装数组从串口6发送给ROS
//                    printf("Meilin IR: key=%d sent to ROS\n\r", ir_key);

									if(ir_key == 13)   //接收完成，进入梅林区域
                    {
												Green_LED_OFF;
                        meilin_ir_step = 0;
                        meilin_state = MEILIN_ROS_CTRL_MODE;
                        printf("IR key 13 -> enter MEILIN_ROS_CTRL_MODE\n\r");
                    }
                }
            }
            break;
        }

        // -------------------------- 正常ROS控制模式 --------------------------
        case MEILIN_ROS_CTRL_MODE:
        {
//					printf("ROS_MEILINI\n\r");
						ros_control_Calculate();
						vx_m = Chassis_Wheel.speed_X;
						vy_m = Chassis_Wheel.speed_Y;
						vw_m = Chassis_Wheel.speed_W;
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_8, GPIO_PIN_SET);

            // 死区限制 X/Y:0.01  W:0.00
            if (fabsf(vx_m) < 0.01f) vx_m = 0.0f;
            if (fabsf(vy_m) < 0.01f) vy_m = 0.0f;
            if (fabsf(vw_m) < 0.00f) vw_m = 0.0f;

						j = tf_transform.TransformVal[4]; // 触发标志位
            // 检测触发信号，切换模式
            if (j == 1.0f)
            {
                // 进入高吸低模式
                meilin_state = MEILIN_HIGH_SUCK_MODE;
                target_x_m = 0.45f;																	 //距离前方障碍物（KFS）0.45m
                target_w_m = Find_Closest_Yaw_Target(Current_yaw);   //计算最近目标偏航角
                printf("Enter HIGH SUCK mode, target_x_m=%.2fm, target_w_m=%.2frad\n", target_x_m, target_w_m);
            }
            else if (j == 3.0f || j == 4.0f)
            {
                // 进入低吸高模式
                meilin_state = MEILIN_LOW_SUCK_MODE;
                target_x_m = 0.15f;																		//距离前方障碍物15cm
                target_w_m = Find_Closest_Yaw_Target(Current_yaw);		//计算最近目标偏航角
                printf("Enter LOW SUCK mode, target_x_m=%.2fm, target_w_m=%.2frad\n", target_x_m, target_w_m);
            }
            break;
        }

        // -------------------------- 高吸低模式（j=1） --------------------------
        case MEILIN_HIGH_SUCK_MODE:
        {

            // 前向PID控距 目标0.15m
//					printf(" X:");
            vx_m = -PosX_PID_Calc(&x_pid, target_x_m, Current_front_dist_m, 1);
//					printf(" | w:");
            // 航向保持PID
            vw_m = Angle_PID_Calc(&yaw_pid, target_w_m, Current_yaw, 1);
            vw_m = fabsf(vw_m) < 0.01f ? 0.0f : vw_m;
//					printf("\n\r");
            vy_m = 0.0f; // Y向静止

            // 死区限制
            if (fabsf(vx_m) < 0.01f) vx_m = 0.0f;
            if (fabsf(vy_m) < 0.01f) vy_m = 0.0f;

            // 距离角度到位判断
            if (fabsf(Current_front_dist_m - target_x_m) < 0.015f && fabsf(Current_yaw - target_w_m) < 0.0174*1.5F)// 1.5cm && 1.5°
            {
                meilin_uart4_f4 = 1.0f;											//吸取标志位
                meilin_task_tick = HAL_GetTick();
                meilin_wait_feedback_flag = 1;
                meilin_state = MEILIN_WAIT_FEEDBACK_MODE;
                printf("HIGH SUCK target reached, send kfs=1\n");
            }
            break;
        }

        // -------------------------- 低吸高模式（j=3/4） --------------------------
        case MEILIN_LOW_SUCK_MODE:
        {
            // 前向PID控距 目标0.15m
//					printf(" X:");
            vx_m = -PosX_PID_Calc(&x_pid, target_x_m, Current_front_dist_m, 1);
//					printf(" | w:");
            // 航向保持PID
            vw_m = Angle_PID_Calc(&yaw_pid, target_w_m, Current_yaw, 1);
            vw_m = fabsf(vw_m) < 0.01f ? 0.0f : vw_m;
//					printf("\n\r");
            vy_m = 0.0f; // Y向静止

            // 死区限制
            if (fabsf(vx_m) < 0.01f) vx_m = 0.0f;
            if (fabsf(vy_m) < 0.01f) vy_m = 0.0f;


            // 距离角度到位判断
            if (fabsf(Current_front_dist_m - target_x_m) < 0.015f && fabsf(Current_yaw - target_w_m) < 0.0174*1.5)// 1.5cm && 1.5°
            {
							// 车身静止
							vx_m = 0;
							vy_m = 0;
							vw_m = 0;

//							printf("H400_KFS=%d",H400_KFS);
							if(j == 4.0f && H400_KFS==0 && H==0)
							{
								H400_KFS=1;//传给stair任务，开始上升
								H=1;
							}
							else if( H400_KFS==0 )//（到达高度）
							{
								H=0;
                meilin_uart4_f4 = 3.0f;		//发送低吸高指令
                meilin_task_tick = HAL_GetTick();
                meilin_wait_feedback_flag = 1;
                meilin_state = MEILIN_WAIT_FEEDBACK_MODE;
                printf("LOW SUCK target reached, send kfs=3\n");
							}
            }
            break;
        }

        // -------------------------- 等待吸取完成反馈 --------------------------
        case MEILIN_WAIT_FEEDBACK_MODE:
        {
            // 车身静止
						vx_m = 0;
						vy_m = 0;
						vw_m = 0;

            // 1s 非阻塞清零标志位
            if (HAL_GetTick() - meilin_task_tick > 1000)
            {
                meilin_uart4_f4 = 0.0f;
                meilin_wait_feedback_flag = 0;
            }

            // 接收吸取完成反馈，切回ROS模式
            if (uart4_rx_data.f4 == 1.0f)
            {
                meilin_state = MEILIN_ROS_CTRL_MODE;
            }
            break;
        }
    }

		//统一传入参数 vx向前为+，vy向左为+，逆时针旋转vw为+
		chassis_control_ROS(vx_m, vy_m, vw_m);
}





/*************************************梅林底盘控制任务 END********************************************/
