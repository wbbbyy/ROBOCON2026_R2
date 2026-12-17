#include "Stair_Task.h"
#include "Chassis_Task.h"
#include "Grid_Task.h"
#include "main.h"
#include "Stair_Fun.h"
#include "ROS_con.h"
#include "STM32_con.h"
#include "angle_pid.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
/***************************************************************/
/*
光电阀门 PA1 光电1  PB11 光电2/4  PE11 光电3
PF8 总任务灯  PF9 移动指示灯
*/
extern osThreadId myTask03Handle;
extern osThreadId defaultTaskHandle;
extern motor_inf_Str motor_inf[2][8];
extern motor_cur_Str motor_cur[2][8];
extern PID_Str motor_pid[4];

// 光电门全局状态变量
uint8_t GD_STATE_PA1 = 0;   // 前光电1状态 (0:未触发, 1:触发)
uint8_t GD_STATE_PB11 =0;  	// 后光电2状态 (0:未触发, 1:触发)
uint8_t GD_STATE_PE11 =0;  	// 前光电3状态 (0:未触发, 1:触发)
uint8_t GD_STATE_PE9 = 0;   // 后光电4状态 (0:未触发, 1:触发)

// 更新所有光电门状态
void GD_Update_All(void)
{
		//值为1表示触发，为0表示未触发状态
    GD_STATE_PA1  = GD_CHECK_PA1();
    GD_STATE_PB11 = GD_CHECK_PB11();
    GD_STATE_PE9  = GD_CHECK_PE9();
    GD_STATE_PE11 = GD_CHECK_PE11();
//		printf("GD_STATE_PA1=%d GD_STATE_PB11=%d GD_STATE_PE9=%d GD_STATE_PE11=%d\n\r",GD_STATE_PA1,GD_STATE_PB11,GD_STATE_PE9,GD_STATE_PE11);
}

//状态机（使用 uint8_t + #define 避免匿名enum与相邻float的内存混淆）
#define STAIR_IDLE          0
#define STAIR_UP_ADJ_YAW    1   // 上楼梯前偏航角校准
#define STAIR_UP_RUN        2   // 上楼梯统一运行态
#define STAIR_DOWN_ADJ_YAW  3   // 偏航角校准(下)
#define STAIR_DOWN_FRONT_RUN 4  // 正面下楼梯统一运行态
#define STAIR_DOWN_BACK_RUN  5  // 背面下楼梯统一运行态

static uint8_t stair_state = STAIR_IDLE;
static int8_t  target_z   = 0;
static float   target_yaw = 0.0f;
int vm=0;//移动标志位，1-动，0-停

// 非阻塞延时
static uint32_t delay_tick = 0;
static uint32_t h400_suck_delay_tick = 0;  // 高400吸取完成后延时时间戳
static uint8_t h400_suck_delay_flag = 0;   // 高400吸取延时标志位：1=正在延时
static uint8_t grid_trigger_mode = 0;  // 1=九宫格触发, 0=ROS触发
#define DELAY_1S_TICK   1000
// Reached defined in Stair_Task.h

// 动作阶段标记
static uint8_t step_flag = 0;
		
// 查找最近的偏航角目标值
#define PI 3.14f
float Find_Closest_Yaw_Target(float current_yaw)
{
    float targets[4] = {0.0f, PI/2, PI, PI*3/2};
    float min_diff = 0.0f;
    float closest_target = targets[0];

    // 计算第一个目标的最短角度差
    float diff = current_yaw - targets[0];
    diff = fmodf(diff, 2 * PI);
    if(diff > PI) diff -= 2 * PI;
    if(diff < -PI) diff += 2 * PI;
    min_diff = fabsf(diff);

    for(int i = 1; i < 4; i++)
    {
        diff = current_yaw - targets[i];
        diff = fmodf(diff, 2 * PI);
        if(diff > PI) diff -= 2 * PI;
        if(diff < -PI) diff += 2 * PI;
        float abs_diff = fabsf(diff);

        if(abs_diff < min_diff)
        {
            min_diff = abs_diff;
            closest_target = targets[i];
        }
    }
    return closest_target;
}

// 升降机构到位判断
uint8_t Lift_Is_Pos_Reached(void)
{
    // 前后腿全部放下
    if(step_flag == 0 || step_flag == 7)
    {
//			printf("stair_err:[0]=%.1f [1]=%.1f [2]=%.1f [3]=%.1f \n\r"
//				,StairPID.AnglePID_Height[0].Err
//				,StairPID.AnglePID_Height[1].Err
//				,StairPID.AnglePID_Height[2].Err
//				,StairPID.AnglePID_Height[3].Err);
			
        return (
            fabsf(StairPID.AnglePID_Height[0].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[1].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[2].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[3].Err) < Reached );
    }
		// 前后腿全部收起
    if(step_flag == 2 || step_flag == 9)
    {
//        return (
//            fabsf(StairPID.AnglePID_Height[4].Mea) > 2000 &&
//            fabsf(StairPID.AnglePID_Height[5].Mea) < -2000 &&
//            fabsf(StairPID.AnglePID_Height[6].Mea) > 2000 &&
//            fabsf(StairPID.AnglePID_Height[7].Mea) < -2000 );
        return (
            fabsf(StairPID.AnglePID_Height[4].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[5].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[6].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[7].Err) < Reached );
    }
    // 前腿收起，后腿放
    if(step_flag == 1 )
    {
//			printf("stair_height_err:[4]=%.1f [5]=%.1f [2]=%.1f [3]=%.1f \n\r"
//				,StairPID.AnglePID_Height[4].Err
//				,StairPID.AnglePID_Height[5].Err
//				,StairPID.AnglePID_Height[2].Err
//				,StairPID.AnglePID_Height[3].Err);
			
        return (
            fabsf(StairPID.AnglePID_Height[4].Err) < Reached &&		//前腿收
            fabsf(StairPID.AnglePID_Height[5].Err) < Reached &&		//前腿收
            fabsf(StairPID.AnglePID_Height[2].Err) < Reached &&  //后腿放
            fabsf(StairPID.AnglePID_Height[3].Err) < Reached );	 //后腿放
    }
		 // 前腿放下，后腿收
    if(step_flag == 5)
    {
        return (
            fabsf(StairPID.AnglePID_Height[0].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[1].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[6].Err) < Reached &&
            fabsf(StairPID.AnglePID_Height[7].Err) < Reached);
    }
    return 0;
}

//判断任务状态
void Stair_Task_Contrl(void)
{
    int8_t stair_cmd = 0;


    if (tf_transform.TransformVal[2] == 1 || tf_transform.TransformVal[2] == -1 || tf_transform.TransformVal[2] == -2)
    {
        stair_cmd = (int8_t)tf_transform.TransformVal[2];
        grid_trigger_mode = 0;  // ROS触发
    }
    else if (grid_stair_trigger != 0)
    {
        stair_cmd = grid_stair_trigger;
        grid_trigger_mode = 1;  // 九宫格触发
    }

    if (stair_cmd != 0 && stair_state == STAIR_IDLE)
    {
        target_z = stair_cmd;
        vm = 0;
        step_flag = 0;
        delay_tick = 0;

        if(target_z == 1) // 上楼梯，先校准偏航角
        {
            osThreadSuspend(defaultTaskHandle);
            target_yaw = Find_Closest_Yaw_Target(tf_transform.TransformVal[8]);
            stair_state = STAIR_UP_ADJ_YAW;
        }
        else if(target_z == -1 || target_z == -2) // 正下/背下，先统一调偏航
        {
            osThreadSuspend(defaultTaskHandle);
            target_yaw = Find_Closest_Yaw_Target(tf_transform.TransformVal[8]);
            stair_state = STAIR_DOWN_ADJ_YAW;
        }
    }

		else if( H400_KFS == 1 && stair_state == STAIR_IDLE)//吸取高400KFS需要抬起车身
		{
			target_z = 4;
		}
		
    else if( (grid_place_lift_flag == 1 || grid_place_lift_flag == 3) && stair_state == STAIR_IDLE)//放九宫格第二层需要抬腿
    {
	    printf("[StairCtrl] Block C ENTERED: lift=%d -> target_z=5\n\r", grid_place_lift_flag);
        target_z = 5;
    }
}

#define Speed_down 600
//抬升核心逻辑控制
void Stair_Contrl (void)
{
    // ========== 上楼梯 统一状态 STAIR_UP_RUN ==========
    if(target_z == 1)
    {
        switch (stair_state)
        {
            case STAIR_UP_ADJ_YAW:
            {
//								printf ("111");
                Front_up();
                Back_up();
                zhilun_up();
                Mocalun_Speed(0);
							
                float Yaw_output = Angle_PID_Calc(&yaw_pid, target_yaw, tf_transform.TransformVal[8], 1);
                float Yaw_error = fabsf(target_yaw - tf_transform.TransformVal[8]);
                if(Yaw_error > 3.14f) Yaw_error = fabsf(Yaw_error - 2*3.14f);

                if(Yaw_error < 0.01745f*2)//容差2°
                {
                    chassis_control_ROS(0, 0, 0);
                    stair_state = STAIR_UP_RUN;
                    step_flag = 0;
                    vm = 0;
                }
                else
                {
                    chassis_control_ROS(0, 0, Yaw_output);
                }
                break;
            }

            case STAIR_UP_RUN:
//								                printf("[STAIR] UP_RUN step=%d vm=%d\r\n", step_flag, vm);
                switch(step_flag)
                {
                    case 0: // 阶段0：前后腿同时放下
//												printf ("step0");
                        Front_down();
                        Back_down();
												zhilun_up();
                        chassis_control(0,0,0);
                        if(vm == 0)
                        {
														Mocalun_Speed(0);
                            if(Lift_Is_Pos_Reached())
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                            }
                        }
                        else if(vm == 1)
                        {
                            Mocalun_Speed(grid_trigger_mode ? 4000 : 8000);  //等于1即九宫格触发，用4000
                            // 前光电1触发
                            if(GD_STATE_PA1 == 1)
                            {
                                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_9, GPIO_PIN_SET);
                                vm = 0;
                                step_flag = 1;
                            }
                        }
                        break;

                    case 1: // 阶段1：前光电触发，收起前腿，后腿放下
//												printf ("step1");
                        Back_down();
												zhilun_up();
										
												//前腿
												if(GD_STATE_PE11 == 1)//前光电4触发后放下前腿
												{
                        Front_Zero();	//触地前进											
												}else
												{
													Front_up(); //收起后先用后腿上去
												}
												
                        if(vm == 0)
                        {
													Mocalun_Speed(0);	
													chassis_control(0,0,0);
                            if(Lift_Is_Pos_Reached())//前腿收后腿放
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                            }
                        }
                        else if(vm == 1)
                        {
														chassis_control_ROS(0.0,0,0);//底盘不跟着前进
                            Mocalun_Speed(grid_trigger_mode ? 4000 : 6000);
													
                            // 后光电2触发
                            if(GD_STATE_PB11 == 1)
                            {
                                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_9, GPIO_PIN_SET);
                                vm = 0;
                                step_flag = 2;
                            }
                        }
                        break;

                    case 2: // 阶段2：后光电触发，收起后腿前腿，任务结束
                        Front_up();
                        Back_up();
												zhilun_up();
												Mocalun_Speed(0);
                        chassis_control(0,0,0);
                        if(Lift_Is_Pos_Reached())
                        {
                            HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
                            osThreadResume(defaultTaskHandle);
                            stair_state = STAIR_IDLE;
                            target_z = 0;
                            grid_stair_trigger = 0;
                            tf_transform.TransformVal[2]=0;
                            vm = 0;
                            step_flag = 0;
                        }
                        break;
                }
                break;
            default:
                stair_state = STAIR_IDLE;
                break;
        }
    }

    // ========== 偏航角校准（背下/正下 共用状态） ==========
    else if(target_z == -1 || target_z == -2)
    {
        switch (stair_state)
        {
            case STAIR_DOWN_ADJ_YAW:
						{
                Front_up();
                Back_up();
                zhilun_up();
								Mocalun_Speed(0);
                float Yaw_output = Angle_PID_Calc(&yaw_pid, target_yaw, tf_transform.TransformVal[8], 1);
                float Yaw_error = fabsf(target_yaw - tf_transform.TransformVal[8]);
                if(Yaw_error > 3.14f) Yaw_error = fabsf(Yaw_error - 2*3.14f);
                
                if(Yaw_error < 0.05236f)//容差3°
                {
                    chassis_control_ROS(0, 0, 0);
                    // 校准完成，进入对应下楼梯运行态
                    if(target_z == -2)
                        stair_state = STAIR_DOWN_FRONT_RUN;
                    else if(target_z == -1)
                        stair_state = STAIR_DOWN_BACK_RUN;
                    step_flag = 3;
                }
                else
                {
									// 通过chassis_control_ROS传递角速度，vx=0, vy=0, vw=yaw_output
                    chassis_control_ROS(0, 0, Yaw_output);
                }
                break;
							}
            // ========== 正面下楼梯 z=-2 统一运行态 ==========
            case STAIR_DOWN_FRONT_RUN:
                switch(step_flag)
                {
                    case 3: // 阶段3：底盘前进到前光电3触发
//											printf("step3");
											  Front_up();
												Back_up();
												zhilun_up();
												Mocalun_Speed(0);
                        chassis_control_ROS(0.2,0,0);										
                        if(GD_STATE_PE11 == 0)  // 前光电3未触发状态跳转
                        {
														chassis_control(0,0,0);
                            step_flag = 5;
                            vm = 0;
                        }
                        break;

                    case 5: // 阶段5：放下前腿，后腿放至触地
//												printf("step5");
                        Front_down();
                        zhilun_down();
										
                        Back_Zero();
										       
                        if(vm == 0)
                        {
														chassis_control(0,0,0);
														Mocalun_Speed(0);
                            if(Lift_Is_Pos_Reached())//前腿下降到位
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                            }
                        }
                        else if(vm == 1)
                        {
															chassis_control(0.0,0,0);
                            Mocalun_Speed(4000);
												if(GD_STATE_PE9 == 0)  // 后光电4未触发
												{
													chassis_control(0,0,0);
													Mocalun_Speed(0);
													delay_tick = HAL_GetTick();
													vm = 2;
												}
                        }
                        else if(vm == 2) // 后光电4未触发后延时0.2s
                        {
                            chassis_control(0,0,0);
                            Mocalun_Speed(4000);
                            if(HAL_GetTick() - delay_tick >= 200)
                            {
                                step_flag = 7;
                                vm = 0;
                            }
                        }
                        break;

                    case 7: // 阶段7：放下后腿和前腿
//												printf("step7");
                        Front_down();
												zhilun_down();										
                        Back_down();
                        chassis_control(0,0,0);
                        Mocalun_Speed(0);
                        if(vm == 0)
                        {
                            if(Lift_Is_Pos_Reached())
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                                delay_tick = HAL_GetTick();
                                step_flag = 8;
                            }
                        }
                        break;

                    case 8: // 阶段8：摩擦轮前进1s 非阻塞延时
                        Front_down();
                        Back_down();
												zhilun_up();
                        Mocalun_Speed(4000);
												chassis_control(0,0,0);
                        if( (HAL_GetTick() - delay_tick) >= DELAY_1S_TICK )
                        {
                            Mocalun_Speed(0);
                            step_flag = 9;
                        }
                        break;

                    case 9: // 阶段9：同时收起前后腿+支轮，任务结束
                        Front_up();
                        Back_up();
                        zhilun_up();
                        chassis_control(0,0,0);
                        Mocalun_Speed(0);
                        if(Lift_Is_Pos_Reached())
                        {
                            HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
                            osThreadResume(defaultTaskHandle);
                            stair_state = STAIR_IDLE;
                            target_z = 0;
                            grid_stair_trigger = 0;
                            tf_transform.TransformVal[2]=0;
                            vm = 0;
                            step_flag = 0;
                        }
                        break;
                }
                break;

            // ========== 背面下楼梯 z=-1 统一运行态 ==========
            case STAIR_DOWN_BACK_RUN:
                switch(step_flag)
                {
                    case 3: // 阶段3：底盘后退到光电4触发
											  Front_up();
												Back_up();
												zhilun_up();
												Mocalun_Speed(0);
                        chassis_control_ROS(grid_trigger_mode ? -0.2 : -0.5, 0, 0);
                        if(GD_STATE_PE9 == 0)  // 后光电4未触发
                        {
                            chassis_control(0,0,0);
                            step_flag = 1;
                            vm = 0;
                        }
                        break;

                    case 1: // 阶段1：放下后腿，前腿触底
                        Back_down();
												Front_Zero();
												zhilun_up();
                        
                        if(vm == 0)
                        {
														Mocalun_Speed(0);
														chassis_control(0,0,0);
                            if(Lift_Is_Pos_Reached())
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                            }
                        }
                        else if(vm == 1)
                        {
                          Mocalun_Speed(-4000);
													chassis_control(0.0,0,0);
													if(GD_STATE_PA1 == 0)  // 前光电1未触发
													{
														vm = 0;
                            step_flag = 7;
													}
                        }
                        break;

                    case 7: // 阶段7：放下前腿和后腿
											  Back_down();
												zhilun_up();
                        Front_down();
                        chassis_control(0,0,0);
                        Mocalun_Speed(0);
                        if(vm == 0)
                        {
                            if(Lift_Is_Pos_Reached())
                            {
                                HAL_GPIO_WritePin(GPIOF,GPIO_PIN_9,GPIO_PIN_RESET);
                                vm = 1;
                                delay_tick = HAL_GetTick();
                                step_flag = 8;
                            }
                        }
                        break;

                    case 8: // 阶段8：摩擦轮前后退1s 非阻塞延时
												Back_down();
												zhilun_up();
                        Front_down();
                        chassis_control(0,0,0);
                        Mocalun_Speed(-4000);
                        if( (HAL_GetTick() - delay_tick) >= DELAY_1S_TICK )
                        {
                            chassis_control(0,0,0);
                            Mocalun_Speed(0);
                            step_flag = 9;
                        }
                        break;

                    case 9: // 阶段9：全腿+支轮收起，任务结束
                        Front_up();
                        Back_up();
                        zhilun_up();
                        chassis_control(0,0,0);
                        Mocalun_Speed(0);
                        if(Lift_Is_Pos_Reached())
                        {
                            HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
                            osThreadResume(defaultTaskHandle);
                            stair_state = STAIR_IDLE;
                            target_z = 0;
                            grid_stair_trigger = 0;
                            tf_transform.TransformVal[2]=0;
                            vm = 0;
                            step_flag = 0;
                        }
                        break;
                }
                break;

            default:
                stair_state = STAIR_IDLE;
                break;
        }
    }
		
		//=============吸取高400时借用支撑腿========
		else if(target_z == 4)
		{
			// 收到反馈后延时2秒再回空闲
			if(h400_suck_delay_flag == 1)
			{
				// 延时期间车身保持静止
				Front_down();
				Back_down();
				zhilun_up();
				Mocalun_Speed(0);
				if(HAL_GetTick() - h400_suck_delay_tick > 2000)
				{
					h400_suck_delay_flag = 0;
					stair_state = STAIR_IDLE;
					target_z = 0;								//清零标志位
					printf("H400 suck 2s delay done, back to IDLE\n\r");
				}
			}
			else
			{
				//放下腿吸高400
				Front_down();
				Back_down();
				zhilun_up();
				Mocalun_Speed(0);
				if( fabsf(StairPID.AnglePID_Height[0].Err) < Reached &&
					fabsf(StairPID.AnglePID_Height[1].Err) < Reached &&
					fabsf(StairPID.AnglePID_Height[2].Err) < Reached &&
					fabsf(StairPID.AnglePID_Height[3].Err) < Reached)
				{
					H400_KFS=0;//已抬起，可以开始吸取
					if (uart4_rx_data.f4 == 1.0f)
					{
						printf("suck over, wait 2s \n\r");
						h400_suck_delay_tick = HAL_GetTick();
						h400_suck_delay_flag = 1;
					}
				}
			}
		}
			
//放九宫格KFS时需要放下前后腿
			else if(target_z == 5)
			{
				printf("grid_place_lift_flag=%d\n\r",grid_place_lift_flag);
				if(grid_place_lift_flag == 1)
				{
					Front_down();
					Back_down();
					zhilun_up();
					Mocalun_Speed(0);
					if( fabsf(StairPID.AnglePID_Height[0].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[1].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[2].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[3].Err) < Reached)
					{
						grid_place_lift_flag = 2;
						printf("Grid place: legs down, ready to place\n\r");
					}
				}
				else if(grid_place_lift_flag == 2)
				{
					Front_down();
					Back_down();
					zhilun_up();
					Mocalun_Speed(0);
				}
				else if(grid_place_lift_flag == 3)
				{
					Front_up();
					Back_up();
					zhilun_up();
					Mocalun_Speed(0);
					if( fabsf(StairPID.AnglePID_Height[4].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[5].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[6].Err) < Reached &&
						fabsf(StairPID.AnglePID_Height[7].Err) < Reached)
					{
						grid_place_lift_flag = 0;
						target_z = 0;               //清零标志位
						stair_state = STAIR_IDLE;
						printf("Grid place: legs up, done\n\r");
					}
				}
			}

    else//无指令 target_z=0
    {
        Front_up();
        Back_up();
        zhilun_up();
        Mocalun_Speed(0);
    }
}

/*-------------------  光电阈值阀门控制函数 	END  ------------------------*/

