#include "Stair_Fun.h"
#include "SBUS_con.h"

/*********************************      上下楼梯  START           ***************************************/

//上下楼梯PID句柄
 StairPID_Typedef StairPID;

//支撑腿收缩长度
 static float Height_Z = 0.0f;
 static float circle =1.6;

//速度控制
#define stair_speed 4500  //抬升的速度

//==================== 卡死检测 ====================
#define STUCK_THRESHOLD   3000   // 2s内位移变化阈值（编码值）
#define STUCK_TIMEOUT_MS  1500   // 检测时间窗口（ms）

static float    stuck_last_pos[4]    = {0};  // 上次记录的位置（绝对角度）
static uint32_t stuck_last_tick[4]   = {0};  // 上次记录位置的时间戳
static float    stuck_target[4]      = {0};  // 卡死后的保持目标值
static uint8_t  stuck_flag[4]        = {0};  // 卡死标志：0=正常, 1=已卡死
static float    stuck_prev_target[4] = {999999.0f}; // 上次的目标角度（初始化为不可能的值，确保首次必触发重置）

/**
  * @brief  卡死检测 + 计算目标角度
  * @param  motor: 电机信息结构体指针
  * @param  motor_idx: 电机索引 (0=ID5, 1=ID6, 2=ID7, 3=ID8)
  * @param  target_angle: 原始目标角度
  * @retval 实际应使用的目标角度（卡死后返回当前位置值）
  */
float Motor_Stuck_Detect(motor_inf_Str *motor, uint8_t motor_idx, float target_angle)
{
    uint32_t now = HAL_GetTick();

    // 目标角度变化 → 切换了收/放腿，重置卡死状态
    if (ABS(target_angle - stuck_prev_target[motor_idx]) > 100.0f)
    {
        stuck_flag[motor_idx]      = 0;
        stuck_last_pos[motor_idx]  = motor->abs_angle;
        stuck_last_tick[motor_idx] = now;
        stuck_target[motor_idx]    = target_angle;
        stuck_prev_target[motor_idx] = target_angle;
    }

    // 首次调用初始化（tick为0说明从未初始化过）
    if (stuck_last_tick[motor_idx] == 0)
    {
        stuck_last_pos[motor_idx]  = motor->abs_angle;
        stuck_last_tick[motor_idx] = now;
        stuck_flag[motor_idx]      = 0;
        stuck_target[motor_idx]    = target_angle;
        stuck_prev_target[motor_idx] = target_angle;
    }

    // 未卡死：正常检测
    if (stuck_flag[motor_idx] == 0)
    {
        uint32_t elapsed = now - stuck_last_tick[motor_idx];

        if (elapsed >= 100)  // 每100ms检测一次
        {
            float pos_diff = motor->abs_angle - stuck_last_pos[motor_idx];

            if (fabsf(pos_diff) >= STUCK_THRESHOLD)
            {
                // 有正常移动，重置计时
                stuck_last_pos[motor_idx]  = motor->abs_angle;
                stuck_last_tick[motor_idx] = now;
            }
            else if (elapsed >= STUCK_TIMEOUT_MS)
            {
                // 2秒内移动量不足，判定卡死
                stuck_flag[motor_idx]   = 1;
                stuck_target[motor_idx] = motor->abs_angle;  // 锁定当前绝对角度
                printf("[STUCK] Motor%d locked at abs_angle %.1f\r\n",
                       motor_idx + 5, motor->abs_angle);
            }
        }
        return target_angle;  // 未卡死，返回原始目标
    }
    else
    {
        // 已卡死：返回锁定的目标值
        return stuck_target[motor_idx];
    }
}

/*————	STAIR 部分的初始化函数（在主函数中调用一次）————*/
//8个电机的PID初始化
void Stair_PID_Init(void)
{
	/*
	轮腿
	ID-----ID5  
	|        |     
	|				 |       
	|				 |
	-ID8--ID7-      
	
	摩擦轮
	ID2-----ID3   
	|        |     
	|				 |       
	|				 |
	-ID1--ID4-    
	
	*/
		//摩擦轮电机初始化
				PID_Init(2, 0.6f, 0,1 ,-8000, 8000,&StairPID.SpeedPID_Go[0]);//ID1速度
				PID_Init(2, 0.6f, 0,1 ,-8000, 8000,&StairPID.SpeedPID_Go[1]);//ID2速度
				PID_Init(2, 0.6f, 0,1 ,-8000, 8000,&StairPID.SpeedPID_Go[2]);//ID3速度
				PID_Init(2, 0.6f, 0,1 ,-8000, 8000,&StairPID.SpeedPID_Go[3]);//ID4速度
	
		//抬升电机初始化(抬升下放用前数组[0]~[3],收起抬升用数组[4]~[7])   位置环位置式PID，速度环增量使PID
		//放抬升
				PID_Init(0.08, 0.0, 0.0,1000,-stair_speed, stair_speed, &StairPID.AnglePID_Height[0]);//ID5角度 右前
				PID_Init(0.08, 0.0, 0.0,1000,-stair_speed, stair_speed, &StairPID.AnglePID_Height[1]);//ID6角度 左前
				PID_Init(0.08, 0.0, 0.0,1000,-3800, 3800, &StairPID.AnglePID_Height[2]);//ID7角度 右后 ,速度慢一点，前后腿一起撑起
				PID_Init(0.08, 0.0, 0.0,1000,-3800, 3800, &StairPID.AnglePID_Height[3]);//ID8角度 左后
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[0]);//ID5速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[1]);//ID6速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[2]);//ID7速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[3]);//ID8速度
		//收抬升,速度限幅给慢一点
				PID_Init(0.03, 0.1, 0.0,1000,-3000, 3000, &StairPID.AnglePID_Height[4]);//ID5角度
				PID_Init(0.03, 0.1, 0.0,1000,-3000, 3000, &StairPID.AnglePID_Height[5]);//ID6角度
				PID_Init(0.03, 0.1, 0.0,1000,-3000, 3000, &StairPID.AnglePID_Height[6]);//ID7角度
				PID_Init(0.03, 0.1, 0.0,1000,-3000, 3000, &StairPID.AnglePID_Height[7]);//ID8角度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[4]);//ID5速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[5]);//ID6速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[6]);//ID7速度
				PID_Init(4, 2.0f, 0, 100.0 ,-8000, 8000, &StairPID.SpeedPID_Height[7]);//ID8速度	
}


//抬升电机绝对角度上电清零  初始化cnt 计算伸缩长度
void stair_motor_init(void)
{
		motor_inf[CAN_2][4].abs_angle=0;
		motor_inf[CAN_2][5].abs_angle=0;
		motor_inf[CAN_2][6].abs_angle=0;
		motor_inf[CAN_2][7].abs_angle=0;
	
		motor_inf[CAN_2][4].cnt = 3;
		motor_inf[CAN_2][5].cnt = 3;
		motor_inf[CAN_2][6].cnt = 3;
		motor_inf[CAN_2][7].cnt = 3;
	
		Height_Z=circle*8191*19;
}
/*———————————  STAIR部分初始化 END  ———————————————*/


/*功能函数*/
/********前腿********/
void Front_up(void)    //收前腿
{
    float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][4], 0, -8192*5);
    PID_Control_Angle_Pro(&StairPID.AnglePID_Height[4],&StairPID.SpeedPID_Height[4],target,&motor_inf[CAN_2][4],CAN_2,4);
//		printf(",");
//		printf ("FL_tup=%.2f ",target);
    target = Motor_Stuck_Detect(&motor_inf[CAN_2][5], 1, 8192*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[5],&StairPID.SpeedPID_Height[5],target,&motor_inf[CAN_2][5],CAN_2,5);
//		printf ("Fr_tup=%.2f ",target);
}
void Front_down(void)  //放前腿
{
    float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][4], 0, Height_Z+8192*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[0],&StairPID.SpeedPID_Height[0],target,&motor_inf[CAN_2][4],CAN_2,4);
//		printf(",");
//		printf ("FL_td=%.2f ",target);
    target = Motor_Stuck_Detect(&motor_inf[CAN_2][5], 1, -Height_Z-8192*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[1],&StairPID.SpeedPID_Height[1],target,&motor_inf[CAN_2][5],CAN_2,5);
//		printf ("Fr_td=%.2f ",target);
}
void Front_Zero(void) //刚好触底
{
		float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][4], 0, 8191*5);
    PID_Control_Angle_Pro(&StairPID.AnglePID_Height[0],&StairPID.SpeedPID_Height[0],target,&motor_inf[CAN_2][4],CAN_2,4);
//		printf(",");
//		printf ("FL_tz=%.2f ",target);
    target = Motor_Stuck_Detect(&motor_inf[CAN_2][5], 1, -8191*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[1],&StairPID.SpeedPID_Height[1],target,&motor_inf[CAN_2][5],CAN_2,5);
//		printf ("Fr_tz=%.2f ",target);
}

void Front_Zero_2(void) //刚好触底，上斜坡用
{
		float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][4], 0, 8191*18);
    PID_Control_Angle_Pro(&StairPID.AnglePID_Height[0],&StairPID.SpeedPID_Height[0],target,&motor_inf[CAN_2][4],CAN_2,4);
//		printf(",");
//		printf ("FL_tz=%.2f ",target);
    target = Motor_Stuck_Detect(&motor_inf[CAN_2][5], 1, -8191*18);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[1],&StairPID.SpeedPID_Height[1],target,&motor_inf[CAN_2][5],CAN_2,5);
//		printf ("Fr_tz=%.2f ",target);
}

/*********后腿************/
void Back_up(void)    //收后腿
{
    float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][6], 2, 8192*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[6],&StairPID.SpeedPID_Height[6],target,&motor_inf[CAN_2][6],CAN_2,6);
//		printf(",");

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][7], 3, -8192*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[7],&StairPID.SpeedPID_Height[7],target,&motor_inf[CAN_2][7],CAN_2,7);
}
void Back_down(void)  //放后腿
{
    float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][6], 2, -Height_Z);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[2],&StairPID.SpeedPID_Height[2],target,&motor_inf[CAN_2][6],CAN_2,6);
//		printf(",");

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][7], 3, Height_Z);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[3],&StairPID.SpeedPID_Height[3],target,&motor_inf[CAN_2][7],CAN_2,7);
}
void Back_Zero(void) //刚好触底
{
		float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][6], 2, -8191*5);
    PID_Control_Angle_Pro(&StairPID.AnglePID_Height[2],&StairPID.SpeedPID_Height[2],target,&motor_inf[CAN_2][6],CAN_2,6);
//		printf(",");

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][7], 3, 8191*5);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[3],&StairPID.SpeedPID_Height[3],target,&motor_inf[CAN_2][7],CAN_2,7);
}
void Back_Zero_2(void) //刚好触底
{
		float target;

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][6], 2, -8191*15);
    PID_Control_Angle_Pro(&StairPID.AnglePID_Height[2],&StairPID.SpeedPID_Height[2],target,&motor_inf[CAN_2][6],CAN_2,6);
//		printf(",");

    target = Motor_Stuck_Detect(&motor_inf[CAN_2][7], 3, 8191*15);
		PID_Control_Angle_Pro(&StairPID.AnglePID_Height[3],&StairPID.SpeedPID_Height[3],target,&motor_inf[CAN_2][7],CAN_2,7);
}

/********支轮********/
void zhilun_up(void)  //收支轮
{
//	HAL_GPIO_WritePin (GPIOE,GPIO_PIN_13,GPIO_PIN_RESET);
}
void zhilun_down(void)//放支轮
{
//	HAL_GPIO_WritePin (GPIOE,GPIO_PIN_13,GPIO_PIN_SET);
}

/********摩擦轮**********/
void Mocalun_Speed(int SPeed)    
{
		PID_Control_Speed(&StairPID.SpeedPID_Go[0], SPeed, CAN_2, 0);
    PID_Control_Speed(&StairPID.SpeedPID_Go[1], SPeed, CAN_2, 1);
	
    PID_Control_Speed(&StairPID.SpeedPID_Go[2], -SPeed, CAN_2, 2);
    PID_Control_Speed(&StairPID.SpeedPID_Go[3], -SPeed, CAN_2, 3);
}

//手动控制上下楼梯
 void Stair_Task_Contrl_Remote(void)
{
		//前腿
		if(SBusRemote.Channel[8]>1600)//放前腿
		{
//			printf("Front_up   ");
			Front_down();
		}			
		else													 //收前腿
		{
//			printf("Front_down   ");
			Front_up();
		}
		
//		printf(",");
		
		//后腿
		if(SBusRemote.Channel[9]>1600)//放后腿
		{
//			printf("Back_up   ");
			Back_down();
		}			
		else														//收后腿
		{
//			printf("Back_down   ");
			Back_up();			
		}

//		printf("\n\r");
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



/*********************************      上下楼梯  END           ***************************************/
