#include "Chassis_Fun.h"
#include "ROS_con.h"

extern motor_inf_Str motor_inf[2][8];
extern motor_cur_Str motor_cur[2][8];
/*********************************      全向轮 START        *********************************************/
float speed_chassis;
Chassis_Control Chassis_Wheel;
PID_Str Chassis_3508_Speed1, Chassis_3508_Speed2, Chassis_3508_Speed3, Chassis_3508_Speed4;
PID_Str angle_yaw;

#define FILTER_WINDOW 5// 滑动平均滤波参数
static float vx_buf[FILTER_WINDOW] = {0};  // X方向速度缓冲区
static float vy_buf[FILTER_WINDOW] = {0};  // Y方向速度缓冲区
static float wz_buf[FILTER_WINDOW] = {0};  // 旋转速度缓冲区
static uint8_t filter_idx = 0;             // 缓冲区索引

#define DEADBAND 0.05f                // 遥控器死区

// 调试开关：0=关闭所有打印（默认），1=开启必要调试打印
#define CHASSIS_DEBUG 0

PID_Str motor_pid[4] = {0}; // 四个3508电机的速度环PID

// 限幅函数
#ifndef limit
float limit(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}
#endif

// 归一化函数,归一后范围为-1~1
float normalize_raw_cmd(float raw_cmd, float offset, float max_raw_range) {
    float centered = raw_cmd - offset;
    float normalized = centered / max_raw_range;
    // 死区处理
    if (ABS(normalized) < DEADBAND) return 0.0f;
    return limit(normalized, -1.0f, 1.0f);
}

// 电机PID初始化
void chassis_motor_pid_init(void) 
{
		PID_Init(5.0, 0.3f, 0, 1, -5000, 5000, &motor_pid[0]); // BL左后
    PID_Init(5.0, 0.3f, 0, 1, -5000, 5000, &motor_pid[1]); // FL左前
    PID_Init(5.0, 0.3f, 0, 1, -5000, 5000, &motor_pid[2]); // FR右前
    PID_Init(5.0, 0.3f, 0, 1, -5000, 5000, &motor_pid[3]); // BR右后
	
}

// 滑动平均滤波函数
float sliding_filter(float new_val, float *buf, uint8_t idx) {
    buf[idx] = new_val;  // 存入新值
    float sum = 0;
    for(uint8_t i=0; i<FILTER_WINDOW; i++){
        sum += buf[i];   // 累加窗口内所有值
    }
    return sum / FILTER_WINDOW;  // 返回平均值
}

//将输出速度转换为m/s
#define  MPS 1000*1.75 //转换系数
void Transform_MPS(float Speed[4])
{
	for(int i=0;i<4;i++)
	{
		Speed[i]=Speed[i]*MPS;
	}
}
/************************ 全向轮运动学系数 ************************
轮序对应：
wheel[0] → CAN1 ID1 左前电机 M1
wheel[1] → CAN1 ID2 右前电机 M2
wheel[2] → CAN1 ID3 右后电机 M3
wheel[3] → CAN1 ID4 左后电机 M4
公式：wheel = X系数*vx + Y系数*vy + W系数*vw
******************************************************************/
#define M1_X_DIR   ( 1.0f)
#define M1_Y_DIR   (-1.0f)
#define M1_W_DIR   ( 1.0f)

#define M2_X_DIR   ( 1.0f)
#define M2_Y_DIR   ( 1.0f)
#define M2_W_DIR   ( 1.0f)

#define M3_X_DIR   (-1.0f)
#define M3_Y_DIR   ( 1.0f)
#define M3_W_DIR   ( 1.0f)

#define M4_X_DIR   (-1.0f)
#define M4_Y_DIR   (-1.0f)
#define M4_W_DIR   ( 1.0f)

#define MAX_WHEEL_RPM (8000)

/************************ 运动学解算函数 ************************
* @brief  四轮全向轮速度解算 (适配现有M3508+CAN轮序与系数)
* @note   先做死区滤波 → 解算轮速 → 轮速限幅保护
					输入参数m/s rad/s
******************************************************************/
void OmniWheel_Kinematics(float vx, float vy, float vw, float speed[4])
{

    //速度死区处理
    if(fabs(vx) < 0.01)  vx = 0.0f;
    if(fabs(vy) < 0.01)  vy = 0.0f;
    if(fabs(vw) < 0.02)   vw = 0.0f;

    // 全向轮速度解算
    speed[0] = vx * M1_X_DIR + vy * M1_Y_DIR + vw * M1_W_DIR;
    speed[1] = vx * M2_X_DIR + vy * M2_Y_DIR + vw * M2_W_DIR;
    speed[2] = vx * M3_X_DIR + vy * M3_Y_DIR + vw * M3_W_DIR;
    speed[3] = vx * M4_X_DIR + vy * M4_Y_DIR + vw * M4_W_DIR;
//		printf("exp_speed0=%f  ",speed[0]);
//		printf("exp_speed1=%f  ",speed[1]);
//		printf("exp_speed2=%f  ",speed[2]);
//		printf("exp_speed3=%f\n\r",speed[3]);

    //轮速限幅：限制在 M3508 最大转速范围内
    for(uint8_t i = 0; i < 4; i++)
    {
        if(speed[i] >  MAX_WHEEL_RPM)
            speed[i] = MAX_WHEEL_RPM;
        else if(speed[i] < -MAX_WHEEL_RPM)
            speed[i] = -MAX_WHEEL_RPM;
    }
}

/************************************* 底盘运动控制函数(核心) 开始 *************************************/
/*
void chassis_control(float speed_X, float speed_Y, float speed_W)和void chassis_control_ROS(float speed_X, float speed_Y, float speed_W)的区别

chassis_control：给底盘用的，加了速度限幅
chassis_control_ROS：给ROS控制用的，速度限幅为1，完美映射输入速度为m/s
*/

void chassis_control(float speed_X, float speed_Y, float speed_W)
{
	

    if (SBusRemote.Flag != 1) {
        int16_t stop_speed[4] = {0, 0, 0, 0};
        for (uint8_t i = 0; i < 4; i++) {
					PID_Control_Speed(&motor_pid[i], stop_speed[i], CAN_1, i);//目标速度为数组中的0
        }
        return;
    }
	
		if(speed_X==0&&speed_Y==0&&speed_W==0)
		{
				PID_Control_Speed(&motor_pid[0], 0, CAN_1, 0);
				PID_Control_Speed(&motor_pid[1], 0, CAN_1, 1);
				PID_Control_Speed(&motor_pid[2], 0, CAN_1, 2);
				PID_Control_Speed(&motor_pid[3], 0, CAN_1, 3);
		}


    //速度因子限幅，将转速限制在0-2.44，实现挡位调节
    float speed_scale = limit(Chassis_Wheel.speed_3508_K, 0.0f, 2.44f );

    // 原始指令归一化
    float vx_raw_center = 0.0f;    	//中心为0
    float vy_raw_center = 0.0;   		//中心为0
    float wz_raw_center = 0.0f;     // 中心为0
		float max_raw_range = 800.0f;	//最大有效范围，遥控器为（-800~+800）
		
		//归一化
		float vx_norm = normalize_raw_cmd(speed_X, vx_raw_center, max_raw_range);
    float vy_norm = normalize_raw_cmd(speed_Y, vy_raw_center, max_raw_range);
    float wz_norm = normalize_raw_cmd(speed_W, wz_raw_center, max_raw_range);
//	printf ("vx_norm=%f vy_norm=%f wz_norm=%f\n\r",vx_norm,vy_norm,wz_norm);
		
    //计算目标速度,乘上了油门速度speed_scale，符号处理
    float vx_target = -vx_norm  * speed_scale;//x+应该向前走，加负号后正确
    float vy_target =  vy_norm  * speed_scale;
    float wz_target = -wz_norm  * speed_scale;//w给负顺时针，加了负号后正确
//		printf ("vx_target=%f vy_target=%f wz_target=%f\n\r",vx_target,vy_target,wz_target);

    //滑动平均滤波处理，稳定XYW值
    float vx_filtered = sliding_filter(vx_target, vx_buf, filter_idx);
    float vy_filtered = sliding_filter(vy_target, vy_buf, filter_idx);
    float wz_filtered = sliding_filter(wz_target, wz_buf, filter_idx);
    filter_idx = (filter_idx + 1) % FILTER_WINDOW;  // 更新缓冲区索引
//	printf ("X:%f  Y:%f  Z:%f\r\n",vx_filtered,vy_filtered,wz_filtered);

    //计算目标轮速
			float target_speed[4];
			OmniWheel_Kinematics(vx_filtered, vy_filtered, wz_filtered, target_speed);//底盘方向
			Transform_MPS(target_speed);//转换为m/s

//		printf("exp_speed0=%d  ",(int)target_speed[0]);
//		printf("exp_speed1=%d  ",(int)target_speed[1]);
//		printf("exp_speed2=%d  ",(int)target_speed[2]);
//		printf("exp_speed3=%d\n\r",(int)target_speed[3]);
			
			//底盘通过CAN_1发送
			PID_Control_Speed_chassis(&motor_pid[0], target_speed[0], CAN_1, 0);// 右后
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[1], target_speed[1], CAN_1, 1);// 右前
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[2], target_speed[2], CAN_1, 2);// 左前
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[3], target_speed[3], CAN_1, 3);// 左后
//			printf(" \n\r");
		
}

/**
 * @brief  世界坐标系速度 → 车体坐标系速度 → 底盘执行
 * @param  speed_X: 世界坐标系X方向速度（向前+）
 * @param  speed_Y: 世界坐标系Y方向速度（向左+）
 * @param  speed_W: 角速度（逆时针+，世界/车体一致）
 */
void chassis_control_2(float speed_X, float speed_Y, float speed_W)
{
    float cur_yaw = tf_transform.TransformVal[8];

    // 坐标变换：全局速度 → 车体速度
    float cos_yaw = cosf(cur_yaw);
    float sin_yaw = sinf(cur_yaw);
    float vx_body =  speed_X * cos_yaw + speed_Y * sin_yaw;
    float vy_body = -speed_X * sin_yaw + speed_Y * cos_yaw;

    // 最终由底盘执行
    chassis_control_ROS(vx_body, vy_body, speed_W);
}


void chassis_control_ROS(float speed_X, float speed_Y, float speed_W) //输入参数x+向前，y+向左，w+逆时针
{	
	if(speed_X==0&&speed_Y==0&&speed_W==0)
	{
			PID_Control_Speed_chassis(&motor_pid[0], 0, CAN_1, 0);
			PID_Control_Speed_chassis(&motor_pid[1], 0, CAN_1, 1);
			PID_Control_Speed_chassis(&motor_pid[2], 0, CAN_1, 2);
			PID_Control_Speed_chassis(&motor_pid[3], 0, CAN_1, 3);
	}

			//滑动平均滤波处理，稳定XYW值，同时处理接收ROS数据时的符号问题
			float vx_filtered = -sliding_filter(speed_X, vx_buf, filter_idx);//speed_X为正时应向前走，原本是向后，所以这里加一个负号
			float vy_filtered = -sliding_filter(speed_Y, vy_buf, filter_idx);//speed_Y为正时应向左走，原本是向右，所以这里加一个负号
			float wz_filtered = -sliding_filter(speed_W, wz_buf, filter_idx)*3.2/10;//speed_W为正时应逆时针旋转，原本是顺时针
			filter_idx = (filter_idx + 1) % FILTER_WINDOW;  // 更新缓冲区索引
//		printf ("X:%f  Y:%f  Z:%f\r\n",vx_filtered,vy_filtered,wz_filtered);

			//计算目标轮速
			float target_speed[4];
			OmniWheel_Kinematics(vx_filtered, vy_filtered, wz_filtered, target_speed);//全向轮解析
			Transform_MPS(target_speed);//转换为m/s
			
//		printf("exp_speed0=%d  ",target_speed[0]);
//		printf("exp_speed1=%d  ",target_speed[1]);
//		printf("exp_speed2=%d  ",target_speed[2]);
//		printf("exp_speed3=%d\n\r",target_speed[3]);
			
			//底盘通过CAN_1发送
			PID_Control_Speed_chassis(&motor_pid[0], target_speed[0], CAN_1, 0);// 右后
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[1], target_speed[1], CAN_1, 1);// 右前
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[2], target_speed[2], CAN_1, 2);// 左前
//			printf(",");
			PID_Control_Speed_chassis(&motor_pid[3], target_speed[3], CAN_1, 3);// 左后
//			printf(" \n\r");
			
}
/************************************* 底盘运动控制函数(核心) 结束 *************************************/

/*********************************      全向轮 END        *********************************************/

