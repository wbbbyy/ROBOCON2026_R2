#include "angle_pid.h"
#include "ROS_con.h"

//最小角速度可以给到0.3rad/s=18°/s, 3.14rad/s=180°/s  定点时最大线速度0.5，不然容易飘
AnglePID_t yaw_pid = {
		.Kp = 0.030f,				//err<=10°,out<=0.3rad/s，err<=1°，out<=0.008rad/s
    .Ki = 0.05f,				//ki*imax=0.05*1=0.05rad/s
    .Kd = 0.06f,
    .out_max = 1.256f,   // 最大角速度 rad/s，大概每10秒一圈
    .out_min = -1.256f
};

//AnglePID_t x_pid = {
//    .Kp = 0.85f,
//    .Ki = 0.0035f,
//    .Kd = 0.45f,
//    .out_max = 1.0f,   // 最大线速度 1m/s
//    .out_min = -1.0f   // 最小线速度 -1m/s
//};
//// y_pid 参数和x_pid完全一致
//AnglePID_t y_pid = {
//    .Kp = 0.85f,
//    .Ki = 0.0035f,
//    .Kd = 0.45f,
//    .out_max = 1.0f,
//    .out_min = -1.0f
//};

AnglePID_t x_pid = {
    .Kp = 0.82f,    		// 核心：0.01m(1cm)误差 → 0.1m/s速度，kp_out=1.5*0.01=0.015
    .Ki = 0.0065f,      // 弱积分，消除静差，不建议太大，ki之前是0.01，
    .Kd = 0.45f,     	// 微分项，抑制过冲，防止抖振,kd_out=0.45*(-0.05 m/s)= -0.0025
    .out_max = 1.0f,  // 最大速度 1m/s
    .out_min = -1.0f  // 最小速度 -1m/s（如果是单向，改成0.01f）
};

AnglePID_t y_pid = {
    .Kp = 0.82f,    		// 核心：0.01m误差 → 0.1m/s速度
    .Ki = 0.0065f,     	// 弱积分，消除静差，不建议太大
    .Kd = 0.45f,     	// 微分项，抑制过冲，防止抖振
    .out_max = 1.0f,  // 最大速度 1m/s
    .out_min = -1.0f  // 最小速度 -1m/s（如果是单向，改成0.01f）
};

#define FILTER_CNT 10  // 固定10次平均
float moving_avg_filter(float in_val)
{
    static float buf[FILTER_CNT] = {0};
    static int index = 0;
    static int count = 0;
    float sum = 0;
    int i;

    // 存新值
    buf[index] = in_val;
    index = (index + 1) % FILTER_CNT;

    if(count < FILTER_CNT) count++;

    // 求平均
    for(i=0; i<count; i++){
        sum += buf[i];
    }
    return sum / count;
}

/*
偏航角锁定函数
输入：PID参数，目标航向角，当前偏航角，时间参数（输入是弧度制，但计算误差时是角度制）
输出：车身角速度
*/
float Angle_PID_Calc(AnglePID_t *pid, float target_yaw, float Cur_yaw, float dt)
{
//		printf("PID target=%.3f cur=%.3f", target_yaw*360/6.28, Cur_yaw);
    pid->err = target_yaw*360/6.28 - Cur_yaw*360/6.28;
//		printf("pid->err=%.3f ||", pid->err);
    // 角度环绕修正 -180~180
    if(pid->err > 180)  pid->err -= 360;
    if(pid->err < -180) pid->err += 360;
	//当输入偏航角（0~6.28）在0.01到0.09之间变化时，err在0.57到5.13之间变化，PID需要及时响应这个变化，并输出最少0.1rad/s的角速度
		pid->err = fabsf(pid->err) < 0.573f ? 0.0f : pid->err;//死区限制，误差小于0.573（弧度制的0.01）后不响应
    pid->err_sum += pid->err * dt;
    // 积分限幅
    if(pid->err_sum >  1) pid->err_sum = 1;
    if(pid->err_sum < -1) pid->err_sum = -1;

    float d_err = (pid->err - pid->err_last) / dt;
    pid->out = (pid->Kp*pid->err + pid->Ki*pid->err_sum + pid->Kd*d_err);
//		printf ("err_w=%.3f  ",pid->err);
    // 输出限幅
    if(pid->out > pid->out_max) pid->out = pid->out_max;
    if(pid->out < pid->out_min) pid->out = pid->out_min;
//		printf("%.2f, %.2f , %.2f\n\r",target_yaw*360/6.28, Cur_yaw*360/6.28,pid->out);
    pid->err_last = pid->err;
    return pid->out;
}


// X坐标PID计算函数,Y轴也可以用这个函数,线性速度最小值0.1
#define I_SUM 1.5f
float PosX_PID_Calc(AnglePID_t *pid, float target_x, float cur_x, float dt)
{
//	printf("PID target=%.3f cur=%.3f", target_x, cur_x);
    pid->err = target_x - cur_x;
//	printf("pid->err=%.3f ||", pid->err);
    // 误差死区限制：小于0.005m不响应
    if (fabsf(pid->err) < 0.005f)
    {
        pid->err = 0.0f;
    }

    // 积分项累加 + 积分限幅（防止积分饱和）
    pid->err_sum += pid->err * dt;
    // 积分限幅，根据误差范围调整
    if (pid->err_sum > I_SUM) pid->err_sum = I_SUM;
    if (pid->err_sum < -I_SUM) pid->err_sum = -I_SUM;

    // 微分项计算
    float d_err = (pid->err - pid->err_last) / dt;
//		printf ("err_y=%.3f ",pid->err);
    // PID计算
    pid->out = pid->Kp * pid->err + pid->Ki * pid->err_sum + pid->Kd * d_err;
//		printf ("out_y=%.3f ",pid->out);
    // 输出限幅 -1 ~ 1 m/s
    if (pid->out > pid->out_max) pid->out = pid->out_max;
    if (pid->out < pid->out_min) pid->out = pid->out_min;

    // 更新误差历史
    pid->err_last = pid->err;

//		printf("  %.3f,%.3f,%.3f, ",target_x,cur_x,pid->out);

    return pid->out;
}

// 偏航角区域判断：下半区 π/2 ~ 3π/2 → -1，上半区 → 1
float Yaw_Region_Judge(float yaw)
{
    // 下半区域：π/2 到 3π/2 → 输出 -1
    if (yaw >= 3.24/2 && yaw <= 3*3.14/2)
    {
        return -1.0f;
    }
    // 上半区域 → 输出 1
    else
    {
        return 1.0f;
    }
}
