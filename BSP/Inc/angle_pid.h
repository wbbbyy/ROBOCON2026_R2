#ifndef __ANGLE_PID_H_
#define __ANGLE_PID_H_

//偏航角PID结构体
typedef struct{
    float Kp, Ki, Kd;
    float err, err_last, err_sum;
    float out;
    float out_max;
    float out_min;
}AnglePID_t;

extern AnglePID_t yaw_pid ;
extern AnglePID_t x_pid ;
extern AnglePID_t y_pid ;

float Angle_PID_Calc(AnglePID_t *pid, float target_yaw, float cur_yaw, float dt);
float PosX_PID_Calc(AnglePID_t *pid, float target_x, float cur_x, float dt);
float Yaw_Region_Judge(float yaw);

#endif
