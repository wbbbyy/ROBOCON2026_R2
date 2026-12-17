#include "Location_Fun.h"
#include "angle_pid.h"
#include "ROS_con.h"
#include "main.h"

/*
----------------------------------------------车身定点的相关函数------------------------------------------------------------|
一般输入参数是雷达提供的世界坐标
输出参数是根据目标点算出来的车身速度
*/

float VX,VY,VW;
/**
 * @brief 底盘定点控制函数
 * @param target_x 目标世界/车体X坐标
 * @param target_y 目标世界/车体Y坐标
 * @param target_yaw 目标偏航角（航向角）
 * @note 依赖全局变量/结构体 tf_transform.TransformVal[6/8]
 *       依赖PID控制器 x_pid、yaw_pid
 *       输出vx, vy, vw为全局变量，直接赋值给底盘运动解算
 */
 //先旋转，后移动xY，最大速度1.0
 void Chassis_Localization(float target_x, float target_y, float target_yaw)
{
    // ---------- 获取当前状态 ----------
    float cur_x = tf_transform.TransformVal[6];   // 当前X位置（全局）
    float cur_y = tf_transform.TransformVal[7];   // 当前Y位置（全局）
    float cur_yaw = tf_transform.TransformVal[8]; // 当前航向角（弧度或度，需与PID一致）
//	 printf("cur_x=%.3f cur_y=%.3f cur_yaw=%.3f | ", cur_x, cur_y, cur_yaw);
//   printf("target_x=%.3f target_y=%.3f target_yaw=%.3f | ", target_x, target_y, target_yaw);

    // ---------- 位置PID控制（全局速度）----------
    // 分别计算X、Y方向的位置误差，经PID得到期望的全局移动速度
//		printf("x:");
    float vx_global = PosX_PID_Calc(&x_pid, target_x, cur_x, 1);
//		printf("y:");
    float vy_global = PosX_PID_Calc(&y_pid, target_y, cur_y, 1); // 可改用独立的Y轴PID，也可以和x用一套PID

    // -------------限制最大全局速度，防止超调
    float max_speed = 1.0f; // 根据实际调整
    float v_mag = sqrtf(vx_global * vx_global + vy_global * vy_global);
		//  若合速度超过上限，按比例缩放
		if (v_mag > max_speed)
		{
				float scale = max_speed / v_mag;
				vx_global *= scale;
				vy_global *= scale;
		}

    // ---------- 航向角PID控制（角速度）----------
    float vw = Angle_PID_Calc(&yaw_pid, target_yaw, cur_yaw, 1);
		
		//先旋转，后移动xY
		 if (fabsf(yaw_pid.err) > 5 )//5°
    {
				vx_global = 0.0f;
        vy_global = 0.0f;
    }
    // ----------  坐标变换：全局速度 → 车体速度 ----------
    // 麦轮底盘执行的是车体坐标系下的速度，需要将全局速度旋转到车体方向
    float cos_yaw = cosf(cur_yaw);
    float sin_yaw = sinf(cur_yaw);
    float vx_body =  vx_global * cos_yaw + vy_global * sin_yaw;
    float vy_body = -vx_global * sin_yaw + vy_global * cos_yaw;

    // ----------  速度死区处理 ----------
    if (fabsf(vx_body) < 0.01f) vx_body = 0.0f;
    if (fabsf(vy_body) < 0.01f) vy_body = 0.0f;
    if (fabsf(vw)      < 0.04f) vw     	= 0.0f;

    // ---------- 输出给底盘驱动（VX/VY/VW为全局变，或需传递）----------
    VX = vx_body;  // 车体真实前向速度
    VY = vy_body;  // 车体真实横向速度（右为正，左为负）
    VW = vw;       // 车体真实角速度

//    printf("err_X=%.3f err_Y=%.3f err_W=%.3f ",
//		x_pid.err, y_pid.err, yaw_pid.err);
}
//先走w，再走x，最后走y，最大速度1.0,误差范围30°
 void Chassis_Localization_2(float target_x, float target_y, float target_yaw)
{
    // ---------- 获取当前状态 ----------
    float cur_x = tf_transform.TransformVal[6];   // 当前X位置（全局）
    float cur_y = tf_transform.TransformVal[7];   // 当前Y位置（全局）
    float cur_yaw = tf_transform.TransformVal[8]; // 当前航向角（弧度或度，需与PID一致），逆时针0到6.28rad
//		printf("cur_x=%.3f cur_y=%.3f cur_yaw=%.3f | ", cur_x, cur_y, cur_yaw);
//		printf("target_x=%.3f target_y=%.3f target_yaw=%.3f | ", target_x, target_y, target_yaw);

    // ---------- 位置PID控制（全局速度）----------
    // 分别计算X、Y方向的位置误差，经PID得到期望的全局移动速度
//		printf("x:");
    float vx_global = PosX_PID_Calc(&x_pid, target_x, cur_x, 1);
//		printf("y:");
    float vy_global = PosX_PID_Calc(&y_pid, target_y, cur_y, 1); // 可改用独立的Y轴PID，也可以和x用一套PID

    // 限制最大全局速度，防止超调
    float max_speed = 1.0f; // 根据实际调整
    float v_mag = sqrtf(vx_global * vx_global + vy_global * vy_global);
		//  若合速度超过上限，按比例缩放
		if (v_mag > max_speed)
		{
				float scale = max_speed / v_mag;
				vx_global *= scale;
				vy_global *= scale;
		}

    // ---------- 航向角PID控制（角速度）----------
    float vw = Angle_PID_Calc(&yaw_pid, target_yaw, cur_yaw, 1);
		//先旋转后移动Y
		 if (fabsf(yaw_pid.err) > 30)//单位是°
    {
        vx_global = 0.0f;
        vy_global = 0.0f;
    }//先动全局x在动全局y
		if (fabsf(x_pid.err) > 0.05)//5cm
		{
				vy_global = 0.0f;
		}
    // ----------  坐标变换：全局速度 → 车体速度 ----------
    // 麦轮底盘执行的是车体坐标系下的速度，需要将全局速度旋转到车体方向
    float cos_yaw = cosf(cur_yaw);
    float sin_yaw = sinf(cur_yaw);
    float vx_body =  vx_global * cos_yaw + vy_global * sin_yaw;
    float vy_body = -vx_global * sin_yaw + vy_global * cos_yaw;


    // ----------  速度死区处理 ----------
    if (fabsf(vx_body) < 0.00f) vx_body = 0.0f;
    if (fabsf(vy_body) < 0.00f) vy_body = 0.0f;
    if (fabsf(vw)      < 0.01f) vw     	= 0.0f;

    // ---------- 输出给底盘驱动（VX/VY/VW为全局变，或需传递）----------
    VX = vx_body;  // 车体真实前向速度
    VY = vy_body;  // 车体真实横向速度（右为正，左为负）
    VW = vw;       // 车体真实角速度

//    printf("err_X=%.3f err_Y=%.3f err_W=%.3f ",
//		x_pid.err, y_pid.err, yaw_pid.err);
}

//先走w，最后走xy ,最大速度0.2，夹矛头专用
void Chassis_Localization_3(float target_x, float target_y, float target_yaw)
{
    // ---------- 获取当前状态 ----------
    float cur_x = tf_transform.TransformVal[6];   // 当前X位置（全局）
    float cur_y = tf_transform.TransformVal[7];   // 当前Y位置（全局）
    float cur_yaw = tf_transform.TransformVal[8]; // 当前航向角（弧度或度，需与PID一致），逆时针0到6.28rad

    // ---------- 位置PID控制（全局速度）----------
    // 分别计算X、Y方向的位置误差，经PID得到期望的全局移动速度
    float vx_global = PosX_PID_Calc(&x_pid, target_x, cur_x, 1);
    float vy_global = PosX_PID_Calc(&y_pid, target_y, cur_y, 1); // 可改用独立的Y轴PID，也可以和x用一套PID

    // 限制最大全局速度，防止超调
    float max_speed = 0.15f; // 根据实际调整，最大速度0.5m/s
    float v_mag = sqrtf(vx_global * vx_global + vy_global * vy_global);
		//  若合速度超过上限，按比例缩放
		if (v_mag > max_speed)
		{
				float scale = max_speed / v_mag;
				vx_global *= scale;
				vy_global *= scale;
		}

    // ---------- 航向角PID控制（角速度）----------
    float vw = Angle_PID_Calc(&yaw_pid, target_yaw, cur_yaw, 1);


		//先旋转，后移动xY
		 if (fabsf(yaw_pid.err) > 5 )//5°
    {
				vx_global = 0.0f;
        vy_global = 0.0f;
    }
    // ----------  坐标变换：全局速度 → 车体速度 ----------
    // 麦轮底盘执行的是车体坐标系下的速度，需要将全局速度旋转到车体方向
    float cos_yaw = cosf(cur_yaw);
    float sin_yaw = sinf(cur_yaw);
    float vx_body =  vx_global * cos_yaw + vy_global * sin_yaw;
    float vy_body = -vx_global * sin_yaw + vy_global * cos_yaw;

    // ----------  速度死区处理 ----------
//    if (fabsf(vx_body) < 0.0f) vx_body = 0.0f;
//    if (fabsf(vy_body) < 0.0f) vy_body = 0.0f;
//    if (fabsf(vw)      < 0.01f) vw     	= 0.0f;

    // ---------- 输出给底盘驱动（VX/VY/VW为全局变，或需传递）----------
    VX = vx_body;  // 车体真实前向速度
    VY = vy_body;  // 车体真实横向速度（右为正，左为负）
    VW = vw;       // 车体真实角速度

//    printf("err_X=%.3f err_Y=%.3f err_W=%.3f ",
//		x_pid.err, y_pid.err, yaw_pid.err);
}


/**
 * @brief 底盘定点到位 判断 函数
 * @param target_x 目标X坐标
 * @param target_y 目标Y坐标
 * @param target_w 目标偏航角
 * @return bool true=已到位，false=未到位
 */
bool Chassis_IsArrived(float target_x, float target_y, float target_w)
{
    // 获取当前坐标和偏航角
    float cur_x = tf_transform.TransformVal[6];
    float cur_y = tf_transform.TransformVal[7];
    float cur_w = tf_transform.TransformVal[8];

    //  可调节阈值
    const float POS_ERR_X_MAX  = 0.015f;   // X方向最大允许误差（米）1.5cm
    const float POS_ERR_Y_MAX  = 0.015f;   // Y方向最大允许误差（米）1.5cm
    const float YAW_ERR_MAX    = 0.017f*1.0;   // 角度最大允许误差（弧度）1.0°

    // 计算位置误差，X/Y方向分别判断
    float err_x = target_x - cur_x;
    float err_y = target_y - cur_y;

    // 计算角度误差（处理0~2π循环问题）
    float err_w = fabsf(target_w - cur_w);
    if (err_w > 3.14f) {
        err_w = 6.28f - err_w;
    }

    // 判断是否全部到位：X误差<POS_ERR_X_MAX 且 Y误差<POS_ERR_Y_MAX 且 角度误差<YAW_ERR_MAX
    bool pos_x_ok = (fabsf(err_x) < POS_ERR_X_MAX);
    bool pos_y_ok = (fabsf(err_y) < POS_ERR_Y_MAX);
    bool yaw_ok   = (fabsf(err_w) < YAW_ERR_MAX);

    return pos_x_ok && pos_y_ok && yaw_ok;
}
//这个的容差给的大一点，给对接的时候用
bool Chassis_IsArrived_2(float target_x, float target_y, float target_w)
{
    // 获取当前坐标和偏航角
    float cur_x = tf_transform.TransformVal[6];
    float cur_y = tf_transform.TransformVal[7];
    float cur_w = tf_transform.TransformVal[8];

    //  可调节阈值
    const float POS_ERR_X_MAX  = 0.020f;   // X方向最大允许误差（米）
    const float POS_ERR_Y_MAX  = 0.020f;   // Y方向最大允许误差（米）
    const float YAW_ERR_MAX    = 0.017f*1.5;   // 角度最大允许误差（弧度）1.5°

    // 计算位置误差，X/Y方向分别判断
    float err_x = target_x - cur_x;
    float err_y = target_y - cur_y;

    // 计算角度误差（处理0~2π循环问题）
    float err_w = fabsf(target_w - cur_w);
    if (err_w > 3.14f) {
        err_w = 6.28f - err_w;
    }

    // 判断是否全部到位：X误差<0.005 且 Y误差<0.01 且 角度误差<阈值
//		printf("||");
    bool pos_x_ok = (fabsf(err_x) < POS_ERR_X_MAX);
//		if(pos_x_ok){printf(" pos_x_ok ");};
    bool pos_y_ok = (fabsf(err_y) < POS_ERR_Y_MAX);
//		if(pos_y_ok){printf(" pos_y_ok ");};
    bool yaw_ok   = (fabsf(err_w) < YAW_ERR_MAX);
//		if(yaw_ok){printf(" yaw_ok ");};
//		printf ("||");

    return pos_x_ok && pos_y_ok && yaw_ok;
}

//取矛头用,容差较小
bool Chassis_IsArrived_3(float target_x, float target_y, float target_w)
{
    // 获取当前坐标和偏航角
    float cur_x = tf_transform.TransformVal[6];
    float cur_y = tf_transform.TransformVal[7];
    float cur_w = tf_transform.TransformVal[8];

    // 可调节阈值
	  const float POS_ERR_X_MAX  = 0.01f;   // X方向最大允许误差（米）
    const float POS_ERR_Y_MAX  = 0.01f;   // Y方向最大允许误差（米）
    const float YAW_ERR_MAX    = 0.017f*0.8;   // 角度最大允许误差（弧度）1.0°
//    const float POS_ERR_X_MAX  = 0.008f;   // X方向最大允许误差（米）
//    const float POS_ERR_Y_MAX  = 0.0065f;   // Y方向最大允许误差（米）
//    const float YAW_ERR_MAX    = 0.017f*0.8;   // 角度最大允许误差（弧度）0.8°

    // 计算位置误差，X/Y方向分别判断
    float err_x = target_x - cur_x;
    float err_y = target_y - cur_y;

    // 计算角度误差（处理0~2π循环问题）
    float err_w = fabsf(target_w - cur_w);
    if (err_w > 3.14f) {
        err_w = 6.28f - err_w;
    }
//    return pos_x_ok;
		bool pos_x_ok = (fabsf(err_x) < POS_ERR_X_MAX);
//		if(pos_x_ok){printf(" pos_x_ok ");};
    bool pos_y_ok = (fabsf(err_y) < POS_ERR_Y_MAX);
//		if(pos_y_ok){printf(" pos_y_ok ");};
    bool yaw_ok   = (fabsf(err_w) < YAW_ERR_MAX);
//		if(yaw_ok){printf(" yaw_ok ");};
//		printf ("||");

    return pos_x_ok && pos_y_ok && yaw_ok;
}
//这个的容差给的稍微大一点，九宫格取放FKS时使用
bool Chassis_IsArrived_4(float target_x, float target_y, float target_w)
{
    // 获取当前坐标和偏航角
    float cur_x = tf_transform.TransformVal[6];
    float cur_y = tf_transform.TransformVal[7];
    float cur_w = tf_transform.TransformVal[8];

    //  可调节阈值
		const float POS_ERR_X_MAX  = 0.012f;   // X方向最大允许误差（米）1.2cm，有雷达测距，不用太精准
    const float POS_ERR_Y_MAX  = 0.008f;   // Y方向最大允许误差（米）0.8cm
    const float YAW_ERR_MAX    = 0.017f*0.8;   // 角度最大允许误差（弧度）0.8°

    // 计算位置误差，X/Y方向分别判断
    float err_x = target_x - cur_x;
    float err_y = target_y - cur_y;

    // 计算角度误差（处理0~2π循环问题）
    float err_w = fabsf(target_w - cur_w);
    if (err_w > 3.14f) {
        err_w = 6.28f - err_w;
    }

    // 判断是否全部到位：X误差<0.005 且 Y误差<0.01 且 角度误差<阈值
//		printf("||");
    bool pos_x_ok = (fabsf(err_x) < POS_ERR_X_MAX);
//		if(pos_x_ok){printf(" pos_x_ok ");};
    bool pos_y_ok = (fabsf(err_y) < POS_ERR_Y_MAX);
//		if(pos_y_ok){printf(" pos_y_ok ");};
    bool yaw_ok   = (fabsf(err_w) < YAW_ERR_MAX);
//		if(yaw_ok){printf(" yaw_ok ");};
//		printf ("||");

    return pos_x_ok && pos_y_ok && yaw_ok;
}
