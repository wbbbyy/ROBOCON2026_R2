#include "pid.h"
#include "math.h"


uint8_t JudgeFlage(PID_Str* MYANGLE) 
{
	if (MYANGLE->Err > 0) 
	{
		if (MYANGLE->Err > 4095) return 0;
		else return 1;
	}
	else 
		{
		if (MYANGLE->Err < -4095) return 1;
		else return 0;
	  }
}

void PID_Init(float Kp,float Ki,float Kd,float Imax,float Omin,float Omax,PID_Str *PID)//PID结构体参数初始化
{
	PID->Kp = Kp;
	PID->Ki = Ki;
	PID->Kd = Kd;
	PID->Imax = Imax;
	PID->Omin = Omin;
	PID->Omax = Omax;
	PID->turn_direction = 1;  //转动方向默认为1
//初始化误差和输出
  PID->Err1 = 0;
  PID->Err2 = 0;
  PID->Out = 0;
}

void PID_Update_Inc_for_wusua_motor(PID_Str *PID)//无刷电机增量式pid
{
	PID->Err = PID->Mea - PID->Exp;
	PID->Out += PID->Kp*(PID->Err - PID->Err1) + PID->Ki*PID->Err + PID->Kd*(PID->Err - 2*PID->Err1 + PID->Err2);  //???PID????
//	PID->Out =PID->Out;
	//PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
	PID->Err2 = PID->Err1;
	PID->Err1 = PID->Err;
}



/****************************** GM6020 驱动代码 *******************************/
/**
 * @brief 位置式PID控制器-位置环更新函数
 * @param PID: 指向PID控制器结构体的指针（包含参数、误差、输出等所有状态）
 * @param limit: 位置误差阈值（用于判定是否进入"归零清零"条件）
 * @note 核心实现位置式PID算法，包含积分限幅、输出限幅、精准归零逻辑，适用于电机/执行器位置闭环控制
 */
void PID_Update_Pos(PID_Str *PID, float limit)
{
    // 静态计时变量：仅初始化一次，用于归零逻辑的时间判定（循环计数0~99）
    static int time = 0;
    time++;          // 每次调用函数（每次控制周期）计时+1
    if(time == 100)  // 计时达到100后清零，避免数值溢出
    { 
        time = 0;
    }

    // 1. 计算当前PID误差：偏差 = 期望值(目标位置) - 测量值(实际位置)
    PID->Err = PID->Exp - PID->Mea;

    // 2. 积分项累加：积分和 = 历史积分和 + 当前误差（积分的核心是累积偏差）
    PID->Isum += PID->Err;

    // 3. 积分限幅（抗积分饱和）：限制积分和的范围，防止积分项过大导致输出超调、系统震荡
    if(PID->Imax != 0.0f)  // 仅当设置了积分上限时，才开启积分限幅
    {
        if(PID->Imax < PID->Isum)        // 积分和超过上限，限制为积分上限
            PID->Isum = PID->Imax;
        if(-PID->Imax > PID->Isum)       // 积分和低于下限，限制为积分下限（负上限）
            PID->Isum = -PID->Imax;
    }

    // 4. 位置式PID核心计算公式：输出 = 比例项 + 积分项 + 微分项
    // Kp*Err：比例项（快速响应偏差，当前误差直接加权）
    // Ki*Isum：积分项（消除静差，累积历史偏差并加权）
    // Kd*(Err1-Err)：微分项（抑制超调，根据误差变化率提前调节，Err1为上一周期误差）
    PID->Out = PID->Kp * PID->Err + PID->Ki * PID->Isum + PID->Kd * (PID->Err1 - PID->Err);

    // 5. PID输出限幅：限制最终输出在[Omin, Omax]范围内，匹配执行器（如电机）的实际控制能力
    PID->Out = limitt(PID->Out, PID->Omin, PID->Omax);

    // 6. 精准归零逻辑：满足3个条件时，清零积分和+PID输出，避免静差/积分残留导致执行器小幅抖动
    // 条件1：当前位置误差的绝对值 < 设定的误差阈值（位置基本到位）
    // 条件2：目标期望值为0（需要执行器归位到零点）
    // 条件3：计时在0~5范围内（短时间保持归零状态，防止误触发）
    if(ABS(PID->Err) < ABS(limit) && PID->Exp == 0 && time <= 5)
    {
        PID->Isum = 0;  // 清零积分和，消除积分残留
        PID->Out = 0;   // 清零PID输出，执行器无控制指令
    }

    // 7. 保存当前误差为上一周期误差：为下一次计算微分项做准备（传递误差变化率）
    PID->Err1 = PID->Err;
}

void PID_Update_Pos_6020(PID_Str *PID,float limit)//6020位置式pid
{
	
	PID->Err = PID->Exp - PID->Mea;
	
	PID->Isum += PID->Err;
	if(PID->Imax!=0.0f) 
	PID->Isum = min(PID->Imax,PID->Isum);  //积分限幅为0则不限幅	
	PID->Out = PID->Kp*PID->Err + PID->Ki*PID->Isum + PID->Kd*(PID->Err1 - PID->Err);
	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
	
	if(ABS(PID->Out) < ABS(limit) && PID->Exp == 0)
	{
	  PID->Isum=0;
	  PID->Out=0;
	}
	PID->Err1 = PID->Err;
}


void PID_Update_Pos_angle_6020(PID_Str *PID)//适配单圈，可以以最小位移运动到目标角度
{
	float err1, err2, err3;
    float err;

    /******** 计算最短路径误差 ********/
    err1 = PID->Exp - PID->Mea;
    err2 = PID->Exp - (PID->Mea + 8191);
    err3 = (PID->Exp + 8191) - PID->Mea;
    err = (ABS(err1) < ABS(err2)) ? err1 : err2;
    PID->Err = (ABS(err) < ABS(err3)) ? err : err3;

    /******** 积分 ********/
    PID->Isum += PID->Err;

    /******** 积分限幅 ********/
    PID->Isum = limitt(PID->Isum, -PID->Imax, PID->Imax);

    /******** PID输出 ********/
    PID->Out =
        PID->Kp * PID->Err +
        PID->Ki * PID->Isum +
        PID->Kd * (PID->Err - PID->Err1);

    /******** 输出限幅 ********/
    PID->Out = limitt(PID->Out, PID->Omin, PID->Omax);

    /******** 更新历史误差 ********/
    PID->Err1 = PID->Err;
}

void PID_Update_Inc_6020(PID_Str *PID)
{
    /******** 当前误差 ********/
    PID->Err = PID->Exp - PID->Mea;

    /******** 增量式PID ********/
    PID->Out +=
        PID->Kp * (PID->Err - PID->Err1) +
        PID->Ki * PID->Err +
        PID->Kd * (PID->Err - 2 * PID->Err1 + PID->Err2);

    /******** 输出限幅 ********/
    PID->Out = limitt(PID->Out, PID->Omin, PID->Omax);

    /******** 更新误差 ********/
    PID->Err2 = PID->Err1;
    PID->Err1 = PID->Err;
//    printf ("OUT:%f\n\r",PID->Out);
}


//void PID_Update_Pos_angle_6020(PID_Str *PID)
//{

//	
//	
//	PID->Err= PID->Mea-PID->Exp;
//	
//	if(PID->Mea-PID->Exp>4095)PID->Err-=8191;
//	if(PID->Mea-PID->Exp<-4095)PID->Err+=8191;
//	

//	
//	
//	PID->Isum += PID->Err;
////	if(PID->Imax!=0.0f)
//	PID->Isum = min(PID->Imax,PID->Isum);  //?????0????	
//	PID->Out = PID->Kp*PID->Err + PID->Ki*PID->Isum + PID->Kd*(PID->Err1 - PID->Err);
//	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
//	if(PID->Err<=0) PID->Out=fabs(PID->Out);//??
//	else            PID->Out=-fabs(PID->Out);
//	PID->Err1 = PID->Err;
//}


void PID_Update_Pos_2(PID_Str *PID)//标准位置式pid
{
	PID->Err= PID->Mea-PID->Exp;
	PID->Isum += PID->Err;
//	if(PID->Imax!=0.0f)
	PID->Isum = min(PID->Imax,PID->Isum);  //积分限幅为0则不限幅
	PID->Out = PID->Kp*PID->Err + PID->Ki*PID->Isum + PID->Kd*(PID->Err1 - PID->Err);
	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
	PID->Err1 = PID->Err;
}

void PID_Update_Pos_angle(PID_Str *PID)//单圈，解决过零点绕圈问题，与上面一样（备用）
{
	float err1,err2,err3,err;//三种误差值，取最小的做当前误差
	err1 = PID->Mea - PID->Exp ;
	err2 = (PID->Mea +8191) - PID->Exp ;
	err3 = PID->Mea - (PID->Exp +8191);
	err  = ((ABS(err1)<ABS(err2)) ? err1 : err2);
	PID->Err = ((ABS(err)<ABS(err3)) ? err : err3);
	
	PID->Isum += PID->Err;

	PID->Isum = min(PID->Imax,PID->Isum);  //积分限幅为0则不限幅
	PID->Out = PID->Kp*PID->Err + PID->Ki*PID->Isum + PID->Kd*(PID->Err1 - PID->Err);
	
	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
//printf("                  %f,   %f\r",PID->Err,PID->Out);
	PID->Err1 = PID->Err;
}


/****************************** GM6020 驱动代码 *******************************/

/****************************** M3508 驱动代码 *******************************/

void PID_Update_Inc(PID_Str *PID)//3508电机增量式pid计算，用于3508速度环
{
//	static int time = 0;
//	time++;
//	if(time == 100) { time = 0;}//减速
	PID->Err = PID->Exp - PID->Mea ;
	PID->Out += PID->Kp*(PID->Err - PID->Err1) + PID->Ki*PID->Err + PID->Kd*(PID->Err - 2*PID->Err1 + PID->Err2);  //增量式PID标准公式
	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
	PID->Err2 = PID->Err1;
	PID->Err1 = PID->Err;
}

#define KFF 2.0f //前馈参数, 2.0 (5.0手动遥控有点抽搐)
void PID_Update_Inc_KF(PID_Str *PID)//3508电机增量式pid计算，用于3508速度环，增加前馈力矩,减少滞后性
{ 	
	PID->Err = PID->Exp - PID->Mea ;
	if(fabs(PID->Err) < 50) PID->Err = 0;
	PID->Out += PID->Kp*(PID->Err - PID->Err1) + PID->Ki*PID->Err + PID->Kd*(PID->Err - 2*PID->Err1 + PID->Err2);  //增量式PID标准公式
//	printf ("OUT=%.1f  ",PID->Out);
	// 新增前馈力矩项，当 Exp 1000 --> 0,feed_forward=5.0*(0-1000)=-5000
  float feed_forward = KFF * (PID->Exp-PID->Exp1);
//	printf("feed_forward=%.1f  \n\r",feed_forward);
  PID->Out += feed_forward;
	PID->Out = limitt(PID->Out,PID->Omin,PID->Omax);
	
	PID->Err2 = PID->Err1;
	PID->Err1 = PID->Err;
	PID->Exp1 = PID->Exp;
}
void PID_Update_Pos_angle_3508(PID_Str *PID)//多圈，适合3508转指定圈数，用于3508角度环
{
//    float last_err = PID->Err;

    PID->Err = PID->Exp - PID->Mea;  

    PID->Isum += PID->Err; 
    PID->Isum = limitt(PID->Isum, -PID->Imax, PID->Imax); 
   
    PID->Out = PID->Kp * PID->Err + PID->Ki * PID->Isum + PID->Kd * (PID->Err - PID->Err1); //位置式PID

    PID->Out = limitt(PID->Out, PID->Omin, PID->Omax);

    PID->Err1 = PID->Err;

}
/****************************** M3508 驱动代码 *******************************/
