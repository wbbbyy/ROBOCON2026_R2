#include "Grid_Task.h"
#include "Chassis_Task.h"
#include "Stair_Task.h"
#include "main.h"
#include "angle_pid.h"
#include "ROS_con.h"
#include "Location_Fun.h"
#include "STM32_con.h"
#include "Chassis_Fun.h"
#include "Stair_Fun.h"
#include "ir_remote.h"

extern osThreadId myTask02Handle;
extern motor_inf_Str motor_inf[2][8];  // 摩擦轮电机反馈数据

/*
----------------------------------------------- 九宫格底盘控制任务 --------------------------------------
红外按键映射（经过UART5 remap后）：
  按键 9/8/7  → 放置KFS到位置4/5/6（粗定位→PID精调→放腿→发-1→等反馈→等3s→收腿→后退）
  按键12/11/10 → 去楼梯等待定点（3个键去同一个定点）→ 等待按键13触发上楼梯
  按键13      → 触发上楼梯，完成后回到等待红外
*/
#define GRID_BACKWARD_DURATION 1000 // 后退时间
#define GRID_STAIR_WAIT_5S    5000 // 上楼梯完成后等待5秒再发送放置指令

/*--------- 斜坡定点 ---------*/
#define SLOPE_POINT_X   2.0f
#define SLOPE_POINT_Y   0.0f
#define SLOPE_POINT_W   0.0f

/*--------- 楼梯等待定点（红外按键12/11/10统一去此定点，不转身）---------*/
#define STAIR_WAIT_X     1.45f
#define STAIR_WAIT_Y     4.0f
#define STAIR_WAIT_W     1.57f

int8_t grid_stair_trigger = 0;           // +1=上楼梯, -1=下楼梯, 0=空闲
static uint8_t grid_stair_step = 0;       // GRID_STAIR_TRIGGER_MODE子步骤
static uint32_t grid_stair_tick = 0;      // GRID_STAIR_TRIGGER_MODE计时

/*--------- 放置KFS到九宫格相关变量 ---------*/
static uint8_t grid_target_pos = 0;
static float grid_target_x[7] = {0};
static float grid_target_y[7] = {0};
static float grid_target_w[7] = {0};
static uint8_t grid_send_flag = 0;
static uint32_t grid_backward_start = 0;
static uint8_t grid_wait_feedback = 0;
static uint32_t grid_release_tick = 0;    // 子步骤计时
uint8_t grid_place_lift_flag = 0;         // 0=空闲,1=请求放腿,2=已放下,3=请求收腿
static uint8_t grid_release_step = 0;     // 0=粗定位+PID,1=等放腿,2=发-1等反馈等3s,3=等收腿

grid_state_e grid_state = GRID_SLOPE_POINT_MODE;
float grid_uart4_f4 = 0.0f;
static uint8_t grid_targets_initialized = 0;

// 目标点坐标初始化
static void Grid_Init_Targets(void)
{
    // 位置4,5,6 — 放置KFS（红外按键9→4, 8→5, 7→6）
    grid_target_x[4] = 0.76f;  grid_target_y[4] = 4.75f;  grid_target_w[4] = 1.57f;
    grid_target_x[5] = 1.23f;  grid_target_y[5] = 4.75f;  grid_target_w[5] = 1.57f;
    grid_target_x[6] = 1.80f;  grid_target_y[6] = 4.75f;  grid_target_w[6] = 1.57f;
}

void Grid_Task_Init(void)
{
    Grid_Init_Targets();
    grid_target_pos = 0;
    grid_send_flag = 0;
    grid_wait_feedback = 0;
    grid_place_lift_flag = 0;
    grid_release_step = 0;
    grid_release_tick = 0;
    grid_stair_trigger = 0;
    grid_stair_step = 0;
    grid_stair_tick = 0;
    grid_state = GRID_SLOPE_POINT_MODE;
}

void Stop_Grid_Task(void)
{
    grid_state = GRID_SLOPE_POINT_MODE;
    grid_target_pos = 0;
    grid_send_flag = 0;
    grid_wait_feedback = 0;
    grid_place_lift_flag = 0;
    grid_release_step = 0;
    grid_release_tick = 0;
    grid_stair_trigger = 0;
    grid_stair_step = 0;
    grid_stair_tick = 0;
}

// ---------------------------------------九宫格任务主函数---------------------------------//
void Grid_Task(void)
{
    static float vx = 0, vy = 0, vw = 0;

    if(grid_targets_initialized == 0)
    {
        Grid_Init_Targets();
        grid_targets_initialized = 1;
    }

    switch (grid_state)
    {
        // ==========================
        // 空闲模式
        // ==========================
        case GRID_IDLE_MODE:
        {
            vx = 0; vy = 0; vw = 0;
            break;
        }

        // ==========================
        // 上斜坡（暂停Task02 → 腿降至zero贴地 → 摩擦轮前进到编码器>7500000 → 恢复Task02）
        // ==========================
        case GRID_SLOPE_POINT_MODE:
        {
            // Location==4 表示斜坡已完成，直接进入等待红外
            if(Location == 4)
            {
                grid_send_flag = 0;
                grid_state = GRID_WAIT_IR_MODE;
                printf("Location=4, skip slope, enter WAIT IR");
                break;
            }
            // 首次进入
            if(grid_send_flag == 0)
            {
                grid_send_flag = 1;
                printf("Slope: suspend Task02, start leg zero\n\r");
            }
            // 步骤1：前后腿降至zero（贴住地面上行）
            else if(grid_send_flag == 1)
            {
							  osThreadSuspend(myTask02Handle);  // 暂停任务二
                Front_Zero_2();
                Back_Zero_2();
                zhilun_up();
                Mocalun_Speed(0);
                vx = 0; vy = 0; vw = 0;
//								printf("\n\r");
                if( fabsf(StairPID.AnglePID_Height[0].Err) < 8000 &&
                    fabsf(StairPID.AnglePID_Height[1].Err) < 8000 &&
                    fabsf(StairPID.AnglePID_Height[2].Err) < 8000 &&
                    fabsf(StairPID.AnglePID_Height[3].Err) < 8000)
                {
                    grid_send_flag = 2;
                    printf("Legs zero done, start forward\n\r");
                }
            }
            // 步骤2：摩擦轮前进，直到四个摩擦轮编码器绝对值均>7500000
            else if(grid_send_flag == 2)
            {
                Front_Zero_2();
                Back_Zero_2();
                zhilun_up();
                Mocalun_Speed(8000);
                vx = 0; vy = 0; vw = 0;

                if( 
//										fabsf(motor_inf[1][0].abs_angle) > 7500000 &&
//                    fabsf(motor_inf[1][1].abs_angle) > 7500000 &&
                    fabsf(motor_inf[1][2].abs_angle) > 7000000 &&
                    fabsf(motor_inf[1][3].abs_angle) > 7000000)
                {
                    Mocalun_Speed(0);
                    RosTxData.y = 1;  // 通知ROS：上斜坡完成
                    // 恢复任务二
                    osThreadResume(myTask02Handle);
                    grid_send_flag = 0;
                    grid_state = GRID_WAIT_IR_MODE;
                    printf("All 4 friction wheels > 7000000, slope done, enter WAIT IR\n\r");
                }
            }
            break;
        }

        // ==========================
        // 等待红外按键指令，竞技赛只有放KFS的指令
        // ==========================
        case GRID_WAIT_IR_MODE:
        {
            vx = 0; vy = 0; vw = 0;

            int8_t ir_key = (int8_t)ir_button_value;
            if(ir_key == 0) break;

            // 按键9/8/7 → 放置KFS到位置4/5/6（二层）
            if(ir_key >= 7 && ir_key <= 9)
            {
                grid_target_pos = 13 - ir_key;  // 9→4, 8→5, 7→6
                grid_send_flag = 0;
                grid_wait_feedback = 0;
                grid_place_lift_flag = 0;
                grid_release_step = 0;
                grid_release_tick = 0;
                grid_state = GRID_RELEASE_MODE;
                printf("IR key %d -> place position %d\n\r", ir_key, grid_target_pos);
            }
            // 按键12/11/10 → 去同一个楼梯等待定点
            else if(ir_key >= 10 && ir_key <= 12)
            {
                grid_state = GRID_GO_STAIR_POS_MODE;
                printf("IR key %d -> go stair wait point\n\r", ir_key);
            }
            break;
        }

        // ==========================
        // 放KFS到九宫格（子步骤：粗定位+PID→放腿→发-1→等反馈等3s→收腿→后退）
        // ==========================
        case GRID_RELEASE_MODE:
        {
            if(grid_target_pos < 4 || grid_target_pos > 6)
            {
                vx = 0; vy = 0; vw = 0;
                grid_state = GRID_WAIT_IR_MODE;
                break;
            }

            switch(grid_release_step)
            {
                // ---- 子步骤0：粗定位 + PID精调 ----
                case 0:
                {
                    // 阶段0：Chassis_Localization 粗定位
                    if(grid_send_flag == 0)
                    {
                        Chassis_Localization_2(grid_target_x[grid_target_pos],
                                            grid_target_y[grid_target_pos],
                                            grid_target_w[grid_target_pos]);
                        vx = VX;
                        vy = VY;
                        vw = VW;

                        if(Chassis_IsArrived_4(grid_target_x[grid_target_pos],
                                               grid_target_y[grid_target_pos],
                                               grid_target_w[grid_target_pos]))
                        {
                            vx = 0; vy = 0; vw = 0;
                            grid_send_flag = 1;  // 进入PID精调
                            printf("Position %d coarse arrived, start fine PID\n\r", grid_target_pos);
                        }
                    }
                    // 阶段1：前向距离PID + 航向PID精调
                    else
                    {
                        float front_dist = tf_transform.TransformVal[5];
                        float cur_yaw    = tf_transform.TransformVal[8];
                        float target_dist = 0.18f;
                        float target_yaw  = 0.00f;

                        vx = -PosX_PID_Calc(&x_pid, target_dist, front_dist, 1);
                        vy = 0.0f;
                        vw = Angle_PID_Calc(&yaw_pid, target_yaw, cur_yaw, 1);
                        vw = fabsf(vw) < 0.04f ? 0.0f : vw;

                        if(fabsf(vx) < 0.01f) vx = 0.0f;

                        float dist_err = fabsf(front_dist - target_dist);
                        float yaw_err  = fabsf(cur_yaw - target_yaw);
                        if(yaw_err > 3.14f) yaw_err = fabsf(yaw_err - 2*3.14f);

                        if(dist_err < 0.03f && yaw_err < 0.052f)
                        {
                            vx = 0; vy = 0; vw = 0;
                            // 精调到位，请求Stair任务放下前后腿
                            grid_place_lift_flag = 1;
                            grid_send_flag = 0;  // 重置供后续使用
                            grid_release_step = 1;
                            printf("Fine PID done, request leg down\n\r");
                        }
                    }
                    break;
                }

                // ---- 子步骤1：等待Stair任务放下前后腿（grid_place_lift_flag变为2）----
                case 1:
                {
                    vx = 0; vy = 0; vw = 0;
                    if(grid_place_lift_flag == 2)
                    {
                        // 腿已放下，开始持续1s发送放置指令-1
                        grid_uart4_f4 = -1.0f;
                        grid_send_flag = 1;
                        grid_wait_feedback = 1;
                        grid_release_tick = HAL_GetTick();
                        grid_release_step = 2;
                        printf("Legs down, send grid_uart4_f4=-1 for 1s\n\r");
                    }
                    break;
                }

                // ---- 子步骤2：发送-1持续1s → 等反馈 → 等3s → 请求收腿 ----
                case 2:
                {
                    vx = 0; vy = 0; vw = 0;

                    // 阶段1：持续发送-1，计时1s
                    if(grid_send_flag == 1)
                    {
                        grid_uart4_f4 = -1.0f;
                        if(HAL_GetTick() - grid_release_tick >= 1000)
                        {
                            grid_uart4_f4 = 0.0f;   // 1s到，停止发送
                            grid_send_flag = 2;       // 进入等待反馈阶段
                            printf("Send -1 done (1s), wait feedback\n\r");
                        }
                    }
                    // 阶段2：等待放置完成反馈
                    else if(grid_send_flag == 2)
                    {
                        grid_uart4_f4 = 0.0f;
                        if(uart4_rx_data.f4 == -1.0f)
                        {
                            grid_wait_feedback = 0;
                            grid_release_tick = HAL_GetTick();
                            grid_send_flag = 3;       // 进入3s延迟阶段
                            printf("Put Over at pos %d, wait 3s\n\r", grid_target_pos);
                        }
                    }
                    // 阶段3：等待3秒后请求收腿
                    else if(grid_send_flag == 3)
                    {
                        if(HAL_GetTick() - grid_release_tick >= 3000)
                        {
                            grid_place_lift_flag = 3;
                            grid_send_flag = 0;
                            grid_release_step = 3;
                            printf("3s done, request leg up\n\r");
                        }
                    }
                    break;
                }

                // ---- 子步骤3：等待Stair任务收起前后腿（grid_place_lift_flag变为0）----
                case 3:
                {
                    vx = 0; vy = 0; vw = 0;
                    if(grid_place_lift_flag == 0)
                    {
                        // 腿已收起，进入后退状态
                        grid_backward_start = HAL_GetTick();
                        grid_release_step = 0;
                        grid_state = GRID_BACKWARD_MODE;
                        printf("Legs up, start backward\n\r");
                    }
                    break;
                }
            }
            break;
        }

        // ==========================
        // 向后退
        // ==========================
        case GRID_BACKWARD_MODE:
        {
            vx = -0.2f;
            vy = 0;
            vw = 0;

            if(HAL_GetTick() - grid_backward_start >= GRID_BACKWARD_DURATION)
            {
                grid_send_flag = 0;
                grid_target_pos = 0;
                grid_state = GRID_WAIT_IR_MODE;
                printf("Backward done, return to WAIT IR\n\r");
            }
            break;
        }

        // ==========================
        // 去楼梯等待定点（12/11/10统一去 STAIR_WAIT_*，不转身）
        // ==========================
        case GRID_GO_STAIR_POS_MODE:
        {
            Chassis_Localization(STAIR_WAIT_X, STAIR_WAIT_Y, STAIR_WAIT_W);
            vx = VX;
            vy = VY;
            vw = VW;

            if(Chassis_IsArrived_2(STAIR_WAIT_X, STAIR_WAIT_Y, STAIR_WAIT_W))
            {
                vx = 0; vy = 0; vw = 0;
                grid_state = GRID_WAIT_STAIR_MODE;
                printf("Stair wait point reached, wait IR key 13\n\r");
            }
            break;
        }

        // ==========================
        // 等待上楼梯指令（按键13触发）
        // ==========================
        case GRID_WAIT_STAIR_MODE:
        {
            vx = 0; vy = 0; vw = 0;

            int8_t ir_key = (int8_t)ir_button_value;
            if(ir_key == 13)
            {
								grid_stair_trigger = 1;				//触发上楼梯
                grid_stair_step = 0;
                grid_stair_tick = 0;
                grid_state = GRID_STAIR_TRIGGER_MODE;
                printf("IR key 13 -> trigger stair UP\n\r");
            }
            break;
        }

        // ==========================
        // 楼梯触发后处理（上楼梯完成→等5s→发-1(1s)→等反馈→等按键14→下楼梯→回等待红外）
        // ==========================
        case GRID_STAIR_TRIGGER_MODE:
        {
            switch(grid_stair_step)
            {
                // ---- 子步骤0：等待上楼梯完成（grid_stair_trigger被Stair_Contrl清零即完成）----
                case 0:
                {
                    vx = 0; vy = 0; vw = 0;
									if(grid_stair_trigger == 0)   //上楼梯任务已完成
                    {
                        grid_stair_tick = HAL_GetTick();
                        grid_stair_step = 1;
                        printf("Stair UP done, wait 5s before send -1\n\r");
                    }
                    break;
                }

                // ---- 子步骤1：等待5s，R1将R2抬起----
                case 1:
                {
                    vx = 0; vy = 0; vw = 0;
                    if(HAL_GetTick() - grid_stair_tick >= GRID_STAIR_WAIT_5S)
                    {
                        grid_uart4_f4 = -1.0f;						//放置置零
                        grid_send_flag = 1;							//下一阶段进入发送流程
                        grid_wait_feedback = 1;
                        grid_stair_tick = HAL_GetTick();     // 计时1s发送
                        grid_stair_step = 2;							//进入下一阶段
                        printf("5s done, send -1 for 1s\n\r");
                    }
                    break;
                }

                // ---- 子步骤2：发送-1持续1s → 等待放置完成反馈 ----
                case 2:
                {
                    vx = 0; vy = 0; vw = 0;

                    // 阶段1：持续发送-1，计时1s
                    if(grid_send_flag == 1)
                    {
                        grid_uart4_f4 = -1.0f;
                        if(HAL_GetTick() - grid_stair_tick >= 1000)
                        {
                            grid_uart4_f4 = 0.0f;   // 1s到，停止发送
                            grid_send_flag = 2;       // 进入等待反馈阶段
                            printf("Send -1 done (1s), wait feedback\n\r");
                        }
                    }
                    // 阶段2：等待放置完成反馈
                    else if(grid_send_flag == 2)
                    {
                        grid_uart4_f4 = 0.0f;
                        if(grid_wait_feedback == 1 && uart4_rx_data.f4 == -1.0f)
                        {
                            grid_wait_feedback = 0;
                            grid_stair_step = 3;
                            printf("Place feedback received, wait IR key 14 for stair DOWN\n\r");
                        }
                    }
                    break;
                }

                // ---- 子步骤3：等待红外按键14触发下楼梯 ----
                case 3:
                {
                    vx = 0; vy = 0; vw = 0;
                    int8_t ir_key = (int8_t)ir_button_value;
                    if(ir_key == 14)
                    {
                        grid_stair_trigger = -1;			//请求下楼
                        grid_stair_step = 4;
                        printf("IR key 14 -> trigger stair DOWN (grid_stair_trigger=-1)\n\r");
                    }
                    break;
                }

                // ---- 子步骤4：等待下楼梯完成 ----
                case 4:
                {
                    vx = 0; vy = 0; vw = 0;
                    if(grid_stair_trigger == 0)			//下楼已完成
                    {
                        grid_stair_step = 5;
                        printf("Stair DOWN done, cleanup\n\r");
                    }
                    break;
                }

                // ---- 子步骤5：清理，回到等待红外模式 ----
                case 5:
                default:
                {
                    vx = 0; vy = 0; vw = 0;
                    grid_stair_trigger = 0;
                    grid_stair_step = 0;
                    grid_send_flag = 0;
                    grid_wait_feedback = 0;
                    grid_target_pos = 0;
                    grid_state = GRID_WAIT_IR_MODE;
                    printf("Stair flow complete, return to WAIT IR\n\r");
                    break;
                }
            }
            break;
        }
    }

    chassis_control_ROS(vx, vy, vw);
}
/*----------------------------------------------- 九宫格底盘控制任务 END------------------------------------------------------*/
