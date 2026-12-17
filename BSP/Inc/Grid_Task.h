#ifndef __GRID_TASK_H_
#define __GRID_TASK_H_
#include "main.h"

// 九宫格任务状态机定义
typedef enum
{
    GRID_IDLE_MODE,           // 空闲模式
    GRID_SLOPE_POINT_MODE,    // 上斜坡定点
    GRID_WAIT_IR_MODE,        // 等待红外按键指令（到达斜坡定点后进入）
    GRID_RELEASE_MODE,        // 放KFS到九宫格阶段
    GRID_BACKWARD_MODE,       // 向后退阶段
    GRID_GO_STAIR_POS_MODE,   // 去楼梯等待定点（红外按键12/11/10→同一个定点）
    GRID_WAIT_STAIR_MODE,     // 等待上楼梯指令（按键13触发）
    GRID_STAIR_TRIGGER_MODE   // 楼梯触发后处理（等5s→发-1(1s)→等反馈→等按键14→下楼梯→回等待红外）
} grid_state_e;

extern grid_state_e grid_state;
extern float grid_uart4_f4;          // 九宫格任务需要发送到uart4的f4值
extern int8_t grid_stair_trigger;     // 九宫格红外触发楼梯：+1=上楼梯, -1=下楼梯, 0=空闲
extern uint8_t grid_place_lift_flag; // 放置流程腿控制：0=空闲,1=请求放腿,2=已放下(可放置),3=请求收腿

void Grid_Task(void);                // 九宫格任务主函数
void Stop_Grid_Task(void);           // 停止九宫格任务
void Grid_Task_Init(void);           // 初始化

#endif
