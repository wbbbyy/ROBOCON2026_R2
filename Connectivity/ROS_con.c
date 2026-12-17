#include "ROS_con.h"
/*********************************       Send_ROS  START           ***************************************/
#define TX_FRAME_SIZE 38   //发送数据长度
#define HEAD_CHAR 0xAA     //包头
#define END_CHAR 0xBB      //包尾
uint8_t Ros_Send_Buf[TX_FRAME_SIZE] = {0}; // 发送DMA缓冲区

//全局发送数据初始化
RosSendData_Typedef RosTxData = {
    .x = 0.0f,
    .y = 0.0f,
    .z = 0.0f,
    .w = 0.0f,
    .j = 0.0f,
    .m = 0.0f,
    .X = 0.0f,
    .Y = 0.0f,
    .Z = 0.0f
};

// 发送：直接取全局变量 RosTxData
void Ros_Send_Data(void)
{
//	printf("111");
    // 包头包尾
    Ros_Send_Buf[0] = HEAD_CHAR;
    Ros_Send_Buf[TX_FRAME_SIZE - 1] = END_CHAR;

    // 打包 9 个 float
    memcpy(Ros_Send_Buf + 1,  &RosTxData.x, 4);
    memcpy(Ros_Send_Buf + 5,  &RosTxData.y, 4);
    memcpy(Ros_Send_Buf + 9,  &RosTxData.z, 4);
    memcpy(Ros_Send_Buf + 13, &RosTxData.w, 4);
    memcpy(Ros_Send_Buf + 17, &RosTxData.j, 4);
    memcpy(Ros_Send_Buf + 21, &RosTxData.m, 4);
    memcpy(Ros_Send_Buf + 25, &RosTxData.X, 4);
    memcpy(Ros_Send_Buf + 29, &RosTxData.Y, 4);
    memcpy(Ros_Send_Buf + 33, &RosTxData.Z, 4);
	
//                printf("send_to_ros :x=%.3f, y=%.3f, z=%.3f, w=%.3f, j=%.3f, m=%.3f，X=%.3f，Y=%.3f，Z=%.3f\r\n",
//                    RosTxData.x,
//                    RosTxData.y,
//                    RosTxData.z,
//                    RosTxData.w,
//                    RosTxData.j,
//                    RosTxData.m,
//										RosTxData.X,
//										RosTxData.Y,
//										RosTxData.Z );

    // DMA 发送
    HAL_UART_Transmit_DMA(&huart6, Ros_Send_Buf, TX_FRAME_SIZE);
}

/*********************************       Send_ROS  START           ***************************************/

/*********************************      ROS_Control  START           ***************************************/

#define MAX_RECV_LEN 64    // 最大接收缓冲区
#define FRAME_SIZE 38      //接收数据长度  包头（1 byte）+9组数据（9*4 byte）+包尾（1 byte）
#define FILTER_ALPHA 0.8f  //过滤参数
TF_Transform tf_transform;

// 全局接收缓冲区与状态
uint8_t Ros_Serial_Buf[64] = {0};  // DMA接收缓冲区
uint16_t Recv_Len = 0;             // 已接收数据长度

// ********** 滤波历史值扩展为6轴 **********
static float old_x = 0.0f;
static float old_y = 0.0f;
static float old_w = 0.0f;

// 从接收缓冲区提取完整二进制数据包（找包头+包尾+校验长度）
static uint8_t* find_packet(uint16_t* start_idx) {
    // 查找包头
    while (*start_idx < Recv_Len) {
        if (Ros_Serial_Buf[*start_idx] == HEAD_CHAR) break;
        (*start_idx)++;
    }
    if (*start_idx >= Recv_Len) return NULL;
    if ((*start_idx + FRAME_SIZE) > Recv_Len) return NULL;
    
    // 校验包尾
    if (Ros_Serial_Buf[*start_idx + FRAME_SIZE - 1] != END_CHAR) {
        (*start_idx)++;  // 包尾错误，跳过当前包头继续查找
        return NULL;
    }
    uint8_t* packet_data = &Ros_Serial_Buf[*start_idx + 1];
    *start_idx += FRAME_SIZE;  // 更新索引，跳过当前完整帧
    return packet_data;
}


static uint8_t bin_to_six_float(uint8_t* bin_data, float* out_x, float* out_y, float* out_z, 
                                float* out_w, float* out_j, float* out_m,float* out_X,float* out_Y,float* out_Z) {
    memcpy(out_x, bin_data, sizeof(float));         
    memcpy(out_y, bin_data + 4, sizeof(float));    
    memcpy(out_z, bin_data + 8, sizeof(float));     
    memcpy(out_w, bin_data + 12, sizeof(float));     
    memcpy(out_j, bin_data + 16, sizeof(float));    
    memcpy(out_m, bin_data + 20, sizeof(float)); 
																	
		memcpy(out_X, bin_data + 24, sizeof(float));
		memcpy(out_Y, bin_data + 28, sizeof(float));
		memcpy(out_Z, bin_data + 32, sizeof(float));																	
    return 1;  
}

// UART IDLE中断回调
void Ros_Serial_Receive(UART_HandleTypeDef *huart) {
    static uint16_t start_idx = 0;  // 跨中断保留查找索引
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET) {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStop(huart);
        
        // 计算本次接收长度
        Recv_Len = MAX_RECV_LEN - __HAL_DMA_GET_COUNTER(huart->hdmarx);
        
        // 循环解析所有完整数据包
        while (1) {
            uint8_t* packet_data = find_packet(&start_idx);//在数据流中找到的对应的数据包
            if (!packet_data) break; 
            float x, y, z, w, j, m, X, Y, Z;
            if (bin_to_six_float(packet_data, &x, &y, &z, &w, &j, &m, &X, &Y, &Z)) {
                // 一阶滤波（6轴平滑，保持原滤波系数0.3/0.7）
                tf_transform.TransformVal[0] = x * 0.3f + old_x * 0.7f;  // x
                tf_transform.TransformVal[1] = y * 0.3f + old_y * 0.7f;  // y
                tf_transform.TransformVal[2] = z;  // z标志位不滤波
                tf_transform.TransformVal[3] = w * 0.3f + old_w * 0.7f;  // w
								tf_transform.TransformVal[4] = j;  // j标志位不滤波
                tf_transform.TransformVal[5] = m;  // m标志位不滤波
								tf_transform.TransformVal[6] = X;  // X坐标
								tf_transform.TransformVal[7] = Y;  // Y坐标
								tf_transform.TransformVal[8] = Z;  // 当前航向角
                
                // 更新滤波历史值
                old_x = tf_transform.TransformVal[0];
                old_y = tf_transform.TransformVal[1];
                old_w = tf_transform.TransformVal[3];
				
                // 调试打印
//                printf("x=%.3f, y=%.3f, z=%.3f, w=%.3f, j=%.3f, m=%.3f，X=%.3f，Y=%.3f，Z=%.3f \n\r ",
//                    tf_transform.TransformVal[0],
//                    tf_transform.TransformVal[1],
//                    tf_transform.TransformVal[2],
//                    tf_transform.TransformVal[3],
//                    tf_transform.TransformVal[4],
//                    tf_transform.TransformVal[5],
//										tf_transform.TransformVal[6],
//										tf_transform.TransformVal[7],
//										tf_transform.TransformVal[8] );
            } else {
                printf("数据解析错误\r\n");
            }
        }
        
        // 重置接收状态（处理剩余不完整数据）
        if (start_idx < Recv_Len) {
            // 移动剩余数据到缓冲区开头，避免丢失
            memmove(Ros_Serial_Buf, &Ros_Serial_Buf[start_idx], Recv_Len - start_idx);
            Recv_Len -= start_idx;
            start_idx = 0;
        } else {
            // 缓冲区已处理完毕，直接清空
            memset(Ros_Serial_Buf, 0, MAX_RECV_LEN);
            Recv_Len = 0;
            start_idx = 0;
        }
        
        // 重启DMA接收
        HAL_UART_Receive_DMA(huart, Ros_Serial_Buf, MAX_RECV_LEN);
				//每完成一次接收都反馈一次标志位

    }
}



void Ros_Serial_Init(UART_HandleTypeDef *huart) {

    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);//开启串口空闲中断
    HAL_UART_Receive_DMA(huart, Ros_Serial_Buf, MAX_RECV_LEN);//开启DMA接收
	
	memset(Ros_Send_Buf, 0, TX_FRAME_SIZE); // 发送初始化
	
	//各数据初始化
	tf_transform.TransformVal[0]=0;//x
	tf_transform.TransformVal[1]=0;//y
	tf_transform.TransformVal[2]=0;//z	
	tf_transform.TransformVal[3]=0;//w
	tf_transform.TransformVal[4]=0;//j
	tf_transform.TransformVal[5]=0;//m
	tf_transform.TransformVal[6]=0;//X
	tf_transform.TransformVal[7]=0;//Y
	tf_transform.TransformVal[8]=0;//Z
}




//低通滤波
float low_pass_filter(float input, float alpha, float *last_value) {
    // 滤波核心计算
    float filtered = alpha * input + (1 - alpha) * (*last_value);
    // 更新上一次的滤波值，供下一次调用使用
    *last_value = filtered;
    return filtered;
}



/*ROS接收数据转换为底盘控制的xyw*/
#define MAX_LINEAR_SPEED  5.0f   // 合速度最大 5 m/s
#define MAX_ANGULAR_SPEED 3.0f   // 角速度最大 3 rad/s

float Clamp(float value, float min, float max)
{
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

#define LINEAR_DEADZONE 0.05f    // xy 死区（绝对值小于0.01视为0）
#define ANGULAR_DEADZONE 0.1f   // w 死区（绝对值小于0.04视为0）

float ApplyDeadzone(float value, float deadzone)
{
    if (fabs(value) < deadzone)
    {
        return 0;
    }
    return value;
}

void LimitSpeed(float *tf_X, float *tf_Y, float *tf_W)
{
    // 1. 先限制角速度
    *tf_W = Clamp(*tf_W, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED);
    
    // 2. 计算线速度的合速度大小
    float linear_speed = sqrtf((*tf_X) * (*tf_X) + (*tf_Y) * (*tf_Y));
    
    // 3. 如果合速度超过最大值，就按比例缩放X和Y分量
    if (linear_speed > MAX_LINEAR_SPEED)
    {
        float scale = MAX_LINEAR_SPEED / linear_speed;
        *tf_X *= scale;
        *tf_Y *= scale;
    }
    // 合速度没超过的话，保持原值不变
}

void ros_control_Calculate(void)
{
	
		static float last_tf_W = 0.0f;
    static float last_tf_Y = 0.0f;
    static float last_tf_X = 0.0f;
	
//		printf("x=%.2f,y=%.2f,w=%.2f\n\r",tf_transform.TransformVal[0],tf_transform.TransformVal[1],tf_transform.TransformVal[3]);
	
    float tf_W = tf_transform.TransformVal[3];//原始W值(rad/s)=真实的车身转速
    float tf_Y = tf_transform.TransformVal[1];//原始Y值(m/s)=真实车身速度m/s
    float tf_X = tf_transform.TransformVal[0];//原始X值(m/s)
		
		//限幅
		float deadzone_X = ApplyDeadzone(tf_X, LINEAR_DEADZONE);//xy 死区 0.1m/s
    float deadzone_Y = ApplyDeadzone(tf_Y, LINEAR_DEADZONE);
    float deadzone_W = ApplyDeadzone(tf_W, ANGULAR_DEADZONE);// w 死区 0.3rad/s	
		LimitSpeed(&deadzone_X, &deadzone_Y, &deadzone_W);//速度限幅,线速度 <= 5m/s,角速度 <= 3rad/s
    
    // 调用滤波函数，过滤XYW值
    float filtered_W = low_pass_filter(deadzone_W, FILTER_ALPHA, &last_tf_W); 
    float filtered_Y = low_pass_filter(deadzone_Y, FILTER_ALPHA, &last_tf_Y);
    float filtered_X = low_pass_filter(deadzone_X, FILTER_ALPHA, &last_tf_X);
//		printf ("tf_X=%f tf_Y=%f tf_W=%f ",filtered_X,filtered_Y,filtered_W);
	
		Chassis_Wheel.speed_X = filtered_X;   
    Chassis_Wheel.speed_Y = filtered_Y;    
    Chassis_Wheel.speed_W = filtered_W;  

    // 底盘速度系数计算
		Chassis_Wheel.speed_3508_K = 1.0;
}
/*********************************      ROS_Control  END           ***************************************/
