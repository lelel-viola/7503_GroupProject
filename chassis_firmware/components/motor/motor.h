#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "stdbool.h"
#include "stdint.h"
#include "pwm_motor.h"

// 电机数量
#define MOTOR_MAX_NUM                   (4)
// 电机转动一圈产生的脉冲数量：13*20*4（编码器 13 PPR、减速箱 1:20、四倍频）
// 换电机或换减速比必须重算：手转一个轮子 10 圈，看固件计数是不是 10*1040。
#define MOTOR_ENCODER_CIRCLE            (1040)
// 轮子周长，单位：mm —— 65 mm 麦克纳姆轮，pi * 65 = 204.2
// 原来的 150.8 是 Yahboom 原厂 48 mm 小车的轮子，比这台车小 26%：
// 用它换算，odom 报的里程只有实际的 0.739 倍，Nav2 会一路冲过头。
// 复核方式：轮子贴胶带做记号，推车走 10 整圈，量总距离除以 10，写回这里。
#define MOTOR_WHEEL_DIA                 (65.0)
#define MOTOR_WHEEL_CIRCLE              (204.2)
// PID算法计算周期，单位：ms
/* EMA weight for the measured wheel rate (see Motor_PID_Ctrl).  0.2 at a 10 ms
 * tick is a ~50 ms time constant: 5x less quantisation noise than a single tick
 * without slowing the loop, which matters at the 0.05 m/s of the game. */
#define MOTOR_SPEED_ALPHA (0.2f)
#define MOTOR_PID_PERIOD                (10)
// 设置电机最大速度，单位：ms/s。
#define MOTOR_MAX_SPEED                 (1.0)



void Motor_Init(void);
void Motor_Set_Speed(float speed_m1, float speed_m2, float speed_m3, float speed_m4);
void Motor_Get_Speed(float* speed_m1, float* speed_m2, float* speed_m3, float* speed_m4);
void Motor_Stop(bool brake);

void Motor_Update_PID_Parm(float pid_p, float pid_i, float pid_d);
void Motor_Read_PID_Parm(float* out_p, float* out_i, float* out_d);


#ifdef __cplusplus
}
#endif
