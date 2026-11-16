#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "motor.h"

// 底盘几何（实测，来自 models/7503car/urdf/7503car.urdf 的四个轮心）。
// Measured from the URDF: wheel centres at x = +-0.082, y = +-0.0795.
//   ROBOT_WIDTH  = 2 * 0.0795 = 0.159 m  （左右轮距 / track）
//   ROBOT_LENGTH = 2 * 0.082  = 0.164 m  （前后轴距 / wheelbase）
// 这两个宏目前没有被任何运动学公式引用，只用来说明几何。
#define ROBOT_WIDTH                  (0.159f)
#define ROBOT_LENGTH                 (0.164f)

// 麦轮正逆解里的 (半轴距 + 半轮距) / (half wheelbase + half track)：
//   MOTION_APB = a + b = 0.082 + 0.0795 = 0.1615 m
// 原来的 0.115 是 Yahboom 小车底盘的标称值，比这台车小 40%：
// 用它算 Wz 会让 odom 的转角虚报 1.40 倍（发同样的角速度，实际只转 0.71 倍）。
// 若车上换了底盘，改这一个数即可，改完按厂商教程做角速度标定核对转 360 度。
#define ROBOT_APB                    (0.1615f)
#define ROBOT_SPIN_SCALE             (5.0f)


typedef enum _motion_state {
    MOTION_STOP = 0,
    MOTION_RUN,
    MOTION_BACK,
    MOTION_LEFT,
    MOTION_RIGHT,
    MOTION_SPIN_LEFT,
    MOTION_SPIN_RIGHT,
    MOTION_BRAKE,

    MOTION_MAX_STATE
} motion_state_t;

typedef struct _car_motion
{
    float Vx;
    float Vy;
    float Wz;
} car_motion_t;



void Motion_Stop(uint8_t brake);
void Motion_Ctrl(float V_x, float V_y, float V_z);
void Motion_Ctrl_State(uint8_t state, float speed);
void Motion_Get_Speed(car_motion_t* car);


void Motion_Init(void);

#ifdef __cplusplus
}
#endif
