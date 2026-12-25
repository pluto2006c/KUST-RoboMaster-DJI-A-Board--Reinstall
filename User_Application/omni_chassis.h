#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_OMNI_CGASSUS_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_OMNI_CGASSUS_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Motor/user_dji_motor.h"
/* 常量定义 ------------------------------------------------------------------*/

/* 类型定义 ------------------------------------------------------------------*/


/**
* @brief 全向轮状态结构体
*/
typedef struct {
    MOTOR_INTERFACE* wheel_motor;  // 驱动轮电机
    float drive_speed_current;     // 驱动轮速度 (m/s)
    float drive_speed_target;      // 驱动轮目标速度 (m/s)
    int8_t reverse;                // 正转为1，反转为-1
}OmniWheel;

/**
* @brief 全向轮底盘状态结构体
*/
typedef struct {
    float vx_target;           /* 目标前后速度 (m/s)，向前为正 */
    float vy_target;           /* 目标左右速度 (m/s)，向左为正 */
    float omega_target;        /* 目标自转角速度 (rad/s) */
    float vx_current;          /* 实际前后速度 (m/s) */
    float vy_current;          /* 实际左右速度 (m/s) */
    float omega_current;       /* 实际自转角速度 (rad/s) */
    float wheelbase_radius;    // 轮子到底盘中心的距离 (m)
    float wheel_radius;        // 轮子的半径 (m)
    float ratio;               // 轮电机减速比
    float total_power_limit;   // 底盘总功率上限 (W)
    float remaining_power;     // 当前剩余可分配给轮电机的功率 (W)
    OmniWheel wheel_fl;        /* 左前全向轮 */
    OmniWheel wheel_fr;        /* 右前全向轮 */
    OmniWheel wheel_rl;        /* 左后全向轮 */
    OmniWheel wheel_rr;        /* 右后全向轮 */
}OmniWheelState;


/* 函数声明 ------------------------------------------------------------------*/



void SwerveChassis_Init(OmniWheelState* chassis, float wheelbase_radius, float wheel_radius, float ratio,
    MOTOR_INTERFACE* fl_wheel,  MOTOR_INTERFACE* fr_wheel,  MOTOR_INTERFACE* rl_wheel,  MOTOR_INTERFACE* rr_wheel,
    int8_t fl_reverse,          int8_t fr_reverse,          int8_t rl_reverse,          int8_t rr_reverse);
void OmniChassis_Set_Power_Limit(OmniWheelState* chassis, float power_limit);
void OmniChassis_Kinematics(OmniWheelState* chassis, float vx, float vy, float omega);
void OmniChassis_InverseKinematics(OmniWheelState* chassis);
#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_OMNI_CGASSUS_H
