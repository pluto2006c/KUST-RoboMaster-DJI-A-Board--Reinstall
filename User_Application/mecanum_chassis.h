#ifndef __MECANUM_CHASSIS_H__
#define __MECANUM_CHASSIS_H__

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Motor/user_dji_motor.h"
#include "../User_Algorithm/user_cf.h"

/* 常量定义 ------------------------------------------------------------------*/
#define MECANUM_WHEEL_NUM   4

/* 类型定义 ------------------------------------------------------------------*/

// 单个麦轮状态
typedef struct {
    MOTOR_INTERFACE* motor;     // 轮电机（接口指针，和舵轮一致）
    float speed_target;         // 轮子速度目标 (m/s)
    int8_t reverse;             // 正转为 1，反转为 -1
} MecanumWheel;

// 底盘速度（正解输出）
typedef struct {
    float vx;                   // 前后速度 (m/s)，向前为正
    float vy;                   // 左右速度 (m/s)，向左为正
    float omega;                // 自转转速 (圈/秒)，逆时针为正
} MecanumChassisVelocity;

/**
 * @brief 底盘速度估计器：MPU6500 陀螺仪 Z 轴 + 麦轮正解的互补滤波
 * @note  第一稿框架。陀螺仪数据由调用方读取后传入 rad/s，
 *        第二版接入 MPU6500 驱动时只需替换调用处的读取/换算。
 */
typedef struct {
    CF_Filter cf;               // 互补滤波器
    float dt;                   // 采样周期 (s)

    float gyro_z;               // MPU6500 Z 轴角速度 (rad/s)
    float fk_vx;                // 正解 vx (m/s)
    float fk_vy;                // 正解 vy (m/s)
    float fk_omega;             // 正解 omega (rad/s)

    float omega_fused;          // 融合后的角速度 (rad/s)
    float gyro_angle;           // 陀螺仪积分角 (rad)
    float fk_angle;             // 正解积分角 (rad)
    float yaw_fused;            // 融合后的航向角 (rad)
} ChassisFilter;

/**
* @brief 麦轮底盘状态结构体
*/
typedef struct {
    float vx_target;            // 前后目标速度 (m/s)，向前为正
    float vy_target;            // 左右目标速度 (m/s)，向左为正
    float omega_target;         // 自转目标转速 (圈/秒)，逆时针为正

    float ratio;                // 减速比
    float max_speed;            // 遥控器满量程对应的最大线速度 (m/s)
    float max_omega;            // 遥控器满量程对应的最大自转角速度 (圈/秒)
    float power_limit;          // 底盘总功率上限 (W)
    float power_now;            // 上一拍估算的底盘功率 (W)

    MecanumWheel wheel_fl;      // 1. 左前
    MecanumWheel wheel_rl;      // 2. 左后
    MecanumWheel wheel_rr;      // 3. 右后
    MecanumWheel wheel_fr;      // 4. 右前
} MecanumChassisState;

/* 函数声明 ------------------------------------------------------------------*/

/**
 * @brief 初始化麦轮底盘
 * @param chassis 底盘对象
 * @param ratio       减速比
 * @param max_speed   遥控器满量程对应的最大线速度 (m/s)
 * @param max_omega   遥控器满量程对应的最大自转角速度 (圈/秒)
 * @param fl_motor/rl_motor/rr_motor/fr_motor 四个轮电机（接口指针）
 * @param fl_reverse/rl_reverse/rr_reverse/fr_reverse 装配方向，正转为 1、反转为 -1
 */
void MecanumChassis_Init(MecanumChassisState* chassis,
    const float ratio,
    const float max_speed, const float max_omega,
    MOTOR_INTERFACE* fl_motor, MOTOR_INTERFACE* rl_motor,
    MOTOR_INTERFACE* rr_motor, MOTOR_INTERFACE* fr_motor,
    int8_t fl_reverse, int8_t rl_reverse, int8_t rr_reverse, int8_t fr_reverse);

// 逆解：底盘期望速度 -> 四个轮子线速度（omega 单位：圈/秒）
void MecanumChassis_Kinematics(MecanumChassisState* chassis, float vx, float vy, float omega);

// 正解：四轮反馈 -> 底盘实际速度（从电机反馈读取轮速，omega 单位：圈/秒）
void MecanumChassis_Forward_Kinematics(MecanumChassisState* chassis, MecanumChassisVelocity* velocity);

// 互补滤波：初始化
void ChassisFilter_Init(ChassisFilter* filter, float time_constant, float dt);

// 互补滤波：更新（陀螺仪 Z 轴角速度 rad/s + 四轮正解）
void ChassisFilter_Update(ChassisFilter* filter, MecanumChassisState* chassis, float gyro_z_rad_s);

// 下发：四轮线速度 -> 转子 rpm -> 电机
void MecanumChassis_Set_Motor_Target(MecanumChassisState* chassis);

// 功率分配：按上一拍功耗占比，把总功率上限分给四个电机
void MecanumChassis_Power_Allocate(MecanumChassisState* chassis);

#endif //__MECANUM_CHASSIS_H__


