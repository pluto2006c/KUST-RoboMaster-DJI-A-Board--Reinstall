/* 包含头文件 ----------------------------------------------------------------*/
#include "../../User_Application/omni_chassis.h"
#include "../../User_Algorithm/user_coord.h"
#include "math.h"
/** 函数体 --------------------------------------------------------------------*/
/**
* @brief 初始化舵轮底盘
* @param chassis 底盘状态结构体指针
* @param wheelbase_radius 轮子到底盘中心的距离 (m)
* @param wheel_radius 轮子的半径 (m)
* @param ratio 减速比
* @param fl_wheel 左前轮
* @param fr_wheel 右前轮
* @param rl_wheel 左后轮
* @param rr_wheel 右后轮
* @param fl_reverse 左前轮反转
* @param fr_reverse 右前轮反转
* @param rl_reverse 左前轮反转
* @param rr_reverse 左后轮反转
*/
void OmniChassis_Init(OmniWheelState* chassis, const float wheelbase_radius, const float wheel_radius, const float ratio,
    MOTOR_INTERFACE* fl_wheel,    MOTOR_INTERFACE* fr_wheel,    MOTOR_INTERFACE* rl_wheel,    MOTOR_INTERFACE* rr_wheel,
    const int8_t fl_reverse,      const int8_t fr_reverse,      const int8_t rl_reverse,      const int8_t rr_reverse) {
    chassis->vx_target = 0.0f;
    chassis->vy_target = 0.0f;
    chassis->omega_target = 0.0f;
    chassis->wheelbase_radius = wheelbase_radius;
    chassis->wheel_radius = wheel_radius;
    chassis->ratio = ratio;

    chassis->wheel_fl.wheel_motor = fl_wheel;
    chassis->wheel_fr.wheel_motor = fr_wheel;
    chassis->wheel_rl.wheel_motor = rl_wheel;
    chassis->wheel_rr.wheel_motor = rr_wheel;

    chassis->wheel_fl.reverse = fl_reverse;
    chassis->wheel_fr.reverse = fr_reverse;
    chassis->wheel_rl.reverse = rl_reverse;
    chassis->wheel_rr.reverse = rr_reverse;
}

/**
* @brief 设置底盘总功率上限
* @param chassis     底盘状态结构体指针
* @param power_limit 功率上限 (W)
*/
void OmniChassis_Set_Power_Limit(OmniWheelState* chassis, float power_limit) {
    chassis->total_power_limit = power_limit;
}
//底盘->轮子
/**
* @brief 底盘期望速度 -> 四轮驱动线速度（运动学正解）
* @param chassis 底盘状态结构体指针
* @param vx      前后速度 (m/s)，向前为正
* @param vy      左右速度 (m/s)，向左为正
* @param omega   自转角速度 (rad/s)
*/
void OmniChassis_Kinematics(OmniWheelState* chassis, float vx, float vy, float omega) {
    //正解
    OmniWheel* wheel[4] = {
        &chassis->wheel_fl,
        &chassis->wheel_fr,
        &chassis->wheel_rl,
        &chassis->wheel_rr
    };
    float R = chassis->wheelbase_radius;
    const float wr = omega*R;
    float linear_drive_v[4];                    //沿驱动方向线速度


    /* 0.7071 = √2/2：vx/vy 投影到 45° 驱动方向；wr 为自转线速度分量，符号区分轮组 */
    linear_drive_v[0] = 0.70710678f*(vx-vy) -wr;
    linear_drive_v[1] = 0.70710678f*(vx+vy) +wr;
    linear_drive_v[2] = 0.70710678f*(vx-vy) -wr;
    linear_drive_v[3] = 0.70710678f*(vx+vy) +wr;
    for (int i = 0; i < 4; i++) {
        wheel[i]->drive_speed_target=linear_drive_v[i];
    }
}

//轮子->底盘
/**
* @brief 四轮实际转速 -> 底盘实际速度（运动学反解）
* @param chassis 底盘状态结构体指针
* @note  由电机反馈转子 rpm 换算轮子线速度，再反投影到车体坐标并取四轮平均
*/
void OmniChassis_InverseKinematics(OmniWheelState* chassis) {
    OmniWheel* wheel[4] = {
        &chassis->wheel_fl,
        &chassis->wheel_fr,
        &chassis->wheel_rl,
        &chassis->wheel_rr
    };
    float linear_drive_v[4];
        for (int i = 0; i < 4; i++) {
            const float wheel_rpm = wheel[i]->wheel_motor->Get_Motor_Speed(wheel[i]->wheel_motor) / chassis->ratio;
            linear_drive_v[i] = wheel_rpm * TWO_PI / 60.0f * chassis->wheel_radius * (float)wheel[i]->reverse;
        }
        /* 0.7071 为 45° 驱动方向投影系数，除以 2/4 为四轮平均 */
        chassis->vx_current = 0.70710678f * ( linear_drive_v[0] + linear_drive_v[1] + linear_drive_v[2] + linear_drive_v[3])/2;
        chassis->vy_current = 0.70710678f * (-linear_drive_v[0] + linear_drive_v[1] + linear_drive_v[2] - linear_drive_v[3])/2;

        chassis->omega_current = (-linear_drive_v[0] + linear_drive_v[1] - linear_drive_v[2] + linear_drive_v[3]) / (4.0f * chassis->wheelbase_radius);









}