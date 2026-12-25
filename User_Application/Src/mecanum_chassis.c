/* 包含头文件 ----------------------------------------------------------------*/
#include "../mecanum_chassis.h"
#include "../../User_Algorithm/user_coord.h"
#include "../../User_Algorithm/user_cf.h"
#include "../../Core/Inc/bsp.h"   /* chassis_rc_task / Chassis_Rc_Cb：注册底盘遥控任务用 */
#include <math.h>

#ifndef INV_SQRT2
#define INV_SQRT2 0.7071067811865475f
#endif

/* 常量定义 ------------------------------------------------------------------*/

// K：自转等效半径 = A + B（A 纵向半轴距，B 横向半轮距）
#define MECANUM_K(a, b)         ((a) + (b))

// 轮子半径、直径 (m)
#define MECANUM_WHEEL_RADIUS    (0.08575f)
#define MECANUM_WHEEL_DIAMETER  (2.0f * MECANUM_WHEEL_RADIUS)

// 车体总长、总宽 (m)：实际轮距 = 总尺寸 - 一个轮子直径
#define MECANUM_LENGTH          (0.55f - MECANUM_WHEEL_DIAMETER)
#define MECANUM_WIDTH           (0.42f - MECANUM_WHEEL_DIAMETER)
#define MECANUM_A               (MECANUM_LENGTH / 2.0f)
#define MECANUM_B               (MECANUM_WIDTH  / 2.0f)

// 轮子线速度 (m/s) -> 电机转子 rpm：v/r -> rad/s -> 轮子 rpm -> 转子 rpm
#define MECANUM_MPS_TO_RPM(v, ratio) \
    ((v) / MECANUM_WHEEL_RADIUS * 60.0f * INV_TWO_PI * (ratio))

// 单个轮子的平移分量：sign_vy 为 vy 的符号（fl/rr=-1，rl/fr=+1）
#define MECANUM_TRANS_SPEED(vx, vy, sign_vy) \
    (((vx) + (sign_vy) * (vy)) * INV_SQRT2)

// 单个轮子的合成速度（和速度）= 平移分量 + 自转分量
#define MECANUM_WHEEL_SPEED(trans, rot, sign_rot) \
    ((trans) + (sign_rot) * (rot))

// 功率估算用的母线电压 (V)
#define MECANUM_BUS_VOLTAGE     (24.0f)
// 底盘总功率上限 (W)：四个驱动电机总和
#define MECANUM_MAX_POWER       (80.0f)
// 单个电机最小功率上限 (W)
#define MECANUM_MIN_POWER       (10.0f)

/* 函数体 --------------------------------------------------------------------*/

/**
 * @brief 初始化麦轮底盘
 * @param chassis 底盘对象
 * @param ratio       减速比
 * @param max_speed   遥控器满量程对应的最大线速度 (m/s)
 * @param max_omega   遥控器满量程对应的最大自转角速度 (圈/秒)
 * @param fl_motor 左前轮电机（接口指针，传 (MOTOR_INTERFACE*)&motor 即可）
 * @param rl_motor 左后轮电机
 * @param rr_motor 右后轮电机
 * @param fr_motor 右前轮电机
 * @param fl_reverse 左前装配方向，正转为 1、反转为 -1
 * @param rl_reverse 左后装配方向
 * @param rr_reverse 右后装配方向
 * @param fr_reverse 右前装配方向
 * @note  A、B 由文件顶部 MECANUM_LENGTH / MECANUM_WIDTH 自动除以 2 得到
 */
void MecanumChassis_Init(MecanumChassisState* chassis,
    const float ratio,
    const float max_speed, const float max_omega,
    MOTOR_INTERFACE* fl_motor, MOTOR_INTERFACE* rl_motor,
    MOTOR_INTERFACE* rr_motor, MOTOR_INTERFACE* fr_motor,
    const int8_t fl_reverse, const int8_t rl_reverse,
    const int8_t rr_reverse, const int8_t fr_reverse) {

    // 机械参数与运行上限
    chassis->ratio       = ratio;
    chassis->max_speed   = max_speed;
    chassis->max_omega   = max_omega;
    chassis->power_limit = MECANUM_MAX_POWER;

    // 运行状态清零
    chassis->vx_target    = 0.0f;
    chassis->vy_target    = 0.0f;
    chassis->omega_target = 0.0f;
    chassis->power_now    = 0.0f;

    // 电机与装配方向
    chassis->wheel_fl.motor = fl_motor;
    chassis->wheel_rl.motor = rl_motor;
    chassis->wheel_rr.motor = rr_motor;
    chassis->wheel_fr.motor = fr_motor;

    chassis->wheel_fl.reverse = fl_reverse;
    chassis->wheel_rl.reverse = rl_reverse;
    chassis->wheel_rr.reverse = rr_reverse;
    chassis->wheel_fr.reverse = fr_reverse;

    /* 底盘遥控周期任务：5 ms 一次（首次延时 10 ms）。
     * 和其它模块的 init 一样，任务在 init 里注册并启动，main.c 不再单独写注册代码。 */
    SysTick_InitTask(&chassis_rc_task, NULL, 10, 5, Task_REPEAT, Chassis_Rc_Cb);
    SysTick_StartTask(&chassis_rc_task);
}

/**
 * @brief 逆解：底盘期望速度 -> 四个轮子线速度
 * @param chassis 底盘对象
 * @param vx 前后速度 (m/s)，向前为正
 * @param vy 左右速度 (m/s)，向左为正
 * @param omega 自转转速 (圈/秒)，逆时针为正
 * @note  omega 乘 2π 换成 rad/s 参与计算
 */
void MecanumChassis_Kinematics(MecanumChassisState* chassis, const float vx, const float vy, const float omega) {
    // 先按最大线速度限制平移，保持方向不变
    float target_vx = vx;
    float target_vy = vy;
    const float mag = sqrtf(target_vx * target_vx + target_vy * target_vy);
    if (mag > chassis->max_speed) {
        const float scale = chassis->max_speed / mag;
        target_vx *= scale;
        target_vy *= scale;
    }

    // 再限制自转命令
    float target_omega = omega;
    if (target_omega >  chassis->max_omega) target_omega =  chassis->max_omega;
    if (target_omega < -chassis->max_omega) target_omega = -chassis->max_omega;

    const float K = MECANUM_K(MECANUM_A, MECANUM_B);
    const float rotation_gain = TWO_PI * K * INV_SQRT2;  // omega(圈/秒) -> 单轮线速度分量(m/s)
    float t[4] = {
        MECANUM_TRANS_SPEED(target_vx, target_vy, -1.0f),  // fl
        MECANUM_TRANS_SPEED(target_vx, target_vy,  1.0f),  // rl
        MECANUM_TRANS_SPEED(target_vx, target_vy, -1.0f),  // rr
        MECANUM_TRANS_SPEED(target_vx, target_vy,  1.0f)   // fr
    };
    const float sign[4] = {-1.0f, -1.0f, 1.0f, 1.0f};

    // 轮速上限：纯平移满量程时单轮线速度 = max_speed / √2
    const float wheel_limit = chassis->max_speed * INV_SQRT2;

    // 斜向平移：四个轮子的平移“和速度”可能超过轮速上限，先等比缩放平移分量
    float trans_max = 0.0f;
    for (int i = 0; i < 4; i++) {
        const float v = fabsf(t[i]);
        if (v > trans_max) trans_max = v;
    }
    if (trans_max > wheel_limit) {
        const float scale = wheel_limit / trans_max;
        target_vx *= scale;
        target_vy *= scale;
        t[0] = MECANUM_TRANS_SPEED(target_vx, target_vy, -1.0f);
        t[1] = MECANUM_TRANS_SPEED(target_vx, target_vy,  1.0f);
        t[2] = MECANUM_TRANS_SPEED(target_vx, target_vy, -1.0f);
        t[3] = MECANUM_TRANS_SPEED(target_vx, target_vy,  1.0f);
    }

    float rot_wheel = target_omega * rotation_gain;
    float lower = -1e9f;
    float upper =  1e9f;

    for (int i = 0; i < 4; i++) {
        if (sign[i] > 0.0f) {
            if (-wheel_limit - t[i] > lower) lower = -wheel_limit - t[i];
            if ( wheel_limit - t[i] < upper) upper =  wheel_limit - t[i];
        } else {
            if (t[i] - wheel_limit > lower) lower = t[i] - wheel_limit;
            if (t[i] + wheel_limit < upper) upper = t[i] + wheel_limit;
        }
    }

    // 平移限速后的舍入误差不能引入自转。
    if (lower > 0.0f) lower = 0.0f;
    if (upper < 0.0f) upper = 0.0f;
    if (rot_wheel < lower) rot_wheel = lower;
    if (rot_wheel > upper) rot_wheel = upper;

    target_omega = rot_wheel / rotation_gain;

    chassis->vx_target    = target_vx;
    chassis->vy_target    = target_vy;
    chassis->omega_target = target_omega;

    // 系数表 (vx, vy, omega·K)：fl(+, -, -)  rl(+, +, -)  rr(+, -, +)  fr(+, +, +)
    chassis->wheel_fl.speed_target = MECANUM_WHEEL_SPEED(t[0], rot_wheel, sign[0]);
    chassis->wheel_rl.speed_target = MECANUM_WHEEL_SPEED(t[1], rot_wheel, sign[1]);
    chassis->wheel_rr.speed_target = MECANUM_WHEEL_SPEED(t[2], rot_wheel, sign[2]);
    chassis->wheel_fr.speed_target = MECANUM_WHEEL_SPEED(t[3], rot_wheel, sign[3]);
}

/**
 * @brief 正解：四轮电机反馈 -> 底盘实际速度
 * @param chassis  底盘对象
 * @param velocity 输出：vx/vy (m/s)、omega (圈/秒)
 * @note  逆解矩阵为正交矩阵的缩放形式，正解用其转置：
 *        [fl, rl, rr, fr] 对应 (vx,vy,rot) 系数表取转置
 */
void MecanumChassis_Forward_Kinematics(MecanumChassisState* chassis, MecanumChassisVelocity* velocity) {
    MecanumWheel* wheels[MECANUM_WHEEL_NUM] = {
        &chassis->wheel_fl, &chassis->wheel_rl,
        &chassis->wheel_rr, &chassis->wheel_fr
    };

    // 电机反馈是转子 rpm，先换回轮子线速度（乘装配方向修正）
    float wheel_speed[MECANUM_WHEEL_NUM];
    for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
        const float rotor_rpm = wheels[i]->motor->Get_Motor_Speed(wheels[i]->motor);
        const float wheel_rps = rotor_rpm / chassis->ratio * (float)wheels[i]->reverse;
        wheel_speed[i] = wheel_rps * TWO_PI * MECANUM_WHEEL_RADIUS;
    }

    // 正解增益：1/√2 × 1/2 = √2/4
    const float gain = INV_SQRT2 * 0.5f;
    velocity->vx = (wheel_speed[0] + wheel_speed[1] + wheel_speed[2] + wheel_speed[3]) * gain;
    velocity->vy = (-wheel_speed[0] + wheel_speed[1] - wheel_speed[2] + wheel_speed[3]) * gain;

    const float rotation = (-wheel_speed[0] - wheel_speed[1] + wheel_speed[2] + wheel_speed[3]) * gain;
    const float K = MECANUM_K(MECANUM_A, MECANUM_B);
    velocity->omega = rotation / (TWO_PI * K);
}

/**
 * @brief 初始化底盘互补滤波器
* @param filter         底盘速度估计器结构体指针
* @param time_constant  互补滤波时间常数 单位：秒
* @param dt             采样周期 单位：秒
 */
void ChassisFilter_Init(ChassisFilter* filter, float time_constant, float dt) {
    CF_Init(&filter->cf, time_constant, dt);
    filter->dt = dt;

    filter->gyro_z      = 0.0f;
    filter->fk_vx       = 0.0f;
    filter->fk_vy       = 0.0f;
    filter->fk_omega    = 0.0f;
    filter->omega_fused = 0.0f;
    filter->gyro_angle  = 0.0f;
    filter->fk_angle    = 0.0f;
    filter->yaw_fused   = 0.0f;
}

/**
 * @brief 更新融合结果：陀螺仪（高频）+ 底盘正解（低频）
* @param filter       底盘速度估计器结构体指针
* @param chassis      麦轮底盘状态结构体指针
* @param gyro_z_rad_s 陀螺仪 Z 轴角速度 (rad/s)
 * @note  角速度用「α×陀螺仪 + (1-α)×正解」；
 *        航向角先对两路积分，再用 CF_Update 做角度互补滤波。
 */
void ChassisFilter_Update(ChassisFilter* filter,
    MecanumChassisState* chassis, float gyro_z_rad_s) {

    MecanumChassisVelocity velocity;
    MecanumChassis_Forward_Kinematics(chassis, &velocity);

    filter->gyro_z   = gyro_z_rad_s;
    filter->fk_vx    = velocity.vx;
    filter->fk_vy    = velocity.vy;
    filter->fk_omega = velocity.omega * TWO_PI;  // 圈/秒 -> rad/s

    filter->omega_fused = filter->cf.alpha * filter->gyro_z
                        + (1.0f - filter->cf.alpha) * filter->fk_omega;

    filter->gyro_angle += filter->gyro_z * filter->dt;
    filter->fk_angle   += filter->fk_omega * filter->dt;
    filter->yaw_fused   = CF_Update(&filter->cf, filter->fk_angle, filter->gyro_angle);
}

/**
 * @brief 设定电机转速：把四个轮子的目标线速度换算成转子 rpm 并下发
 * @param chassis 底盘对象
 * @note  换算用宏 MECANUM_WHEEL_RADIUS 与 chassis 里保存的 ratio
 */
void MecanumChassis_Set_Motor_Target(MecanumChassisState* chassis) {
    MecanumWheel* wheels[MECANUM_WHEEL_NUM] = {
        &chassis->wheel_fl, &chassis->wheel_rl,
        &chassis->wheel_rr, &chassis->wheel_fr
    };

    for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
        // m/s -> 转子 rpm，再乘装配方向
        const float rpm = MECANUM_MPS_TO_RPM(wheels[i]->speed_target, chassis->ratio)
                        * (float)wheels[i]->reverse;

        wheels[i]->motor->Set_Motor_State(wheels[i]->motor, rpm);
    }
}

/**
 * @brief 功率分配：按上一拍功耗占比，把 total_power_limit 分给四个电机
 * @param chassis 底盘对象
 */
void MecanumChassis_Power_Allocate(MecanumChassisState* chassis) {
    MecanumWheel* wheels[MECANUM_WHEEL_NUM] = {
        &chassis->wheel_fl, &chassis->wheel_rl,
        &chassis->wheel_rr, &chassis->wheel_fr
    };

    float powers[MECANUM_WHEEL_NUM];
    float power_sum = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
        powers[i] = fabsf(wheels[i]->motor->Get_Motor_Current(wheels[i]->motor))
                  * MECANUM_BUS_VOLTAGE * 0.001f;
        power_sum += powers[i];
    }
    chassis->power_now = power_sum;

    float share[MECANUM_WHEEL_NUM];
    if (power_sum > chassis->power_limit) {
        const float scale = chassis->power_limit / power_sum;
        for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
            share[i] = powers[i] * scale;
        }
    } else {
        const float base = (chassis->power_limit - power_sum) * 0.25f;
        for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
            share[i] = powers[i] + base;
        }
    }

    for (int i = 0; i < MECANUM_WHEEL_NUM; i++) {
        float limit = share[i];
        if (limit < MECANUM_MIN_POWER) {
            limit = MECANUM_MIN_POWER;
        }
        wheels[i]->motor->Set_Power_Limit(wheels[i]->motor, limit);
    }
}
