/* 包含头文件 ----------------------------------------------------------------*/
#include "../../User_Application/ARM.h"
#include <math.h>
#include "bsp.h"

/* 私有函数声明 --------------------------------------------------------------*/
static ARM_JOINT_DRIVE *arm_joint(ARM_DRIVE *arm, ARM_JOINT joint);
static float    arm_clamp( float value,  float min,  float max);
static void     arm_pulse_output(PWM_DRIVES *pwm, uint16_t pulse);
static int16_t  arm_rc_read(const DBUS_DRIVES *dbus, ARM_RC_CHANNEL channel);
static void     arm_rc_jog(ARM_JOINT_DRIVE *joint, int16_t rc, float dt_s);
static void     arm_joint_slew(ARM_JOINT_DRIVE *joint, float dt_s);
static void     arm_joint_output(ARM_JOINT_DRIVE *joint);
static void     arm_joint_stop(ARM_JOINT_DRIVE *joint);
static uint8_t  arm_joint_velocity(ARM_JOINT_DRIVE *joint, int16_t rc, float dt_s);
static void     arm_joint_init(ARM_JOINT_DRIVE *joint, TIM_HandleTypeDef *htim,
                               uint32_t channel, uint32_t clock, ARM_RC_CHANNEL rc_channel);
static uint8_t  arm_joint_update(ARM_JOINT_DRIVE *joint, const DBUS_DRIVES *dbus,
                                 float dt_s, uint8_t is_return_to_mid);
static void     arm_rc_update_joint(ARM_JOINT_DRIVE *joint, const DBUS_DRIVES *dbus, float dt_s);
static void     arm_joint_move_to(ARM_JOINT_DRIVE *joint, float target);

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 机械臂周期处理函数（SysTick 任务回调，直接注册给 SysTick_InitTask）
* @param arg 机械臂驱动结构体指针（SysTick_Callback 的签名是 void (*)(void *)）
* @note  检测遥控器新帧 → 机械臂模式下按模式输出 PWM；
*        底盘模式下速度模式立即停转、位置模式保持；
*        超过 60ms 没有新帧则进入 FAULT：
*          速度模式强制输出中位脉宽（停转），位置模式保持最后脉宽
*/
void ARM_Handler(void *arg) {
    ARM_DRIVE *arm = (ARM_DRIVE *)arg;
    ARM_JOINT_DRIVE *lower = &arm->lower;
    ARM_JOINT_DRIVE *upper = &arm->upper;

    uint8_t is_arm_mode = 0;
    const float dt_s = (float)arm->task->period * 0.001f;

    if (arm->dbus != NULL && arm->dbus->frame_count != arm->last_frame) {
        arm->last_frame = arm->dbus->frame_count;
        arm->time_count = 0;
    } else if (arm->dbus != NULL && arm->time_count < 60) {
        arm->time_count += (uint16_t)arm->task->period;
    }

    if (arm->rc_mode == NULL) {
        is_arm_mode = 1;
    } else if (RC_Mode_Get(arm->rc_mode) == RC_MODE_ARM) {
        is_arm_mode = 1;
    } else {
        is_arm_mode = 0;
    }

    if (!is_arm_mode) {
        /* 底盘模式：摇杆归底盘使用，连续旋转舵机必须停转，位置舵机保持最后位置 */
        lower->is_centered = 0;
        if (lower->mode == ARM_MODE_VELOCITY) arm_joint_stop(lower);

        upper->is_centered = 0;
        if (upper->mode == ARM_MODE_VELOCITY) arm_joint_stop(upper);

        arm->state = ARM_STATE_IDLE;
        return;
    }

    /* 丢帧判定必须放在输出之前：断遥控后连续旋转舵机不能保持最后转速 */
    if (arm->dbus != NULL && arm->time_count >= 60) {
        if (lower->mode == ARM_MODE_VELOCITY) arm_joint_stop(lower);
        lower->angle_target = lower->angle;   /* 位置模式立即冻结在当前位置 */
        lower->is_centered = 0;               /* 恢复后必须重新回中 */

        if (upper->mode == ARM_MODE_VELOCITY) arm_joint_stop(upper);
        upper->angle_target = upper->angle;
        upper->is_centered = 0;

        arm->state = ARM_STATE_FAULT;
        return;
    }

    /* 每个控制周期都按摇杆偏转量累加目标角度：推杆匀速转，松手停在原地 */
    const uint8_t is_return_to_mid =
        (arm->dbus != NULL && arm->dbus->sw2 == RC_SWITCH_DOWN);

    if (is_return_to_mid) {
        lower->is_centered = 0;
        upper->is_centered = 0;
        ARM_Move_To_Min(arm);
    } else {
        ARM_RC_Update(arm);
    }

    /* 两个关节分别推进：速度模式按摇杆给转速，位置模式按角速度上限逼近目标 */
    uint8_t is_moving = 0;
    if (arm_joint_update(lower, arm->dbus, dt_s, is_return_to_mid)) is_moving = 1;
    if (arm_joint_update(upper, arm->dbus, dt_s, is_return_to_mid)) is_moving = 1;

    if (is_moving) {
        arm->state = ARM_STATE_MOVING;
    } else {
        arm->state = ARM_STATE_IDLE;
    }
}

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 按关节编号取关节指针
* @param arm   机械臂驱动结构体指针
* @param joint 关节编号
* @return 关节指针，编号非法返回 NULL
*/
static ARM_JOINT_DRIVE *arm_joint(ARM_DRIVE *arm, const ARM_JOINT joint) {
    if (joint == ARM_JOINT_LOWER) return &arm->lower;
    if (joint == ARM_JOINT_UPPER) return &arm->upper;
    return NULL;
}

/**
* @brief 浮点限幅
* @param value 输入值
* @param min   下限
* @param max   上限
* @return 限幅后的值
*/
static float arm_clamp(const float value, const float min, const float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
* @brief 将脉宽写入 PWM 比较寄存器
* @param pwm   舵机 PWM 驱动
* @param pulse 脉宽 单位：us
* @note  用自动重装载值换算占空比，不依赖 PWM_Init 缓存的 frequency，
*        避免频率缓存与实际 ARR 不一致时算出错误占空比（PWM_Set_Duty 不做限幅）
*/
static void arm_pulse_output(PWM_DRIVES *pwm, const uint16_t pulse) {
    const float period = (float)(pwm->htim->Instance->ARR + 1U);

    if (period <= 0.0f) return;

    PWM_Set_Duty(pwm, (float)pulse / period);
}

/**
* @brief 读取遥控器指定通道的数据
* @param dbus    遥控器驱动结构体指针
* @param channel 通道编号
* @return 通道数据 (-660 ~ 660)，通道非法或数据源为空时返回 0
*/
static int16_t arm_rc_read(const DBUS_DRIVES *dbus, const ARM_RC_CHANNEL channel) {
    if (dbus == NULL) return 0;

    switch (channel) {
        case ARM_RC_CH0:  return dbus->ch0;
        case ARM_RC_CH1:  return dbus->ch1;
        case ARM_RC_CH2:  return dbus->ch2;
        case ARM_RC_CH3:  return dbus->ch3;
        case ARM_RC_ROLL: return dbus->roll;
        default:          return 0;
    }
}

/**
* @brief 按摇杆偏转量累加关节目标角度（位置模式）
* @param joint 关节驱动结构体指针
* @param rc    摇杆通道数据 (-660 ~ 660)
* @param dt_s  控制周期 单位：秒
* @note  增量映射：摇杆偏多少就按多快的速度往目标角度上加，松手（回到中位死区）
*        就地停住。不能用"摇杆绝对位置 = 绝对角度"：遥控器摇杆是自动回中的，
*        松手后目标角度会立刻变回中位 180 度，机械臂就会自己转回上电位置
*/
static void arm_rc_jog(ARM_JOINT_DRIVE *joint, const int16_t rc, const float dt_s) {
    if (rc <= -30 || rc >= 30) {
        int16_t value = (int16_t)(rc * joint->reverse);
        if (value > 660) value = 660;
        if (value < -660) value = -660;

        const float ratio = (float)value / 660.0f;                              /* -1.0 ~ 1.0 */
        joint->angle_target += ratio * 120.0f * dt_s;                           /* 满杆 120 度/秒 */
        joint->angle_target = arm_clamp(joint->angle_target,
                                        joint->angle_min, joint->angle_max);
    }
}

/**
* @brief 关节角度单步逼近目标值（位置模式）
* @param joint 关节驱动结构体指针
* @param dt_s  控制周期 单位：秒
* @note  按 120 度/秒限制角速度，避免舵机突变造成电流冲击与机械冲击
*/
static void arm_joint_slew(ARM_JOINT_DRIVE *joint, const float dt_s) {
    const float max_step = 120.0f * dt_s;
    float delta = joint->angle_target - joint->angle;

    if (delta > max_step)       delta = max_step;
    else if (delta < -max_step) delta = -max_step;

    joint->angle = arm_clamp(joint->angle + delta, joint->angle_min, joint->angle_max);
}

/**
* @brief 刷新单个关节的 PWM 输出（位置模式：由 angle 换算脉宽）
* @param joint 关节驱动结构体指针
*/
static void arm_joint_output(ARM_JOINT_DRIVE *joint) {
    float pulse = 500.0f + joint->angle * 2000.0f / 360.0f + 0.5f;

    if (pulse < (float)joint->pulse_min) pulse = (float)joint->pulse_min;
    if (pulse > (float)joint->pulse_max) pulse = (float)joint->pulse_max;

    joint->pulse = (uint16_t)pulse;
    arm_pulse_output(&joint->pwm, joint->pulse);
}

/**
* @brief 输出中位脉宽（连续旋转舵机停转；位置型舵机回 150 度）
* @param joint 关节驱动结构体指针
* @note  仅速度模式使用；KSMA-03X 位置舵机请走位置模式
*/
static void arm_joint_stop(ARM_JOINT_DRIVE *joint) {
    float pulse = 1500.0f;

    if (pulse < (float)joint->pulse_min) pulse = (float)joint->pulse_min;
    if (pulse > (float)joint->pulse_max) pulse = (float)joint->pulse_max;

    joint->pulse = (uint16_t)pulse;
    arm_pulse_output(&joint->pwm, joint->pulse);
}

/**
* @brief 速度模式：摇杆位置 -> 转速 -> 脉宽（连续旋转舵机）
* @param joint 关节驱动结构体指针
* @param rc    摇杆通道数据 (-660 ~ 660)
* @param dt_s  控制周期 单位：秒
* @return 1 正在转动，0 已停转
*/
static uint8_t arm_joint_velocity(ARM_JOINT_DRIVE *joint, const int16_t rc, const float dt_s) {
    float speed = 0.0f;

    if (rc <= -30 || rc >= 30) {
        speed = (float)(rc * joint->reverse) / 660.0f;                          /* -1.0 ~ 1.0 */
        speed = arm_clamp(speed, -1.0f, 1.0f);
    }

    joint->angle += speed * 120.0f * dt_s;
    joint->angle_target = joint->angle;

    joint->pulse = (uint16_t)(arm_clamp(1500.0f + speed * 500.0f,
                                        (float)joint->pulse_min, (float)joint->pulse_max) + 0.5f);
    arm_pulse_output(&joint->pwm, joint->pulse);

    if (speed != 0.0f) return 1;
    return 0;
}

/**
* @brief 初始化单个关节
* @param joint      关节驱动结构体指针
* @param htim       舵机 PWM 定时器句柄
* @param channel    PWM 通道
* @param clock      定时器时钟频率 (Hz)
* @param rc_channel 映射的遥控器通道
*/
static void arm_joint_init(ARM_JOINT_DRIVE *joint, TIM_HandleTypeDef *htim,
                           const uint32_t channel, const uint32_t clock, const ARM_RC_CHANNEL rc_channel) {
    joint->channel = rc_channel;
    joint->reverse = 1;
    joint->mode = ARM_MODE_POSITION;    /* 360 度位置舵机：脉宽直接对应 0~360 度 */
    joint->angle_min = 0.0f;
    joint->angle_max = 360.0f;
    joint->angle = 180.0f;
    joint->angle_target = joint->angle;
    joint->pulse = (uint16_t)(500.0f + joint->angle * 2000.0f / 360.0f + 0.5f);
    joint->pulse_min = 500U;
    joint->pulse_max = 2500U;
    joint->is_centered = 0;             /* 位置模式：上电后摇杆先回中再响应，防止瞬间猛动 */

    PWM_Init(&joint->pwm, htim, channel, PWM_16BIT, clock);

    /* 先写占空比再开输出：避免开输出瞬间输出一帧 0us（CubeMX 里 Pulse 初值不一定是 1500） */
    arm_joint_output(joint);
    PWM_Start(&joint->pwm);
}

/**
* @brief 推进一个关节一个控制周期
* @param joint            关节驱动结构体指针
* @param dbus             遥控器驱动结构体指针
* @param dt_s             控制周期 单位：秒
* @param is_return_to_mid 是否处于回最低位流程
* @return 1 正在运动（需要继续刷新输出），0 已停住/未动
*/
static uint8_t arm_joint_update(ARM_JOINT_DRIVE *joint, const DBUS_DRIVES *dbus,
                                const float dt_s, const uint8_t is_return_to_mid) {
    if (joint->mode == ARM_MODE_VELOCITY) {
        if (is_return_to_mid) return 0;
        const int16_t rc = arm_rc_read(dbus, joint->channel);
        return arm_joint_velocity(joint, rc, dt_s);
    }

    const float angle_before = joint->angle;

    arm_joint_slew(joint, dt_s);
    /* 角度没变化就不重复写比较寄存器，减少 ISR 里的无效操作 */
    if (joint->angle != angle_before) arm_joint_output(joint);

    if (fabsf(joint->angle_target - joint->angle) > 0.5f) {
        return 1;
    }
    return 0;
}

/**
* @brief 按遥控器数据刷新单个关节的目标角度（仅位置模式）
* @param joint 关节驱动结构体指针
* @param dbus  遥控器驱动结构体指针
* @param dt_s  控制周期 单位：秒
*/
static void arm_rc_update_joint(ARM_JOINT_DRIVE *joint, const DBUS_DRIVES *dbus, const float dt_s) {
    if (joint->mode != ARM_MODE_POSITION) return;

    const int16_t rc = arm_rc_read(dbus, joint->channel);

    if (!joint->is_centered) {
        if (rc <= -30 || rc >= 30) return;
        joint->is_centered = 1;
    }

    arm_rc_jog(joint, rc, dt_s);
}

/**
* @brief 让单个关节朝目标角度运动（速度模式直接设角并停转）
* @param joint  关节驱动结构体指针
* @param target 目标角度 单位：度
*/
static void arm_joint_move_to(ARM_JOINT_DRIVE *joint, const float target) {
    joint->angle_target = target;

    if (joint->mode == ARM_MODE_VELOCITY) {
        joint->angle = target;
        arm_joint_stop(joint);
    }
}

/* 公共接口 ------------------------------------------------------------------*/

/**
* @brief 初始化机械臂驱动
* @param arm               机械臂驱动结构体指针
* @param htim              舵机 PWM 定时器句柄（TIM4）
* @param clock             定时器时钟频率 APB1_TIM_CLK (Hz)
* @param dbus              遥控器驱动结构体指针
* @param rc_mode           遥控器模式驱动，仅机械臂模式响应摇杆；传 NULL 表示始终响应
* @param task              SysTick 控制任务
* @param lower_pwm_channel 大臂舵机 PWM 通道（TIM4_CH3 / PD14）
* @param upper_pwm_channel 小臂舵机 PWM 通道（TIM4_CH4 / PD15）
* @note  定时器需已由 CubeMX 配置为 50Hz PWM、1 tick = 1us，两路舵机共用同一个定时器
*/
void ARM_Init(ARM_DRIVE *arm, TIM_HandleTypeDef *htim, const uint32_t clock, DBUS_DRIVES *dbus,
              const RC_MODE_DRIVE *rc_mode, SysTick_Task *task,
              const uint32_t lower_pwm_channel, const uint32_t upper_pwm_channel) {
    arm->state = ARM_STATE_IDLE;
    arm->dbus = dbus;
    arm->rc_mode = rc_mode;
    arm->task = task;
    arm->last_frame = 0;
    if (dbus != NULL) arm->last_frame = dbus->frame_count;
    arm->time_count = 0;

    /* 固定两个关节：大臂用左摇杆竖直 ch3，小臂用右摇杆竖直 ch1 */
    arm_joint_init(&arm->lower, htim, lower_pwm_channel, clock, ARM_RC_CH3);
    arm_joint_init(&arm->upper, htim, upper_pwm_channel, clock, ARM_RC_CH1);

    /* 周期任务注册放在 init 里：用函数参数 task/arm，多实例也能各自调度 */
    if (task != NULL) {
        SysTick_InitTask(task, arm, 0, 10, Task_REPEAT, ARM_Handler);
        SysTick_StartTask(task);
    }
}

/**
* @brief 设置关节控制模式
* @param arm   机械臂驱动结构体指针
* @param joint 关节编号
* @param mode  ARM_MODE_POSITION（360 度位置型，脉宽=角度）/ ARM_MODE_VELOCITY（仅 360 连续旋转舵机）
* @note  位置型：0.5~2.5ms 对应 0~360 度，脉宽就是目标角度；
*        连续型：脉宽是转速，只有那种舵机才需要 VELOCITY
*/
void ARM_Set_Mode(ARM_DRIVE *arm, const ARM_JOINT joint, const ARM_CONTROL_MODE mode) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL) return;

    joint_drive->mode = mode;
    joint_drive->angle_target = joint_drive->angle;

    /* 位置模式目标值与摇杆绝对位置挂钩，切入瞬间必须先回中，避免机械臂猛动 */
    if (mode == ARM_MODE_POSITION) {
        joint_drive->is_centered = 0;
    } else {
        joint_drive->is_centered = 1;
    }
}

/**
* @brief 设置关节对应的遥控器通道与方向
* @param arm     机械臂驱动结构体指针
* @param joint   关节编号
* @param channel 遥控器通道编号
* @param reverse 方向：1 正向，-1 反向（用于适配舵机安装方向）
*/
void ARM_Set_Channel(ARM_DRIVE *arm, const ARM_JOINT joint, const ARM_RC_CHANNEL channel, const int8_t reverse) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL || channel > ARM_RC_ROLL) return;

    joint_drive->channel = channel;

    if (reverse >= 0) {
        joint_drive->reverse = 1;
    } else {
        joint_drive->reverse = -1;
    }
}

/**
* @brief 设置关节行程
* @param arm       机械臂驱动结构体指针
* @param joint     关节编号
* @param angle_min 行程下限 单位：度
* @param angle_max 行程上限 单位：度
* @note  范围会被裁剪到 [0, 360] 内，防止舵机撞机械结构。
*        速度模式下限位基于指令累计角（开环估算），位置模式下限位就是绝对角度
*/
void ARM_Set_Limit(ARM_DRIVE *arm, const ARM_JOINT joint, float angle_min, float angle_max) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL) return;

    angle_min = arm_clamp(angle_min, 0.0f, 360.0f);
    angle_max = arm_clamp(angle_max, 0.0f, 360.0f);

    if (angle_min < angle_max) {
        joint_drive->angle_min = angle_min;
        joint_drive->angle_max = angle_max;
    } else {
        joint_drive->angle_min = angle_max;
        joint_drive->angle_max = angle_min;
    }

    joint_drive->angle_target = arm_clamp(joint_drive->angle_target,
                                          joint_drive->angle_min, joint_drive->angle_max);
    joint_drive->angle = arm_clamp(joint_drive->angle,
                                   joint_drive->angle_min, joint_drive->angle_max);
}

/**
* @brief 设置关节脉宽范围
* @param arm       机械臂驱动结构体指针
* @param joint     关节编号
* @param pulse_min 脉宽下限 单位：us
* @param pulse_max 脉宽上限 单位：us
* @note  脉宽会被裁剪到 [500, 2500] 内；位置模式下脉宽与角度一一对应，
*        因此同步把角度行程收进脉宽对应的角度范围，防止目标角度越过脉宽限制
*/
void ARM_Set_Pulse_Limit(ARM_DRIVE *arm, const ARM_JOINT joint, uint16_t pulse_min, uint16_t pulse_max) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL) return;

    if (pulse_min < 500U)  pulse_min = 500U;
    if (pulse_max > 2500U) pulse_max = 2500U;

    if (pulse_min > pulse_max) {
        const uint16_t temp = pulse_min;
        pulse_min = pulse_max;
        pulse_max = temp;
    }

    joint_drive->pulse_min = pulse_min;
    joint_drive->pulse_max = pulse_max;

    joint_drive->angle_min = ((float)pulse_min - 500.0f) * 360.0f / 2000.0f;
    joint_drive->angle_max = ((float)pulse_max - 500.0f) * 360.0f / 2000.0f;

    joint_drive->angle = arm_clamp(joint_drive->angle,
                                   joint_drive->angle_min, joint_drive->angle_max);
    joint_drive->angle_target = arm_clamp(joint_drive->angle_target,
                                          joint_drive->angle_min, joint_drive->angle_max);

    joint_drive->pulse = (uint16_t)(500.0f + joint_drive->angle * 2000.0f / 360.0f + 0.5f);
    arm_pulse_output(&joint_drive->pwm, joint_drive->pulse);
}

/**
* @brief 设置关节目标角度（仅位置模式有效）
* @param arm   机械臂驱动结构体指针
* @param joint 关节编号
* @param angle 目标角度 单位：度
* @note  角度按行程裁剪，实际输出由 ARM_Handler 按角速度上限逐步逼近；
*        速度模式没有绝对目标，该接口只记录数值不产生运动
*/
void ARM_Set_Angle(ARM_DRIVE *arm, const ARM_JOINT joint, const float angle) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL) return;

    joint_drive->angle_target = arm_clamp(angle, joint_drive->angle_min, joint_drive->angle_max);
}

/**
* @brief 直接设置关节舵机脉宽
* @param arm   机械臂驱动结构体指针
* @param joint 关节编号
* @param pulse 脉宽 单位：us
* @note  该接口跳过角度映射与角速度限制，用于舵机中位/方向标定，调用时注意机械安全；
*        脉宽仍会按该关节的 pulse_min/pulse_max 限幅
*/
void ARM_Set_Pulse(ARM_DRIVE *arm, const ARM_JOINT joint, const uint16_t pulse) {
    ARM_JOINT_DRIVE *joint_drive = arm_joint(arm, joint);
    if (joint_drive == NULL) return;

    joint_drive->pulse = (uint16_t)(arm_clamp((float)pulse,
                                              (float)joint_drive->pulse_min,
                                              (float)joint_drive->pulse_max) + 0.5f);
    joint_drive->angle = ((float)joint_drive->pulse - 500.0f) * 360.0f / 2000.0f;
    joint_drive->angle_target = joint_drive->angle;
    joint_drive->is_centered = 0;   /* 标定后要求摇杆重新回中，否则下一帧遥控会立刻覆盖标定值 */

    arm_pulse_output(&joint_drive->pwm, joint_drive->pulse);
}

/**
* @brief 两个关节回到行程中位
* @param arm 机械臂驱动结构体指针
*/
void ARM_Move_To_Mid(ARM_DRIVE *arm) {
    arm_joint_move_to(&arm->lower, 0.5f * (arm->lower.angle_min + arm->lower.angle_max));
    arm_joint_move_to(&arm->upper, 0.5f * (arm->upper.angle_min + arm->upper.angle_max));
}

/**
* @brief 两个关节回到行程最低位
* @param arm 机械臂驱动结构体指针
*/
void ARM_Move_To_Min(ARM_DRIVE *arm) {
    arm_joint_move_to(&arm->lower, arm->lower.angle_min);
    arm_joint_move_to(&arm->upper, arm->upper.angle_min);
}

/**
* @brief 按遥控器数据刷新关节目标角度（仅位置模式）
* @param arm 机械臂驱动结构体指针
* @note  安全互锁：切入机械臂模式后，摇杆必须先回中才接受控制，
*        避免切换瞬间机械臂跟着已经偏转的摇杆猛动；
*        每个控制周期都累加一次，摇杆偏转量决定转动速度，松手保持当前角度
*/
void ARM_RC_Update(ARM_DRIVE *arm) {
    if (arm->dbus == NULL) return;

    const float dt_s = (float)arm->task->period * 0.001f;

    arm_rc_update_joint(&arm->lower, arm->dbus, dt_s);
    arm_rc_update_joint(&arm->upper, arm->dbus, dt_s);
}
