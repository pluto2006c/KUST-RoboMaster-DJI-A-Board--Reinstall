/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_arm.h"

/* 私有类型定义 --------------------------------------------------------------*/
typedef struct {
    USER_SERVO_DRIVES *servo;
    USER_ARM_RC_CHANNEL     channel;
    int8_t             reverse;
    float              angle_target;
    uint8_t            is_centered;
} ARM_SERVO_CONTROL;

/* 私有变量 ------------------------------------------------------------------*/
static ARM_SERVO_CONTROL   arm_servos[ARM_MAX_SERVOS];
static uint8_t             arm_servo_count = 0;
static DBUS_DRIVES        *arm_dbus = NULL;
static const RC_MODE_DRIVE *arm_rc_mode = NULL;
static SysTick_Task        arm_task = {0};
static uint32_t            arm_last_frame = 0;
static uint16_t            arm_time_count = 0;

/* 私有函数声明 --------------------------------------------------------------*/
static int16_t arm_rc_read(const DBUS_DRIVES *dbus, USER_ARM_RC_CHANNEL channel);
static void    arm_servo_rc(ARM_SERVO_CONTROL *control, const DBUS_DRIVES *dbus, float dt_s);
static void    arm_servo_slew(ARM_SERVO_CONTROL *control, float dt_s);
static void    arm_handler(void *arg);

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 读取遥控器指定通道的数据
* @return 通道数据 (-660 ~ 660)，非法通道返回 0
*/
static int16_t arm_rc_read(const DBUS_DRIVES *dbus, const USER_ARM_RC_CHANNEL channel) {
    if (dbus == NULL) return 0;

    switch (channel) {
        case USER_ARM_RC_CH0:  return dbus->ch0;
        case USER_ARM_RC_CH1:  return dbus->ch1;
        case USER_ARM_RC_CH2:  return dbus->ch2;
        case USER_ARM_RC_CH3:  return dbus->ch3;
        case USER_ARM_RC_ROLL: return dbus->roll;
        default:          return 0;
    }
}

/**
* @brief 按摇杆偏转量累加目标角度
* @param control 内部舵机控制参数指针
* @param dbus    遥控器数据源
* @param dt_s    控制周期 单位：秒
*/
static void arm_servo_rc(ARM_SERVO_CONTROL *control, const DBUS_DRIVES *dbus, const float dt_s) {
    const int16_t rc = arm_rc_read(dbus, control->channel);

    if (!control->is_centered) {
        if (rc <= -30 || rc >= 30) return;
        control->is_centered = 1;
    }

    if (rc <= -30 || rc >= 30) {
        int16_t value = (int16_t)(rc * control->reverse);
        if (value > 660) value = 660;
        if (value < -660) value = -660;

        const float ratio = (float)value / 660.0f;
        control->angle_target += ratio * 120.0f * dt_s;

        USER_SERVO_DRIVES *servo = control->servo;
        if (control->angle_target < servo->angle_min) control->angle_target = servo->angle_min;
        if (control->angle_target > servo->angle_max) control->angle_target = servo->angle_max;
    }
}

/**
* @brief 舵机角度按最大角速度逼近目标角度
* @param control 内部舵机控制参数指针
* @param dt_s    控制周期 单位：秒
*/
static void arm_servo_slew(ARM_SERVO_CONTROL *control, const float dt_s) {
    USER_SERVO_DRIVES *servo = control->servo;
    const float current = servo->current_angle;
    float delta = control->angle_target - current;
    const float max_step = 120.0f * dt_s;

    if (delta > max_step)       delta = max_step;
    else if (delta < -max_step) delta = -max_step;
    if (delta == 0.0f) return;

    servo->Set_Angle(servo, current + delta);
}

/**
* @brief 机械臂周期控制任务
* @param arg 未使用（所有已注册舵机保存在模块内表中）
*/
static void arm_handler(void *arg) {
    (void)arg;
    if (arm_servo_count == 0 || arm_dbus == NULL) return;

    const float dt_s = (float)10U * 0.001f;

    if (arm_dbus->frame_count != arm_last_frame) {
        arm_last_frame = arm_dbus->frame_count;
        arm_time_count = 0;
    } else if (arm_time_count < 60U) {
        arm_time_count += 10U;
    }

    /* 非机械臂档：停止跟随并清除回中标志，回到机械臂档后必须重新回中 */
    if (arm_rc_mode != NULL && RC_Mode_Get(arm_rc_mode) != RC_MODE_ARM) {
        for (uint8_t i = 0; i < arm_servo_count; i++) {
            ARM_SERVO_CONTROL *control = &arm_servos[i];
            control->is_centered = 0;
            control->angle_target = control->servo->current_angle;
        }
        return;
    }

    /* 遥控器丢帧：冻结在当前位置，恢复后必须重新回中 */
    if (arm_time_count >= 60U) {
        for (uint8_t i = 0; i < arm_servo_count; i++) {
            ARM_SERVO_CONTROL *control = &arm_servos[i];
            control->is_centered = 0;
            control->angle_target = control->servo->current_angle;
        }
        return;
    }

    /* 右拨杆拨到下档：所有舵机回到行程最小角度 */
    const uint8_t is_return_to_min = (arm_dbus->sw2 == RC_SWITCH_DOWN);

    for (uint8_t i = 0; i < arm_servo_count; i++) {
        ARM_SERVO_CONTROL *control = &arm_servos[i];

        if (is_return_to_min) {
            control->is_centered = 0;
            control->angle_target = control->servo->angle_min;
        } else {
            arm_servo_rc(control, arm_dbus, dt_s);
        }

        arm_servo_slew(control, dt_s);
    }
}

/**
* @brief 把一个已初始化的机械臂舵机接入机械臂遥控控制
* @param servo   已调用 user_servo_init() 初始化好的舵机实例
* @param channel 控制的遥控器通道
* @param reverse 摇杆方向：1 正向，-1 反向
* @param dbus    遥控器数据源
* @param rc_mode 遥控器模式驱动，传 NULL 表示始终响应
*/
void ARM_Servo_Init(USER_SERVO_DRIVES *servo, const USER_ARM_RC_CHANNEL channel,
                    const int8_t reverse, DBUS_DRIVES *dbus,
                    const RC_MODE_DRIVE *rc_mode) {
    if (servo == NULL || dbus == NULL || channel > USER_ARM_RC_ROLL) return;

    /* 重复初始化同一个舵机时只更新参数，不重复占用表项 */
    for (uint8_t i = 0; i < arm_servo_count; i++) {
        if (arm_servos[i].servo == servo) {
            arm_servos[i].channel = channel;
            arm_servos[i].reverse = (reverse >= 0) ? 1 : -1;
            arm_servos[i].angle_target = servo->current_angle;
            arm_servos[i].is_centered = 0;
            arm_dbus = dbus;
            arm_rc_mode = rc_mode;
            return;
        }
    }

    if (arm_servo_count >= ARM_MAX_SERVOS) return;

    ARM_SERVO_CONTROL *control = &arm_servos[arm_servo_count++];
    control->servo = servo;
    control->channel = channel;
    control->reverse = (reverse >= 0) ? 1 : -1;
    control->angle_target = servo->current_angle;
    control->is_centered = 0;

    arm_dbus = dbus;
    arm_rc_mode = rc_mode;

    /* 首个舵机注册时自动注册周期任务，后续舵机共用该任务 */
    if (arm_servo_count == 1) {
        arm_last_frame = dbus->frame_count;
        arm_time_count = 0;
        SysTick_InitTask(&arm_task, NULL, 0, 10U,
                         Task_REPEAT, arm_handler);
        SysTick_StartTask(&arm_task);
    }
}
