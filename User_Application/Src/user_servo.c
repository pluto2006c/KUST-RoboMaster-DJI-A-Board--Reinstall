/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_servo.h"
#include "../rc_mode.h"
#include <string.h>

/* 私有函数 ------------------------------------------------------------------*/

/**
 * @brief 浮点限幅
 * @param value 输入值
 * @param min   下限
 * @param max   上限
 * @return 限幅后的值
 */
static float user_servo_clamp(const float value, const float min, const float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
 * @brief 角度换算为脉宽
 * @param servo 舵机驱动结构体指针
 * @param angle 角度 单位：度
 * @return 脉宽 单位：us（浮点，调用方按需四舍五入）
 * @note  角度范围 [angle_min, angle_max] 线性映射到 [pulse_min, pulse_max]；
 *        reverse < 0 时方向对调。
 */
static float user_servo_angle_to_pulse(const USER_SERVO_DRIVES *servo, const float angle) {
    const float angle_span = servo->angle_max - servo->angle_min;

    if (angle_span <= 0.0f) return (float)servo->pulse_min;

    const float value = user_servo_clamp(angle, servo->angle_min, servo->angle_max);
    float ratio = (value - servo->angle_min) / angle_span;

    if (servo->reverse < 0) ratio = 1.0f - ratio;

    float pulse = (float)servo->pulse_min
                + ratio * ((float)servo->pulse_max - (float)servo->pulse_min);

    pulse = user_servo_clamp(pulse, (float)servo->pulse_min, (float)servo->pulse_max);
    return pulse;
}

/**
 * @brief 脉宽换算为角度
 * @param servo 舵机驱动结构体指针
 * @param pulse 脉宽 单位：us
 * @return 角度 单位：度
 * @note  为 user_servo_angle_to_pulse 的逆运算
 */
static float user_servo_pulse_to_angle(const USER_SERVO_DRIVES *servo, const uint16_t pulse) {
    const float pulse_span = (float)servo->pulse_max - (float)servo->pulse_min;

    if (pulse_span <= 0.0f) return servo->angle_min;

    const float value = user_servo_clamp((float)pulse, (float)servo->pulse_min, (float)servo->pulse_max);
    float ratio = (value - (float)servo->pulse_min) / pulse_span;

    if (servo->reverse < 0) ratio = 1.0f - ratio;

    return servo->angle_min + ratio * (servo->angle_max - servo->angle_min);
}

/**
 * @brief 将脉宽写入 PWM 比较寄存器
 * @param servo 舵机驱动结构体指针
 * @param pulse 脉宽 单位：us
 */
static void user_servo_write_pulse(USER_SERVO_DRIVES *servo, uint16_t pulse) {
    if (servo == NULL || servo->pwm.htim == NULL) return;

    const float period = (float)(servo->pwm.htim->Instance->ARR + 1U);
    if (period <= 0.0f) return;

    if (pulse < servo->pulse_min) pulse = servo->pulse_min;
    if (pulse > servo->pulse_max) pulse = servo->pulse_max;

    servo->pulse = pulse;
    PWM_Set_Duty(&servo->pwm, (float)pulse / period);
}

/**
 * @brief 按当前角度刷新 PWM 输出
 * @param servo 舵机驱动结构体指针
 */
static void user_servo_output(USER_SERVO_DRIVES *servo) {
    servo->current_angle = user_servo_clamp(servo->current_angle,
                                            servo->angle_min, servo->angle_max);
    const float pulse = user_servo_angle_to_pulse(servo, servo->current_angle);
    user_servo_write_pulse(servo, (uint16_t)(pulse + 0.5f));
}

/**
 * @brief 手动档单步向上转动（右拨杆 0 档）
 * @param servo      舵机驱动结构体指针
 * @param step_angle 本次步进角度 单位：度
 * @note  到达 target_angle 后停住，不自动回起点
 */
static void user_servo_step_up(USER_SERVO_DRIVES *servo, const float step_angle) {
    float step = step_angle;

    if (step < 0.0f) step = 0.0f;

    servo->current_angle += step;
    if (servo->current_angle >= servo->target_angle) {
        servo->current_angle = servo->target_angle;
    }

    servo->current_angle = user_servo_clamp(servo->current_angle,
                                            servo->angle_min, servo->angle_max);
    servo->servo_state = USER_SERVO_IDLE;
    servo->wait_ms = 0;
    user_servo_output(servo);
}

/* 函数体 --------------------------------------------------------------------*/

/**
 * @brief 初始化舵机驱动
 * @param servo        舵机驱动结构体指针
 * @param htim         定时器句柄（TIM4）
 * @param clock        定时器时钟频率（TIM4_CLK，由调用方传入，驱动不按 htim 反推）
 * @param channel      PWM 通道
 * @param pulse_min    脉宽下限 单位：us（对应 angle_min）
 * @param pulse_max    脉宽上限 单位：us（对应 angle_max）
 * @param angle_min    角度下限 单位：度
 * @param angle_max    角度上限 单位：度
 * @param initial_angle 上电初始角度 单位：度
 * @param target_angle  默认目标角度 单位：度
 * @param reverse       方向：1 正向，-1 反向
 * @param dbus          遥控器数据源（左右拨杆档位判断），无则传 NULL
 * @note  只负责舵机硬件与量程初始化；周期任务由调用者按需自行注册
 *        先写占空比再开输出，避免开输出瞬间打出一帧 0us 脉宽
 */
void user_servo_init(USER_SERVO_DRIVES *servo,
                     TIM_HandleTypeDef *htim,
                     const uint32_t clock,
                     const uint32_t channel,
                     uint16_t pulse_min,
                     uint16_t pulse_max,
                     float angle_min,
                     float angle_max,
                     const float initial_angle,
                     const float target_angle,
                     const int8_t reverse,
                     DBUS_DRIVES *dbus) {
    memset(servo, 0, sizeof(USER_SERVO_DRIVES));
    if (pulse_min < 400U)  pulse_min = 400U;
    if (pulse_max > 2600U) pulse_max = 2600U;
    if (pulse_min > pulse_max) {
        const uint16_t temp = pulse_min;
        pulse_min = pulse_max;
        pulse_max = temp;
    }

    if (angle_min > angle_max) {
        const float temp = angle_min;
        angle_min = angle_max;
        angle_max = temp;
    }

    servo->dbus = dbus;
    servo->channel = channel;
    servo->clock = clock;
    servo->pulse_min = pulse_min;
    servo->pulse_max = pulse_max;
    servo->angle_min = angle_min;
    servo->angle_max = angle_max;
    servo->reverse = (reverse >= 0) ? 1 : -1;

    servo->servo_state = USER_SERVO_IDLE;
    servo->speed_limit = 15.0f;
    servo->wait_ms = 0;
    servo->manual_elapsed_ms = 0;
    servo->auto_elapsed_ms = 0;

    /* 绑定 SERVO_INTERFACE 函数指针 */
    servo->Set_Angle = user_servo_set_angle;
    servo->Set_Pulse = user_servo_set_pulse;
    servo->Set_State = user_servo_set_state;
    servo->Stop = user_servo_stop;
    servo->Get_Angle = user_servo_get_angle;
    servo->Get_Pulse = user_servo_get_pulse;

    servo->current_angle = user_servo_clamp(initial_angle, servo->angle_min, servo->angle_max);
    servo->home_angle = servo->current_angle;
    servo->target_angle = user_servo_clamp(target_angle, servo->angle_min, servo->angle_max);
    servo->pulse = (uint16_t)(user_servo_angle_to_pulse(servo, servo->current_angle) + 0.5f);

    PWM_Init(&servo->pwm, htim, (uint32_t)channel, PWM_16BIT, clock);
    user_servo_output(servo);
    PWM_Start(&servo->pwm);
}

/**
 * @brief 直接设置角度
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 * @param angle     目标角度 单位：度
 */
void user_servo_set_angle(void *servo_ptr, const float angle) {
    USER_SERVO_DRIVES *servo = (USER_SERVO_DRIVES *)servo_ptr;
    if (servo == NULL) return;

    const float clamped = user_servo_clamp(angle, servo->angle_min, servo->angle_max);
    servo->current_angle = clamped;
    servo->target_angle = clamped;
    servo->servo_state = USER_SERVO_IDLE;
    servo->wait_ms = 0;
    user_servo_output(servo);
}

/**
 * @brief 直接按脉宽输出
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 * @param pulse     脉宽 单位：us
 */
void user_servo_set_pulse(void *servo_ptr, const uint16_t pulse) {
    USER_SERVO_DRIVES *servo = (USER_SERVO_DRIVES *)servo_ptr;
    if (servo == NULL) return;

    user_servo_write_pulse(servo, pulse);
    servo->current_angle = user_servo_pulse_to_angle(servo, servo->pulse);
    servo->target_angle = servo->current_angle;
    servo->servo_state = USER_SERVO_IDLE;
    servo->wait_ms = 0;
}

/**
 * @brief 设置舵机状态
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 * @param state     舵机状态
 * @note  需要按键触发时，在按键回调里调用 user_servo_set_target_manual() 即可
 */
void user_servo_set_state(void *servo_ptr, const USER_SERVO_STATE state) {
    USER_SERVO_DRIVES *servo = (USER_SERVO_DRIVES *)servo_ptr;
    if (servo == NULL) return;

    servo->servo_state = state;

    if (state == USER_SERVO_IDLE) {
        servo->wait_ms = 0;
    }
}

/**
 * @brief 停止输出（回到脉宽中位）
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 */
void user_servo_stop(void *servo_ptr) {
    USER_SERVO_DRIVES *servo = (USER_SERVO_DRIVES *)servo_ptr;
    if (servo == NULL) return;

    const uint16_t neutral = (uint16_t)(((uint32_t)servo->pulse_min + servo->pulse_max) / 2U);
    user_servo_write_pulse(servo, neutral);
    servo->current_angle = user_servo_pulse_to_angle(servo, neutral);
    servo->target_angle = servo->current_angle;
    servo->servo_state = USER_SERVO_IDLE;
    servo->wait_ms = 0;
}

/**
 * @brief 获取当前角度
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 * @return 当前角度 单位：度
 */
float user_servo_get_angle(void *servo_ptr) {
    const USER_SERVO_DRIVES *servo = (const USER_SERVO_DRIVES *)servo_ptr;
    return (servo != NULL) ? servo->current_angle : 0.0f;
}

/**
 * @brief 获取当前脉宽
 * @param servo_ptr 舵机驱动结构体指针（void* 接口）
 * @return 当前脉宽 单位：us
 */
uint16_t user_servo_get_pulse(void *servo_ptr) {
    const USER_SERVO_DRIVES *servo = (const USER_SERVO_DRIVES *)servo_ptr;
    return (servo != NULL) ? servo->pulse : 0U;
}

/**
 * @brief 手动触发一次转动
 * @param servo        舵机驱动结构体指针
 * @param target_angle 目标角度 单位：度
 * @note  置为 USER_SERVO_UPWARD，转到目标后自动 USER_SERVO_RESTORE 回起点，然后回到 USER_SERVO_IDLE
 */
void user_servo_set_target_manual(USER_SERVO_DRIVES *servo, float target_angle) {
    if (servo == NULL) return;

    servo->target_angle = user_servo_clamp(target_angle, servo->angle_min, servo->angle_max);
    servo->wait_ms = 0;
    servo->servo_state = USER_SERVO_UPWARD;
}

/**
 * @brief 周期推进：USER_SERVO_UPWARD 按步长走一步，到顶后 USER_SERVO_RESTORE 直接回零
 * @param servo 舵机驱动结构体指针
 * @param dt_ms 本次调用距上次的时间 单位：ms
 * @note  步长 = speed_limit（度/秒）* dt_ms / 1000，一次只加一步，不阻塞。
 *        到达目标角后保持一个周期，下一个周期直接输出起点脉宽，
 *        让舵机用自己的最快速度回零，而不是按步长慢慢退。
 */
void user_servo_set_target_auto(USER_SERVO_DRIVES *servo, const float dt_ms) {
    if (servo == NULL) return;

    float step = servo->speed_limit * dt_ms * 0.001f;

    if (step < 0.0f) step = 0.0f;

    switch (servo->servo_state) {
        case USER_SERVO_IDLE: {
            const uint16_t rest_ms = 0;

            servo->wait_ms += (uint16_t)dt_ms;
            if (servo->wait_ms < rest_ms) return;

            servo->wait_ms = 0;
            servo->servo_state = USER_SERVO_UPWARD;
        }
            /* fall through */
        case USER_SERVO_UPWARD:
            servo->current_angle += step;
            if (servo->current_angle >= servo->target_angle) {
                servo->current_angle = servo->target_angle;
                servo->servo_state = USER_SERVO_RESTORE;
            }
            break;

        case USER_SERVO_RESTORE:
            servo->current_angle = servo->home_angle;
            servo->servo_state = USER_SERVO_IDLE;
            servo->wait_ms = 0;
            break;

        default:
            servo->current_angle = servo->home_angle;
            servo->servo_state = USER_SERVO_IDLE;
            break;
    }

    servo->current_angle = user_servo_clamp(servo->current_angle,
                                            servo->angle_min, servo->angle_max);
    user_servo_output(servo);
}

/**
 * @brief SysTick 周期任务回调
 * @param arg 舵机驱动结构体指针
 * @note  仅左拨杆 0 档（上）时按右拨杆档位动作：
 *          右拨杆 0 档（上）：每 0.3s 步进 15°，到上限停住；
 *          右拨杆 1 档（中）：不动，保持当前角度；
 *          右拨杆 2 档（下）：直接回到 0°。
 *        左拨杆不在 0 档时也保持当前角度。
 */
void user_servo_task_cb(void *arg) {
    USER_SERVO_DRIVES *servo = (USER_SERVO_DRIVES *)arg;
    if (servo == NULL || servo->dbus == NULL) return;

    const float task_ms = 100.0f;

    /* 左拨杆 0 档（上）才允许发射舵机动作 */
    if (servo->dbus->sw1 != RC_SWITCH_UP) {
        servo->manual_elapsed_ms = 0;
        servo->auto_elapsed_ms = 0;
        return;
    }

    switch (servo->dbus->sw2) {
        case RC_SWITCH_UP:
            /* 右拨杆 0 档（上）：0-0 手动打弹，每 0.3s 步进 15°，到上限停住 */
            servo->auto_elapsed_ms = 0;
            servo->manual_elapsed_ms += (uint16_t)task_ms;
            if (servo->manual_elapsed_ms >= 300U) {
                servo->manual_elapsed_ms = 0;
                user_servo_step_up(servo, 15.0f);
            }
            break;

        case RC_SWITCH_DOWN:
            /* 右拨杆 2 档（下）：直接回到 0° */
            servo->manual_elapsed_ms = 0;
            servo->auto_elapsed_ms = 0;
            /* 回零只改变当前位置，保留初始化时的步进上限。 */
            servo->current_angle = servo->angle_min;
            servo->servo_state = USER_SERVO_IDLE;
            servo->wait_ms = 0;
            user_servo_output(servo);
            break;

        case RC_SWITCH_MID:
        default:
            /* 右拨杆 1 档（中）：不动，保持当前角度 */
            servo->manual_elapsed_ms = 0;
            servo->auto_elapsed_ms = 0;
            break;
    }
}
