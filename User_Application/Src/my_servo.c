/* 包含头文件 ----------------------------------------------------------------*/
#include "../my_servo.h"

#include "bsp.h"
#include "../rc_mode.h"

/* 私有函数 ------------------------------------------------------------------*/

/**
 * @brief 浮点限幅
 * @param value 输入值
 * @param min   下限
 * @param max   上限
 * @return 限幅后的值
 */
static float my_servo_clamp(const float value, const float min, const float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
* @brief 按当前角度刷新舵机 PWM 输出
* @param servo 舵机驱动结构体指针
* @note  角度裁剪到 0~180 度后线性映射到 500~2500us 脉宽，
*        再整体对调方向（3000 - 脉宽）适配舵机安装朝向
*/
static void my_servo_output(MY_SERVO_DRIVES *servo) {
    const float period = (float)(servo->my_pwm.htim->Instance->ARR + 1U);

    if (period <= 0.0f) return;

    servo->current_angle = my_servo_clamp(servo->current_angle, 0.0f, 180.0f);
    servo->pulse = (uint16_t)(500.0f + servo->current_angle * 2000.0f / 180.0f + 0.5f);

    /* 500us 与 2500us 两个位置对调：逻辑角度 0 度输出 2500us，180 度输出 500us，
       整段转动方向随之反过来。删掉这一行即恢复原来的对应关系。 */
    servo->pulse = (uint16_t)(3000U - servo->pulse);

    PWM_Set_Duty(&servo->my_pwm, (float)servo->pulse / period);
}

/**
 * @brief 手动档单步向上转动（右拨杆 0 档）
 * @param servo      舵机驱动结构体指针
 * @param step_angle 本次步进角度 单位：度
 * @note  到达 target_angle 后停住，不自动回起点
 */
static void my_servo_step_up(MY_SERVO_DRIVES *servo, const float step_angle) {
    float step = step_angle;

    if (step < 0.0f) step = 0.0f;

    servo->current_angle += step;
    if (servo->current_angle >= servo->target_angle) {
        servo->current_angle = servo->target_angle;
    }

    servo->servo_state = IDLE;
    servo->wait_ms = 0;
    my_servo_output(servo);
}

/* 函数体 --------------------------------------------------------------------*/

/**
 * @brief 初始化舵机驱动
 * @param servo        舵机驱动结构体指针
 * @param htim         定时器句柄（TIM4）
 * @param clock        定时器时钟频率（TIM4_CLK，由调用方传入，驱动不按 htim 反推）
 * @param channel      PWM 通道（TIM_CHANNEL_2 / PD13）
 * @param pulse        上电初始脉宽 单位：us（决定起点角度，也是回退目标）
 * @param target_angle 每次转到的目标角度 单位：度
 * @param task         周期任务
 * @param dbus         遥控器数据源（左右拨杆档位判断）
 * @note  先写占空比再开输出，避免开输出瞬间打出一帧 0us 脉宽
 */
void my_servo_init(MY_SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, const uint32_t clock,const uint16_t channel,
                   const uint16_t pulse, const float target_angle, SysTick_Task *task,
                   DBUS_DRIVES *dbus) {
    servo->clock = clock;
    servo->channel = channel;
    servo->task = task;
    servo->dbus = dbus;
    servo->servo_state = IDLE;
    servo->speed_limit = 15.0f;
    servo->wait_ms = 0;
    servo->manual_elapsed_ms = 0;
    servo->auto_elapsed_ms = 0;

    servo->pulse = (uint16_t)(my_servo_clamp((float)pulse, 500.0f, 2500.0f) + 0.5f);
    servo->current_angle = ((float)servo->pulse - 500.0f) * 180.0f / 2000.0f;
    servo->home_angle = servo->current_angle;
    servo->target_angle = my_servo_clamp(target_angle, 0.0f, 180.0f);

    PWM_Init(&servo->my_pwm, htim, channel, PWM_16BIT, clock);
    my_servo_output(servo);
    PWM_Start(&servo->my_pwm);
    SysTick_InitTask(&user_my_servo_task, &user_my_servo, 0,
                  100, Task_REPEAT, my_servo_task);
    SysTick_StartTask(&user_my_servo_task);
}

/**
 * @brief 设置舵机状态
 * @param servo 舵机驱动结构体指针
 * @param state 舵机状态
 * @note  需要按键触发时，在按键回调里调用 servo_set_target_manual() 即可
 */
void my_servo_set_state(MY_SERVO_DRIVES *servo, const MY_SERVO_STATE state) {
    servo->servo_state = state;

    if (state == IDLE) {
        servo->wait_ms = 0;
    }
}

/**
 * @brief 手动触发一次转动
 * @param servo        舵机驱动结构体指针
 * @param target_angle 目标角度 单位：度
 * @note  置为 UPWARD，转到目标后自动 RESTORE 回起点，然后回到 IDLE
 */
void servo_set_target_manual(MY_SERVO_DRIVES *servo, float target_angle) {
    servo->target_angle = my_servo_clamp(target_angle, 0.0f, 180.0f);
    servo->wait_ms = 0;
    servo->servo_state = UPWARD;
}

/**
 * @brief 周期推进：UPWARD 按步长走一步，到顶后 RESTORE 直接回零
 * @param servo 舵机驱动结构体指针
 * @param dt_ms 本次调用距上次的时间 单位：ms
 * @note  步长 = speed_limit（度/秒）* dt_ms / 1000，一次只加一步，不阻塞。
 *        到达目标角后保持一个周期，下一个周期直接输出起点脉宽，
 *        让舵机用自己的最快速度回零，而不是按步长慢慢退。
 */
void servo_set_target_auto(MY_SERVO_DRIVES *servo, const float dt_ms) {
    float step = servo->speed_limit * dt_ms * 0.001f;

    if (step < 0.0f) step = 0.0f;

    switch (servo->servo_state) {
        case IDLE: {
            const uint16_t rest_ms = 0;

            servo->wait_ms += (uint16_t)dt_ms;
            if (servo->wait_ms < rest_ms) return;

            servo->wait_ms = 0;
            servo->servo_state = UPWARD;
        }
            /* fall through */
        case UPWARD:
            servo->current_angle += step;
            if (servo->current_angle >= servo->target_angle) {
                servo->current_angle = servo->target_angle;
                servo->servo_state = RESTORE;
            }
            break;

        case RESTORE:
            servo->current_angle = servo->home_angle;
            servo->servo_state = IDLE;
            servo->wait_ms = 0;
            break;

        default:
            servo->current_angle = servo->home_angle;
            servo->servo_state = IDLE;
            break;
    }

    my_servo_output(servo);
}

/**
 * @brief SysTick 周期任务回调
 * @param arg 舵机驱动结构体指针
 * @note  仅左拨杆 0 档（上）时按右拨杆档位动作：
 *          右拨杆 0 档（上）：每 0.3s 步进 15°，到 180° 停住；
 *          右拨杆 1 档（中）：不动，保持当前角度；
 *          右拨杆 2 档（下）：每 1s 步进 15°，到 180° 自动回起点并循环。
 *        左拨杆不在 0 档时也保持当前角度。
 */
void my_servo_task(void *arg) {
    MY_SERVO_DRIVES *servo = (MY_SERVO_DRIVES *)arg;
    const float task_ms = (float)servo->task->period;
    if (servo->dbus == NULL) return;

    /* 左拨杆 0 档（上）才允许发射舵机动作 */
    if (servo->dbus->sw1 != RC_SWITCH_UP) {
        servo->manual_elapsed_ms = 0;
        servo->auto_elapsed_ms = 0;
        return;
    }

    switch (servo->dbus->sw2) {
        case RC_SWITCH_UP:
            /* 右拨杆 0 档（上）：0-0 手动打弹，每 0.3s 步进 15°，到 180° 停住 */
            servo->auto_elapsed_ms = 0;
            servo->manual_elapsed_ms += (uint16_t)task_ms;
            if (servo->manual_elapsed_ms >= 300U) {
                servo->manual_elapsed_ms = 0;
                my_servo_step_up(servo, 15.0f);
            }
            break;

        case RC_SWITCH_DOWN:
            /* 右拨杆 2 档（下）：自动档，每 1s 步进 15°，到 180° 自动回起点并循环 */
            servo->manual_elapsed_ms = 0;
            servo->auto_elapsed_ms += (uint16_t)task_ms;
            if (servo->auto_elapsed_ms >= 1000U) {
                servo->auto_elapsed_ms = 0;
                servo_set_target_auto(servo, 1000.0f);
            }
            break;

        case RC_SWITCH_MID:
        default:
            /* 右拨杆 1 档（中）：不动，保持当前角度 */
            servo->manual_elapsed_ms = 0;
            servo->auto_elapsed_ms = 0;
            break;
    }
}
