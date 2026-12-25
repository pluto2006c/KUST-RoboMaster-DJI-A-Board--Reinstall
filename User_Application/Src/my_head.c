/* 包含头文件 ----------------------------------------------------------------*/
#include "../my_head.h"
#include "../rc_mode.h"   /* RC_SWITCH_UP / DOWN / MID */

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 浮点数限幅并四舍五入到无符号 16 位整数
* @param value 输入值
* @param min   下限
* @param max   上限
* @return 限幅并取整后的值
*/
static uint16_t my_head_clamp_u16(const float value, const uint16_t min, const uint16_t max) {
    if (value < (float)min) return min;
    if (value > (float)max) return max;
    return (uint16_t)(value + 0.5f);
}

/* 函数实现 ------------------------------------------------------------------*/

/**
 * @brief 初始化装脑袋舵机（连续旋转型：中位停，脉宽偏离中位 = 转速）
* @param head          驱动实例
* @param htim          定时器句柄（TIM4，1 tick = 1us，50Hz）
* @param clock         定时器时钟频率 (Hz)
* @param channel       PWM 通道（TIM_CHANNEL_1 / PD12）
* @param stop_pulse    停止中位脉宽 单位：us
* @param max_offset_us 拨轮满偏时相对中位的脉宽偏移 单位：us
* @param dbus          遥控器数据源
* @param task          周期任务（传 NULL 则不注册任务）
 */
void my_head_init(MY_HEAD_DRIVES *head, TIM_HandleTypeDef *htim, const uint32_t clock,
                  const uint32_t channel, const uint16_t stop_pulse, const uint16_t max_offset_us,
                  DBUS_DRIVES *dbus, SysTick_Task *task) {
    head->dbus = dbus;
    head->task = task;
    head->stop_pulse = my_head_clamp_u16((float)stop_pulse, 500U, 2500U);
    head->max_offset_us = max_offset_us;
    head->wheel = 0;
    head->pulse = head->stop_pulse;

    PWM_Init(&head->pwm, htim, channel, PWM_16BIT, clock);
    my_head_set_pulse(head, head->stop_pulse);
    PWM_Start(&head->pwm);

    /* 周期任务注册放在 init 里：用函数参数 task/head，多实例也能各自调度 */
    if (task != NULL) {
        SysTick_InitTask(task, head, 0, 5, Task_REPEAT, my_head_task);
        SysTick_StartTask(task);
    }
}

/**
 * @brief 直接设置输出脉宽（us）
* @param head  驱动实例
* @param pulse 输出脉宽 单位：us
 */
void my_head_set_pulse(MY_HEAD_DRIVES *head, const uint16_t pulse) {
    if (head == NULL || head->pwm.htim == NULL) return;

    const float period = (float)(head->pwm.htim->Instance->ARR + 1U);
    if (period <= 0.0f) return;

    head->pulse = pulse;
    PWM_Set_Duty(&head->pwm, (float)pulse / period);
}

/**
* @brief 读取最近一次输出脉宽
* @param head 驱动实例
* @return 输出脉宽 单位：us，空指针返回 0
*/
uint16_t my_head_get_pulse(const MY_HEAD_DRIVES *head) {
    return (head != NULL) ? head->pulse : 0U;
}

/**
 * @brief 周期任务回调：拨轮控制装脑袋舵机
 * @param arg MY_HEAD_DRIVES 实例地址
 * @note  仅 状态档(sw1=中) + 右拨杆下(sw2=下) 生效：
 *          roll > 0 -> 脉宽 > 中位 -> 正转（顺时针）
 *          roll < 0 -> 脉宽 < 中位 -> 反转（逆时针）
 *          |roll| <= 30 (死区) -> 停在中位
 *        其它模式一律回中位，防止切模式时舵机继续转。
 */
void my_head_task(void *arg) {
    MY_HEAD_DRIVES *head = (MY_HEAD_DRIVES *)arg;
    if (head == NULL || head->dbus == NULL) return;

    const DBUS_DRIVES *dbus = head->dbus;

    /* 只在 状态档 + 装脑袋档 响应拨轮 */
    if (dbus->sw1 != RC_SWITCH_MID || dbus->sw2 != RC_SWITCH_DOWN) {
        head->wheel = 0;
        my_head_set_pulse(head, head->stop_pulse);
        return;
    }

    int16_t wheel = dbus->roll;
    if (wheel >  660) wheel =  660;
    if (wheel < -660) wheel = -660;
    if (wheel > -30 && wheel < 30) wheel = 0;   /* 拨轮死区：±30 以内视为 0 */
    head->wheel = wheel;

    /* 拨轮满偏 660 对应 max_offset_us 的脉宽偏移；符号决定转向 */
    const float ratio = (float)wheel / 660.0f;
    const int32_t pulse = (int32_t)head->stop_pulse + (int32_t)(ratio * (float)head->max_offset_us);
    my_head_set_pulse(head, my_head_clamp_u16((float)pulse, 500U, 2500U));
}
