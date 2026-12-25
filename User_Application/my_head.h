#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_HEAD_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_HEAD_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 装脑袋舵机驱动结构体（连续旋转型）
*/
typedef struct {
    PWM_DRIVES    pwm;           /* PWM 通道（TIM4_CH1 / PD12） */
    DBUS_DRIVES  *dbus;          /* 遥控器数据源 */
    SysTick_Task *task;          /* 周期任务 */
    uint16_t      stop_pulse;    /* 停止（中位）脉宽 单位：us */
    uint16_t      max_offset_us; /* 拨轮满偏时的脉宽偏移 单位：us */
    int16_t       wheel;         /* 最近一次滤波后的拨轮值 (-660 ~ 660) */
    uint16_t      pulse;         /* 最近一次输出脉宽 单位：us */
} MY_HEAD_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
/**
 * @brief 初始化装脑袋舵机
 * @param head          驱动实例
 * @param htim          定时器句柄（TIM4，1 tick = 1us，50Hz）
 * @param clock         定时器时钟（TIM4_CLK，由调用方传入）
 * @param channel       PWM 通道（TIM_CHANNEL_1 / PD12）
 * @param stop_pulse    停止中位脉宽 单位：us
 * @param max_offset_us 拨轮满偏时相对中位的脉宽偏移 单位：us
 * @param dbus          遥控器数据源
 * @param task          周期任务（传 NULL 则不注册任务）
 * @note  只在 状态档(sw1=中) + 右拨杆下(sw2=下) 时响应拨轮，其余状态停在中位
 */
void my_head_init(MY_HEAD_DRIVES *head, TIM_HandleTypeDef *htim, uint32_t clock, uint32_t channel,
                  uint16_t stop_pulse, uint16_t max_offset_us, DBUS_DRIVES *dbus, SysTick_Task *task);

/**
 * @brief 周期任务回调（5 ms）：拨轮 -> 脉宽 -> 舵机转速/方向
 * @param arg MY_HEAD_DRIVES 实例地址
 */
void my_head_task(void *arg);

void     my_head_set_pulse(MY_HEAD_DRIVES *head, uint16_t pulse);
uint16_t my_head_get_pulse(const MY_HEAD_DRIVES *head);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_HEAD_H
