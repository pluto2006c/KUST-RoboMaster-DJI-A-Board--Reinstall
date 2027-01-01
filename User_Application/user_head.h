#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_HEAD_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_HEAD_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 类型定义 ------------------------------------------------------------------*/
typedef struct {
    PWM_DRIVES    pwm;           /* PWM 通道（TIM4_CH1 / PD12） */
    DBUS_DRIVES  *dbus;          /* 遥控器数据源 */
    SysTick_Task *task;          /* 周期任务 */
    uint16_t      stop_pulse;    /* 停止（中位）脉宽 单位：us */
    uint16_t      max_offset_us; /* 拨轮满偏时的脉宽偏移 单位：us */
    int16_t       wheel;         /* 最近一次滤波后的拨轮值 (-660 ~ 660) */
    uint16_t      pulse;         /* 最近一次输出脉宽 单位：us */
} USER_HEAD_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void user_head_init(USER_HEAD_DRIVES *head, TIM_HandleTypeDef *htim, uint32_t clock, uint32_t channel,
                  uint16_t stop_pulse, uint16_t max_offset_us, DBUS_DRIVES *dbus, SysTick_Task *task);
void user_head_task_cb(void *arg);

void     user_head_set_pulse(USER_HEAD_DRIVES *head, uint16_t pulse);
uint16_t user_head_get_pulse(const USER_HEAD_DRIVES *head);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_HEAD_H
