#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_SERVO_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_SERVO_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 舵机动作状态枚举
*/
typedef enum {
    IDLE = 0,  /* 空闲：保持当前角度 */
    UPWARD,    /* 向上转动：朝目标角度步进 */
    RESTORE    /* 回退：直接回到起点角度 */
} MY_SERVO_STATE;

/**
* @brief 舵机驱动结构体
*/
typedef struct {
    MY_SERVO_STATE servo_state;  /* 当前动作状态 */
    SysTick_Task  *task;         /* 周期任务 */
    DBUS_DRIVES   *dbus;          /* 遥控器数据源，用于左右拨杆档位判断 */
    PWM_DRIVES     my_pwm;       /* 舵机 PWM 驱动 */
    uint16_t       channel;      /* PWM 通道 */
    uint32_t       clock;        /* 定时器时钟频率 (Hz) */
    uint16_t       pulse;        /* 当前输出脉宽 单位：us */
    float          current_angle;/* 当前角度 单位：度 */
    float          target_angle; /* 目标角度 单位：度 */
    float          home_angle;   /* 回退起点角度（上电角度） 单位：度 */
    float          speed_limit;  /* 转动速度上限 单位：度/秒 */
    uint16_t       wait_ms;      /* 状态停留计时 单位：ms */
    uint16_t       manual_elapsed_ms; /* 0-0 手动档累计时间，保持 0.3s 一步 */
    uint16_t       auto_elapsed_ms;   /* 2 档自动累计时间，保持 1s 一步 */
} MY_SERVO_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void my_servo_init(MY_SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, uint32_t clock, uint16_t channel,
                    uint16_t pulse, float target_angle, SysTick_Task *task,
                   DBUS_DRIVES *dbus);
void my_servo_set_state(MY_SERVO_DRIVES *servo, MY_SERVO_STATE state);
void servo_set_target_manual(MY_SERVO_DRIVES *servo, float target_angle);
void servo_set_target_auto(MY_SERVO_DRIVES *servo, float dt_ms);
void my_servo_task(void *arg);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_SERVO_H
