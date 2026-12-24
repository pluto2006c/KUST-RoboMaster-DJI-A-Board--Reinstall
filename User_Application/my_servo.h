#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_SERVO_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_MY_SERVO_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 类型定义 ------------------------------------------------------------------*/
typedef enum {
    IDLE = 0,
    UPWARD,
    RESTORE
} MY_SERVO_STATE;

typedef struct {
    MY_SERVO_STATE servo_state;
    SysTick_Task  *task;
    DBUS_DRIVES   *dbus;          /* 遥控器数据源，用于左右拨杆档位判断 */
    PWM_DRIVES     my_pwm;
    uint16_t       channel;
    uint32_t       clock;
    uint16_t       pulse;
    float          current_angle;
    float          target_angle;
    float          home_angle;
    float          speed_limit;
    uint16_t       wait_ms;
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
