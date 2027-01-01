#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_SERVO_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_SERVO_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 类型定义 ------------------------------------------------------------------*/
typedef enum {
    USER_SERVO_IDLE = 0,
    USER_SERVO_UPWARD,
    USER_SERVO_RESTORE
} USER_SERVO_STATE;

#define SERVO_INTERFACE_FUNC \
    void     (*Set_Angle)(void *servo, float angle);      /* 直接设置角度 单位：度 */ \
    void     (*Set_Pulse)(void *servo, uint16_t pulse);   /* 直接设置脉宽 单位：us */ \
    void     (*Set_State)(void *servo, USER_SERVO_STATE state); /* 设置状态机状态 */ \
    void     (*Stop)(void *servo);                        /* 停止（输出中位脉宽） */ \
    float    (*Get_Angle)(void *servo);                   /* 获取当前角度 单位：度 */ \
    uint16_t (*Get_Pulse)(void *servo);                   /* 获取当前脉宽 单位：us */

/* 舵机统一接口，机械臂等上层只依赖这个接口 */
typedef struct {
    SERVO_INTERFACE_FUNC
} SERVO_INTERFACE;

typedef struct {
    SERVO_INTERFACE_FUNC

    USER_SERVO_STATE servo_state;
    DBUS_DRIVES   *dbus;          /* 遥控器数据源，用于左右拨杆档位判断 */
    PWM_DRIVES     pwm;
    uint16_t       channel;
    uint32_t       clock;
    uint16_t       pulse;
    uint16_t       pulse_min;     /* 脉宽下限 单位：us */
    uint16_t       pulse_max;     /* 脉宽上限 单位：us */
    float          angle_min;     /* 角度下限 单位：度 */
    float          angle_max;     /* 角度上限 单位：度 */
    float          current_angle;
    float          target_angle;
    float          home_angle;
    float          speed_limit;
    int8_t         reverse;       /* 1 正向，-1 反向 */
    uint16_t       wait_ms;
    uint16_t       manual_elapsed_ms; /* 0-0 手动档累计时间，保持 0.3s 一步 */
    uint16_t       auto_elapsed_ms;   /* 2 档自动累计时间，保持 1s 一步 */
} USER_SERVO_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void user_servo_init(USER_SERVO_DRIVES *servo,
                     TIM_HandleTypeDef *htim,
                     uint32_t clock,
                     uint32_t channel,
                     uint16_t pulse_min,
                     uint16_t pulse_max,
                     float angle_min,
                     float angle_max,
                     float initial_angle,
                     float target_angle,
                     int8_t reverse,
                     DBUS_DRIVES *dbus);

/* SERVO_INTERFACE 接口实现 */
void     user_servo_set_angle(void *servo, float angle);
void     user_servo_set_pulse(void *servo, uint16_t pulse);
void     user_servo_set_state(void *servo, USER_SERVO_STATE state);
void     user_servo_stop(void *servo);
float    user_servo_get_angle(void *servo);
uint16_t user_servo_get_pulse(void *servo);

/* 应用层控制接口 */
void user_servo_set_target_manual(USER_SERVO_DRIVES *servo, float target_angle);
void user_servo_set_target_auto(USER_SERVO_DRIVES *servo, float dt_ms);
void user_servo_task_cb(void *arg);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_SERVO_H
