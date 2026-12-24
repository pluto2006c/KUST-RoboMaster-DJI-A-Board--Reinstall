#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_LAUNCHER_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_LAUNCHER_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/User_Peripheral/user_servo.h"
#include "rc_mode.h"          /* 复用 DBUS_DRIVES 与 RC_SWITCH_* 定义 */

/* 常量定义 ------------------------------------------------------------------*/
/* 发射机构推弹舵机：YM-3220 位置舵机，PI2 / TIM8_CH4，500~2500us 对应 0~180 度
 * 动作流程：待发位 -> 推弹位 -> 保持 hold_ms -> 回待发位 -> 冷却 interval_ms
 * 注意：下面四个角度/时间只是安全占位值，上机后必须按实物标定 */
#define LAUNCHER_TASK_PERIOD_MS    (10U)      /* 状态机周期 单位：ms，需与 SysTick 任务一致 */
#define LAUNCHER_ANGLE_READY       (20.0f)    /* 待发位角度 单位：度（推杆缩回） */
#define LAUNCHER_ANGLE_PUSH        (160.0f)   /* 推弹位角度 单位：度（推杆伸出） */
#define LAUNCHER_MAX_SPEED         (600.0f)   /* 推杆角速度上限 单位：度/秒，0 表示不限速 */
#define LAUNCHER_HOLD_MS           (40U)      /* 推弹位保持时间 单位：ms，保证弹被完全推出 */
#define LAUNCHER_INTERVAL_MS       (120U)     /* 两发之间最短间隔 单位：ms，限制射频 */
#define LAUNCHER_TIMEOUT_MS        (300U)     /* 推程/回程超时 单位：ms，卡弹时强制回位 */

/* 遥控器操作映射 ------------------------------------------------------------*/
/* 右拨杆 sw2 拨到下 = 放行；右摇杆竖直 ch1 推过阈值 = 打一发（推一次一发）
 * 方向相反就把 LAUNCHER_RC_FIRE_DIRECTION 改成 -1；
 * 通道不对就把 LAUNCHER_RC_FIRE_CHANNEL 改成 0/2/3，先打印 ch0~ch3 确认再改 */
#define LAUNCHER_RC_FIRE_CHANNEL   (1)        /* 发射摇杆通道：1 = 右摇杆竖直 */
#define LAUNCHER_RC_FIRE_DIRECTION (1)        /* 1 正向推发射，-1 反向推发射 */
#define LAUNCHER_RC_FIRE_THRESHOLD (300)      /* 触发阈值，范围 -660 ~ 660，避开摇杆死区 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 发射机构状态
*/
typedef enum {
    LAUNCHER_READY = 0,   /* 待发：推杆在待发位，可以接受下一次发射 */
    LAUNCHER_PUSHING,     /* 推弹：正在从待发位推向推弹位 */
    LAUNCHER_HOLDING,     /* 保持：推弹位停留，等弹被完全推出 */
    LAUNCHER_RETURNING,   /* 回位：正在退回待发位 */
    LAUNCHER_COOLDOWN,    /* 冷却：已回位，等最短发射间隔 */
} LAUNCHER_STATE;

/**
* @brief 发射机构驱动结构体
*/
typedef struct {
    SERVO_DRIVES     *servo;        /* 推弹舵机驱动 */
    SysTick_Task     *task;         /* 周期任务 */
    LAUNCHER_STATE    state;        /* 当前状态 */
    float             angle_ready;  /* 待发位角度 单位：度 */
    float             angle_push;   /* 推弹位角度 单位：度 */
    uint16_t          hold_ms;      /* 推弹位保持时间 单位：ms */
    uint16_t          interval_ms;  /* 最短发射间隔 单位：ms */
    uint16_t          timeout_ms;   /* 推程/回程超时 单位：ms */
    uint16_t          timer_ms;     /* 状态计时 单位：ms */
    uint32_t          shot_count;   /* 累计发射次数 */
    uint8_t           armed;        /* 发射许可：0 时 Launcher_Fire 一律拒绝 */
    DBUS_DRIVES      *dbus;         /* 遥控器数据源，NULL 表示不接遥控器 */
    uint8_t           rc_last_fire; /* 上一周期的摇杆触发状态，用于边沿检测 */
} LAUNCHER_DRIVE;

/* 函数声明 ------------------------------------------------------------------*/
void Launcher_Init(LAUNCHER_DRIVE *launcher, SERVO_DRIVES *servo, TIM_HandleTypeDef *htim,
                   uint32_t channel, uint32_t clock, SysTick_Task *task);

void Launcher_Set_Position(LAUNCHER_DRIVE *launcher, float angle_ready, float angle_push);
void Launcher_Set_Timing(LAUNCHER_DRIVE *launcher, uint16_t hold_ms, uint16_t interval_ms);
void Launcher_Set_Speed(LAUNCHER_DRIVE *launcher, float deg_per_s);
void Launcher_Set_Armed(LAUNCHER_DRIVE *launcher, uint8_t armed);

void Launcher_Bind_RC(LAUNCHER_DRIVE *launcher, DBUS_DRIVES *dbus);
void Launcher_RC_Update(LAUNCHER_DRIVE *launcher);

uint8_t Launcher_Fire(LAUNCHER_DRIVE *launcher);
void Launcher_Abort(LAUNCHER_DRIVE *launcher);

void Launcher_Handler(LAUNCHER_DRIVE *launcher);
void Launcher_Task_Callback(void *arg);

uint8_t Launcher_Is_Ready(const LAUNCHER_DRIVE *launcher);
uint32_t Launcher_Get_Shot_Count(const LAUNCHER_DRIVE *launcher);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_LAUNCHER_H
