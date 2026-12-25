#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_RC_MODE_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_RC_MODE_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 左拨杆 sw1 三档 -> 三种工作状态：
 *   上（DBUS 1）-> 发射档：拨轮推过阈值打一发
 *   中（DBUS 3）-> 底盘档：拨轮输出留给底盘逻辑（暂未接入）
 *   下（DBUS 2）-> 机械臂档：机械臂响应摇杆，拨轮输出留给机械臂逻辑 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 遥控器拨杆位置
* @note  电平定义与官方 DBUS 协议一致：1 = 上，2 = 下，3 = 中
*/
typedef enum {
    RC_SWITCH_UP = 1,      /* 拨杆在上 */
    RC_SWITCH_DOWN = 2,    /* 拨杆在下 */
    RC_SWITCH_MID = 3,     /* 拨杆在中 */
} RC_SWITCH_STATE;

/**
* @brief 遥控器工作模式（由左拨杆 sw1 三档切换）
*/
typedef enum {
    RC_MODE_LAUNCH = 0,    /* 发射档：sw1 在上，拨轮触发发射 */
    RC_MODE_CHASSIS,       /* 底盘档：sw1 在中，拨轮输出留给底盘 */
    RC_MODE_ARM,           /* 机械臂档：sw1 在下，机械臂响应摇杆，拨轮输出留给机械臂 */
} RC_MODE;

/**
* @brief 底盘速度指令（底盘坐标系）
*/
typedef struct {
    float vx;              /* 前进速度 单位：m/s */
    float vy;              /* 横移速度 单位：m/s */
    float omega;           /* 旋转角速度 单位：圈/秒（满杆 ±660 -> ±1.5） */
} RC_CHASSIS_COMMAND;

/**
* @brief 判断左摇杆是否回中（整体圆形死区）
* @param dbus 遥控器驱动结构体指针
* @return 1 摇杆在死区内，0 摇杆已偏出死区
* @note  死区半径 40：水平与竖直合成位移小于 40 视为回中
*/
static inline uint8_t RC_Left_Stick_Centered(const DBUS_DRIVES *dbus) {
    const int32_t x = dbus->ch2, y = dbus->ch3;
    return x * x + y * y < 40 * 40;
}

/**
* @brief 遥控器模式驱动结构体（左拨杆三档状态机）
*/
typedef struct {
    DBUS_DRIVES  *dbus;           /* 遥控器数据源 */
    SysTick_Task *task;           /* 周期任务 */
    RC_MODE       mode;           /* 当前状态 */
    RC_MODE       last_mode;      /* 上一次状态 */
    RC_MODE       pending_mode;   /* 防抖中的目标状态 */
    uint8_t       debounce_count; /* 防抖计数 */
    uint8_t       is_changed;     /* 状态切换事件标志，读取后自动清除 */
    int16_t       wheel;          /* 当前拨轮值（已过死区，-660 ~ 660） */
    int16_t       last_wheel;     /* 上一周期拨轮值，用于发射档边沿检测 */
    int16_t       wheel_output;   /* 当前档位拨轮输出：底盘/机械臂档透传拨轮值，发射档为 0 */
    uint8_t       fire_request;   /* 发射档拨轮触发标志，读取后自动清除 */
} RC_MODE_DRIVE;

/* 函数声明 ------------------------------------------------------------------*/
void RC_Mode_Init(RC_MODE_DRIVE *rc_mode, DBUS_DRIVES *dbus, SysTick_Task *task);
void RC_Mode_Update(RC_MODE_DRIVE *rc_mode);
void RC_Mode_Task_Callback(void *arg);

RC_MODE RC_Mode_Get(const RC_MODE_DRIVE *rc_mode);
uint8_t RC_Mode_Is_Changed(RC_MODE_DRIVE *rc_mode);
int16_t RC_Mode_Get_Wheel(const RC_MODE_DRIVE *rc_mode);
int16_t RC_Mode_Get_Wheel_Output(const RC_MODE_DRIVE *rc_mode);
uint8_t RC_Mode_Is_Fire(RC_MODE_DRIVE *rc_mode);

void RC_Chassis_Command(const RC_MODE_DRIVE *rc_mode, RC_CHASSIS_COMMAND *command);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_RC_MODE_H
