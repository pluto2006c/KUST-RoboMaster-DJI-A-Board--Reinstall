#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_ARM_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_ARM_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "rc_mode.h"
#include "user_servo.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"

/* 宏定义 ------------------------------------------------------------------*/
#define ARM_MAX_SERVOS   (8U)   /* 最多可注册的机械臂舵机数量 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 遥控器通道编号，与 DBUS_DRIVES 中的通道字段一一对应
*/
typedef enum {
    USER_ARM_RC_CH0 = 0,      /* 右摇杆水平 ch0 */
    USER_ARM_RC_CH1,          /* 右摇杆竖直 ch1 */
    USER_ARM_RC_CH2,          /* 左摇杆水平 ch2 */
    USER_ARM_RC_CH3,          /* 左摇杆竖直 ch3 */
    USER_ARM_RC_ROLL,         /* 拨轮 roll (-660 ~ 660) */
} USER_ARM_RC_CHANNEL;

/* 函数声明 ------------------------------------------------------------------*/
/**
 * @brief 把一个已初始化的机械臂舵机接入机械臂遥控控制
 * @param servo   已调用 user_servo_init() 初始化好的舵机实例
 * @param channel 控制的遥控器通道
 * @param reverse 摇杆方向：1 正向，-1 反向
 * @param dbus    遥控器数据源
 * @param rc_mode 遥控器模式驱动，仅机械臂档（RC_MODE_ARM）响应摇杆；传 NULL 表示始终响应
 * @note  每个机械臂舵机单独调用一次；首次调用会自动注册周期控制任务
 */
void ARM_Servo_Init(USER_SERVO_DRIVES *servo,
                    USER_ARM_RC_CHANNEL channel,
                    int8_t reverse,
                    DBUS_DRIVES *dbus,
                    const RC_MODE_DRIVE *rc_mode);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_ARM_H
