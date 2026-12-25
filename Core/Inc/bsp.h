#ifndef USER_BSP_H
#define USER_BSP_H

/* 包含头文件 ----------------------------------------------------------------*/

#include "main.h"
#include "../../SEGGER_RTT/SEGGER_RTT.h"
/* 全局注册表 ----------------------------------------------------------------*/
#define MAX_LOOP_EVENT 32
void LOOP_EVENT_Handle(void);
typedef void (*LOOP_Event)(void);
extern LOOP_Event loop_event[MAX_LOOP_EVENT];
extern uint8_t loop_event_num;

/* SysTick 系统滴答定时器回调函数表 ------------------------------------------------------------*/
#include "../../User_Architect/user_systick.h"

/* JScope ------------------------------------------------------------------*/
#include "../../SEGGER_RTT/user_JScope_Transmit.h"
extern CCMRAM JScope_Transmit_t jscope_transmit;
extern CCMRAM uint8_t JScope_RTT_UpBuffer[BUFFER_SIZE_UP];

/* 接口定义 ------------------------------------------------------------------*/

// 调试串口
#include "../../User_Drives/User_Peripheral/user_uart.h"
extern UART_DRIVES user_debug_uart;
extern UART_DRIVES user_uart_3;

// 状态灯
#include "../../User_Drives/User_Basic/user_led.h"
extern LED_DRIVES user_red_led;
extern LED_DRIVES user_green_led;

// can 总线
#include "../../User_Drives/User_Peripheral/user_can.h"
extern CAN_DRIVES user_can_1;
extern CAN_DRIVES user_can_2;
void user_can_2_callback(void * user_can);

// 蜂鸣器
#include "../../User_Drives/User_Basic/user_buzzer.h"
extern BUZZER_DRIVES user_buzzer_1;

// 舵机（发射机构推弹用，YM-3220，500~2500us 对应 0~180 度）
#include "../../User_Drives/User_Peripheral/user_servo.h"
extern SERVO_DRIVES user_launcher_servo;

// 发射机构（推弹舵机状态机）
#include "../../User_Application/launcher.h"
extern LAUNCHER_DRIVE user_launcher;
extern SysTick_Task user_launcher_task;

// 启动音乐
#include "../../User_Application/user_startup_music.h"
extern STARTUP_MUSIC_DRIVES user_startup_music;
extern SysTick_Task user_startup_music_task;

// LED 闪烁
extern SysTick_Task LED_Blink_Task;
void LED_Blink_Callback(void *arg);

// 大疆电机
#include "../../User_Drives/User_Motor/user_dji_motor.h"
extern DJI_MOTOR_DRIVES user_top_motor;
extern DJI_MOTOR_DRIVES user_bottom_motor;
extern DJI_MOTOR_DRIVES user_left_motor;
extern DJI_MOTOR_DRIVES user_right_motor;

// 达妙电机
#include "../../User_Drives/User_Motor/user_dm_motor.h"




//遥控器
#include"../../User_Drives/user_dji_bus.h"
extern DBUS_DRIVES user_dbus;

// 遥控器模式切换
#include "../../User_Application/rc_mode.h"
extern RC_MODE_DRIVE user_rc_mode;
extern SysTick_Task user_rc_mode_task;

// 机械臂
#include "../../User_Application/ARM.h"
extern ARM_DRIVE user_arm;
extern SysTick_Task user_arm_task;

#include "../../User_Application/my_servo.h"
extern MY_SERVO_DRIVES user_my_servo;
extern SysTick_Task user_my_servo_task;

/* --- 摩擦轮组：3 个 M3508（CAN1 / ID 1、2、3），PID + 前馈并联控制 --- */
#include "../../User_Algorithm/User_Controller/user_pid.h"
#include "../../User_Algorithm/User_Controller/user_ladrc.h"
#include "../../User_Algorithm/User_Controller/user_feedforward.h"
#include "../../User_Algorithm/User_Controller/user_parallel.h"
extern PID_Controller          my_pid[3];        /* 3 个摩擦轮的 PID */
extern Feedforward_Controller  my_ff[3];         /* 3 个摩擦轮的前馈 */
extern Parallel_Controller     my_parallel[3];   /* PID + 前馈 并联后的控制器 */
extern DJI_MOTOR_DRIVES        my_motors[3];     /* 3 个摩擦轮电机 */

/* --- 麦轮底盘：4 个 M3508（CAN2：FL=3、RL=4、RR=1、FR=2） --- */
#include "../../User_Application/mecanum_chassis.h"
extern PID_Controller       chassis_pid_fl;
extern PID_Controller       chassis_pid_rl;
extern PID_Controller       chassis_pid_rr;
extern PID_Controller       chassis_pid_fr;
extern DJI_MOTOR_DRIVES     chassis_motor_fl;
extern DJI_MOTOR_DRIVES     chassis_motor_rl;
extern DJI_MOTOR_DRIVES     chassis_motor_rr;
extern DJI_MOTOR_DRIVES     chassis_motor_fr;
extern MecanumChassisState  chassis;            /* 麦轮底盘状态（逆解/正解/功率分配共用） */

/* --- 装脑袋 / 头部舵机（TIM4_CH1 / PD12，连续旋转型，拨轮控制）--- */
#include "../../User_Application/my_head.h"
extern MY_HEAD_DRIVES user_head;
extern SysTick_Task user_head_task;

/* 底盘遥控任务（5 ms 周期）：遥控速度 -> 逆解 -> 下发轮速 -> 功率分配 */
extern SysTick_Task chassis_rc_task;
void Chassis_Rc_Cb(void *arg);

//上台阶
extern DM_MOTOR_DRIVES DM_motor_left;
extern DM_MOTOR_DRIVES DM_motor_right;
extern LADRC_Controller DM_motor_left_ladrc;
extern LADRC_Controller DM_motor_right_ladrc;

extern float DM_motor_left_angle;
extern float DM_motor_right_angle;

#endif // USER_BSP_H


