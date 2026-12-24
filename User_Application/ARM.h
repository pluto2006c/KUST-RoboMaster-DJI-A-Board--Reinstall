#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_ARM_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_ARM_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "rc_mode.h"
#include "../User_Architect/user_systick.h"
#include "../User_Drives/user_dji_bus.h"
#include "../User_Drives/User_Peripheral/user_pwm.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 遥控器通道编号，与 DBUS_DRIVES 中的通道字段一一对应
* @note  DBUS 协议：ch2 = 左摇杆水平，ch3 = 左摇杆竖直，ch1 = 右摇杆竖直
*/
typedef enum {
    ARM_RC_CH0 = 0,      /* 右摇杆水平 ch0 */
    ARM_RC_CH1,          /* 右摇杆竖直 ch1 */
    ARM_RC_CH2,          /* 左摇杆水平 ch2 */
    ARM_RC_CH3,          /* 左摇杆竖直 ch3 */
    ARM_RC_ROLL,         /* 拨轮 roll (-660 ~ 660) */
} ARM_RC_CHANNEL;

/**
* @brief 机械臂关节编号（只有固定两个关节）
* @note  默认映射：左摇杆竖直 ch3 -> 大臂(lower)，右摇杆竖直 ch1 -> 小臂(upper)
*/
typedef enum {
    ARM_JOINT_LOWER = 0, /* 下关节：大臂（TIM4_CH3 / PD14） */
    ARM_JOINT_UPPER,     /* 上关节：小臂（TIM4_CH4 / PD15） */
} ARM_JOINT;

/**
* @brief 舵机控制模式
*/
typedef enum {
    ARM_MODE_VELOCITY = 0,  /* 连续旋转型：摇杆位置 -> 转速，回中停止（仅连续旋转舵机） */
    ARM_MODE_POSITION,      /* 位置型：摇杆偏转量累加成绝对角度，松手保持（360 度位置舵机用这个） */
} ARM_CONTROL_MODE;

/**
* @brief 机械臂状态
*/
typedef enum {
    ARM_STATE_IDLE = 0,  /* 空闲：两个关节均已到位 / 已停转 */
    ARM_STATE_MOVING,    /* 跟随：正在转动 */
    ARM_STATE_FAULT      /* 故障：遥控器丢帧，已强制停止（速度模式）或保持（位置模式） */
} ARM_STATE;

/**
* @brief 单个关节驱动结构体
*/
typedef struct {
    PWM_DRIVES pwm;          /* 关节舵机的 PWM 驱动 */
    ARM_RC_CHANNEL channel;  /* 映射的遥控器通道 */
    int8_t     reverse;      /* 方向：1 正向，-1 反向 */
    ARM_CONTROL_MODE mode;   /* 控制模式：速度型 / 位置型 */
    float      angle;        /* 当前角度 单位：度（位置模式=输出角，速度模式=指令积分出的虚拟角） */
    float      angle_target; /* 目标角度 单位：度（仅位置模式使用） */
    float      angle_min;    /* 行程下限 单位：度 */
    float      angle_max;    /* 行程上限 单位：度 */
    uint16_t   pulse;        /* 当前输出脉宽 单位：us */
    uint16_t   pulse_min;    /* 脉宽下限 单位：us */
    uint16_t   pulse_max;    /* 脉宽上限 单位：us */
    uint8_t    is_centered;  /* 摇杆回中标志：位置模式下需摇杆回中才响应 */
} ARM_JOINT_DRIVE;

/**
* @brief 机械臂驱动结构体（固定两个关节：lower 大臂 / upper 小臂）
*/
typedef struct {
    ARM_JOINT_DRIVE       lower;        /* 大臂：TIM4_CH3 / PD14，左摇杆竖直 ch3 */
    ARM_JOINT_DRIVE       upper;        /* 小臂：TIM4_CH4 / PD15，右摇杆竖直 ch1 */
    ARM_STATE             state;        /* 机械臂状态 */
    DBUS_DRIVES          *dbus;         /* 遥控器数据源 */
    const RC_MODE_DRIVE  *rc_mode;      /* 遥控器模式，仅机械臂模式响应摇杆 */
    SysTick_Task         *task;         /* 周期控制任务 */
    uint32_t              last_frame;   /* 上一次处理的遥控器帧计数 */
    uint16_t              time_count;   /* 遥控器丢帧计时 单位：ms */
} ARM_DRIVE;

/* 函数声明 ------------------------------------------------------------------*/
void ARM_Init(ARM_DRIVE *arm, TIM_HandleTypeDef *htim, uint32_t clock, DBUS_DRIVES *dbus,
              const RC_MODE_DRIVE *rc_mode, SysTick_Task *task,
              uint32_t lower_pwm_channel, uint32_t upper_pwm_channel);

void ARM_Set_Mode(ARM_DRIVE *arm, ARM_JOINT joint, ARM_CONTROL_MODE mode);
void ARM_Set_Channel(ARM_DRIVE *arm, ARM_JOINT joint, ARM_RC_CHANNEL channel, int8_t reverse);
void ARM_Set_Limit(ARM_DRIVE *arm, ARM_JOINT joint, float angle_min, float angle_max);
void ARM_Set_Pulse_Limit(ARM_DRIVE *arm, ARM_JOINT joint, uint16_t pulse_min, uint16_t pulse_max);

void ARM_Set_Angle(ARM_DRIVE *arm, ARM_JOINT joint, float angle);
void ARM_Set_Pulse(ARM_DRIVE *arm, ARM_JOINT joint, uint16_t pulse);
void ARM_Move_To_Mid(ARM_DRIVE *arm);
void ARM_Move_To_Min(ARM_DRIVE *arm);

void ARM_RC_Update(ARM_DRIVE *arm);

/**
 * @brief 机械臂周期处理函数（SysTick 任务回调，直接注册给 SysTick_InitTask）
 * @param arg 机械臂驱动结构体指针（函数内部转成 ARM_DRIVE*）
 */
void ARM_Handler(void *arg);

#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_ARM_H
