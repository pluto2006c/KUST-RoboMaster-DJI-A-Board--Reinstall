#ifndef USER_SERVO_H
#define USER_SERVO_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "user_pwm.h"

#ifdef HAL_TIM_MODULE_ENABLED

/* YM-3220 舵机参数 ----------------------------------------------------------*/
/* 控制方式：标准 PWM 位置舵机，50Hz（周期 20ms）
 * 脉宽映射：500us -> 0 度，1500us -> 90 度（中位），2500us -> 180 度
 * 注意：舵机电源必须与主控共地；堵转电流可达 1A 以上，建议独立 5V/6V 供电 */
#define SERVO_PULSE_MIN          (500U)      /* 名义脉宽下限 单位：us */
#define SERVO_PULSE_MAX          (2500U)     /* 名义脉宽上限 单位：us */
#define SERVO_PULSE_SAFE_MIN     (400U)      /* 标定允许的绝对下限 单位：us，再小易撞机械死点 */
#define SERVO_PULSE_SAFE_MAX     (2600U)     /* 标定允许的绝对上限 单位：us */

#define SERVO_ANGLE_RANGE        (180.0f)    /* 总行程 单位：度 */
#define SERVO_ANGLE_MIN          (0.0f)      /* 角度下限 单位：度 */
#define SERVO_ANGLE_MAX          (180.0f)    /* 角度上限 单位：度 */
#define SERVO_ANGLE_CENTER       (90.0f)     /* 中位角度 单位：度 */

#define SERVO_FREQUENCY          (50U)       /* PWM 频率 单位：Hz */
#define SERVO_PERIOD_US          (20000U)    /* PWM 周期 单位：us */

#define SERVO_TASK_PERIOD_MS     (10U)       /* 默认控制周期 单位：ms，需与 SysTick 任务周期一致 */
#define SERVO_TRIM_LIMIT         (30.0f)     /* 中位微调限幅 单位：度 */
#define SERVO_ANGLE_EPSILON      (0.2f)      /* 到位判定阈值 单位：度 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 舵机驱动结构体
*/
typedef struct {
    PWM_DRIVES pwm;          /* 底层 PWM 驱动 */
    uint32_t counter_clock;  /* 定时器计数器频率 = TIM_CLK / (PSC + 1)，单位：Hz */
    uint16_t pulse_min;      /* 实际使用的脉宽下限 单位：us，可用 Servo_Set_Pulse_Range 标定 */
    uint16_t pulse_max;      /* 实际使用的脉宽上限 单位：us */
    uint16_t pulse;          /* 当前输出脉宽 单位：us */
    float angle;             /* 当前输出角度 单位：度 */
    float angle_target;      /* 目标角度 单位：度 */
    float angle_min;         /* 机械限位下限 单位：度 */
    float angle_max;         /* 机械限位上限 单位：度 */
    float angle_trim;        /* 中位微调 单位：度，用于修正舵机安装偏差 */
    float max_speed;         /* 角速度上限 单位：度/秒，0 表示不限速（立即到位） */
    float step;              /* 单步角度 单位：度，0 表示关闭步进模式 */
    float period_s;          /* 周期处理间隔 单位：秒 */
    int8_t reverse;          /* 方向：1 正向，-1 反向（适配舵机安装朝向） */
    uint8_t enabled;         /* 1 已使能输出，0 已卸力 */
} SERVO_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void Servo_Init(SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, uint32_t channel, uint32_t clock);
void Servo_Init_At(SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, uint32_t channel, uint32_t clock, float angle);

void Servo_Set_Pulse_Range(SERVO_DRIVES *servo, uint16_t pulse_min, uint16_t pulse_max);
void Servo_Set_Limit(SERVO_DRIVES *servo, float angle_min, float angle_max);
void Servo_Set_Trim(SERVO_DRIVES *servo, float trim);
void Servo_Set_Reverse(SERVO_DRIVES *servo, int8_t reverse);
void Servo_Set_Speed(SERVO_DRIVES *servo, float deg_per_s);
void Servo_Set_Step_Mode(SERVO_DRIVES *servo, float step);
void Servo_Set_Task_Period(SERVO_DRIVES *servo, uint32_t period_ms);

void Servo_Set_Angle(SERVO_DRIVES *servo, float angle);
void Servo_Set_Pulse(SERVO_DRIVES *servo, uint16_t pulse);
void Servo_Step(SERVO_DRIVES *servo, int8_t direction);
void Servo_Move_To_Mid(SERVO_DRIVES *servo);
void Servo_Enable(SERVO_DRIVES *servo);
void Servo_Disable(SERVO_DRIVES *servo);

uint16_t Servo_Angle_To_Pulse(const SERVO_DRIVES *servo, float angle);
float Servo_Pulse_To_Angle(const SERVO_DRIVES *servo, uint16_t pulse);
float Servo_Get_Angle(const SERVO_DRIVES *servo);
uint16_t Servo_Get_Pulse(const SERVO_DRIVES *servo);
uint8_t Servo_Is_Reached(const SERVO_DRIVES *servo);

void Servo_Handler(SERVO_DRIVES *servo);
void Servo_Task_Callback(void *arg);

#endif /* HAL_TIM_MODULE_ENABLED */
#endif // USER_SERVO_H
