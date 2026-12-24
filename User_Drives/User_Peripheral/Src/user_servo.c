#include "../../../Core/Inc/bsp.h"
#ifdef HAL_TIM_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_servo.h"
#include <math.h>
#include <string.h>

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 浮点限幅
* @param value 输入值
* @param min   下限
* @param max   上限
* @return 限幅后的值，输入为 NaN 时返回下限
*/
static float servo_clamp(const float value, const float min, const float max) {
    if (value != value) return min;          /* NaN 保护：避免算出非法脉宽把舵机打到死点 */
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
* @brief 按当前机械限位限幅
* @param servo 舵机驱动结构体指针
* @param angle 输入角度 单位：度
* @return 限幅后的角度 单位：度
*/
static float servo_angle_clamp(const SERVO_DRIVES *servo, const float angle) {
    return servo_clamp(angle, servo->angle_min, servo->angle_max);
}

/**
* @brief 脉宽换算为比较寄存器的计数值
* @param servo 舵机驱动结构体指针
* @param pulse 脉宽 单位：us
* @return CCR 计数值
* @note  以计数器实际频率换算，与 PSC/ARR 的具体取值无关：
*        CCR = 脉宽(us) * 计数器频率(Hz) / 1e6
*        计数器为 1MHz 时（TIM_CLK 90MHz、PSC = 90-1）返回值直接等于脉宽的微秒数
*/
static uint32_t servo_pulse_to_ccr(const SERVO_DRIVES *servo, const uint16_t pulse) {
    const uint32_t reload = __HAL_TIM_GET_AUTORELOAD(servo->pwm.htim) + 1U;
    const uint32_t counter_clock = (servo->counter_clock == 0U) ? 1000000U : servo->counter_clock;

    /* 先乘后除并补偿半个 LSB，避免整数截断导致的 1us 级偏差 */
    const uint64_t ccr = ((uint64_t)pulse * counter_clock + 500000ULL) / 1000000ULL;

    /* 超过一个周期的脉宽会被硬件当成常高电平，这里夹到整周期 */
    return (ccr > reload) ? reload : (uint32_t)ccr;
}

/**
* @brief 输出脉宽并同步占空比缓存
* @param servo 舵机驱动结构体指针
* @param pulse 脉宽 单位：us
* @note  直接写 CCR 而不经 PWM_Set_Duty：占空比走 float 乘除再截断会带来 1us 级误差，
*        对 500~2500us 的舵机来说没必要引入
*/
static void servo_output(SERVO_DRIVES *servo, const uint16_t pulse) {
    const uint32_t reload = __HAL_TIM_GET_AUTORELOAD(servo->pwm.htim) + 1U;
    const uint32_t ccr = servo_pulse_to_ccr(servo, pulse);

    __HAL_TIM_SET_COMPARE(servo->pwm.htim, servo->pwm.channel, ccr);

    servo->pwm.duty = (float)ccr / (float)reload;   /* 保持 PWM_DRIVES 里的缓存与实际一致 */
    servo->pulse = pulse;
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化舵机驱动（通用流程）
* @param servo   舵机驱动结构体指针
* @param htim    定时器硬件句柄（该定时器需由 CubeMX 配置为 50Hz PWM）
* @param channel PWM 通道
* @param clock   定时器时钟频率 例：TIM4_CLK（APB1 定时器时钟 90MHz）
* @param angle   上电首次输出的角度 单位：度
*/
static void servo_init_common(SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, const uint32_t channel,
                             const uint32_t clock, const float angle) {
    memset(servo, 0, sizeof(SERVO_DRIVES));

    PWM_Init(&servo->pwm, htim, channel, PWM_16BIT, clock);

    servo->counter_clock = (clock == 0U) ? 1000000U : clock / (htim->Init.Prescaler + 1U);

    /* 名义量程，实际可由 Servo_Set_Pulse_Range 按机械结构标定 */
    servo->pulse_min = SERVO_PULSE_MIN;
    servo->pulse_max = SERVO_PULSE_MAX;

    servo->angle_min = SERVO_ANGLE_MIN;
    servo->angle_max = SERVO_ANGLE_MAX;
    servo->angle_trim = 0.0f;
    servo->max_speed = 0.0f;      /* 默认不限速：Set_Angle 立即到位 */
    servo->step = 0.0f;           /* 默认关闭步进模式 */
    servo->period_s = (float)SERVO_TASK_PERIOD_MS * 0.001f;
    servo->reverse = 1;

    servo->angle = servo_angle_clamp(servo, angle);
    servo->angle_target = servo->angle;

    /* 先写比较值再开输出：避免开输出瞬间发出一帧 0us 脉宽，舵机会猛抖一下 */
    servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
    PWM_Start(&servo->pwm);

    servo->enabled = 1;
}

/**
* @brief 初始化舵机驱动，上电直接停在指定角度
* @param servo   舵机驱动结构体指针
* @param htim    定时器硬件句柄（该定时器需由 CubeMX 配置为 50Hz PWM）
* @param channel PWM 通道
* @param clock   定时器时钟频率 例：TIM3_CLK（APB1 定时器时钟 90MHz）
* @param angle   上电首次输出的角度 单位：度，按 [0, 180] 裁剪
* @note  发射机构专用入口：上电第一帧就是 angle，不会先回中位，
*        避免初始化瞬间把推杆顶到弹或顶到机械死点
*/
void Servo_Init_At(SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, const uint32_t channel,
                   const uint32_t clock, const float angle) {
    servo_init_common(servo, htim, channel, clock, angle);
}

/**
* @brief 初始化舵机驱动，上电回到中位 90 度
* @param servo   舵机驱动结构体指针
* @param htim    定时器硬件句柄（该定时器需由 CubeMX 配置为 50Hz PWM）
* @param channel PWM 通道
* @param clock   定时器时钟频率 例：TIM4_CLK（APB1 定时器时钟 90MHz）
* @note  适用于机械臂这类上电回中安全的场合；发射机构请改用 Servo_Init_At
*/
void Servo_Init(SERVO_DRIVES *servo, TIM_HandleTypeDef *htim, const uint32_t channel, const uint32_t clock) {
    servo_init_common(servo, htim, channel, clock, SERVO_ANGLE_CENTER);
}

/**
* @brief 标定脉宽量程
* @param servo     舵机驱动结构体指针
* @param pulse_min 脉宽下限 单位：us
* @param pulse_max 脉宽上限 单位：us
* @note  用于修正舵机个体差异或机械安装角度。会被限制在
*        [SERVO_PULSE_SAFE_MIN, SERVO_PULSE_SAFE_MAX] 内并自动排序
*/
void Servo_Set_Pulse_Range(SERVO_DRIVES *servo, uint16_t pulse_min, uint16_t pulse_max) {
    uint16_t min = (pulse_min < SERVO_PULSE_SAFE_MIN) ? SERVO_PULSE_SAFE_MIN : pulse_min;
    uint16_t max = (pulse_max > SERVO_PULSE_SAFE_MAX) ? SERVO_PULSE_SAFE_MAX : pulse_max;

    if (min > max) {
        const uint16_t swap = min;
        min = max;
        max = swap;
    }

    servo->pulse_min = min;
    servo->pulse_max = max;

    /* 量程变了，当前角度对应的脉宽也变了，立即刷新输出 */
    servo->angle_target = servo_angle_clamp(servo, servo->angle_target);
    servo->angle = servo_angle_clamp(servo, servo->angle);

    if (servo->enabled)
        servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
}

/**
* @brief 设置机械限位
* @param servo     舵机驱动结构体指针
* @param angle_min 限位下限 单位：度
* @param angle_max 限位上限 单位：度
* @note  限位会被裁剪到 [0, 180] 内并自动排序，防止舵机顶死机械结构
*/
void Servo_Set_Limit(SERVO_DRIVES *servo, float angle_min, float angle_max) {
    angle_min = servo_clamp(angle_min, SERVO_ANGLE_MIN, SERVO_ANGLE_MAX);
    angle_max = servo_clamp(angle_max, SERVO_ANGLE_MIN, SERVO_ANGLE_MAX);

    servo->angle_min = (angle_min < angle_max) ? angle_min : angle_max;
    servo->angle_max = (angle_min < angle_max) ? angle_max : angle_min;

    /* 新限位可能比当前角度窄，这里把角度与目标一并收进范围 */
    servo->angle = servo_angle_clamp(servo, servo->angle);
    servo->angle_target = servo_angle_clamp(servo, servo->angle_target);
}

/**
* @brief 设置中位微调
* @param servo 舵机驱动结构体指针
* @param trim  微调量 单位：度，正值脉宽加大
* @note  仅修正安装偏差，限幅 ±SERVO_TRIM_LIMIT 度
*/
void Servo_Set_Trim(SERVO_DRIVES *servo, const float trim) {
    servo->angle_trim = servo_clamp(trim, -SERVO_TRIM_LIMIT, SERVO_TRIM_LIMIT);

    if (servo->enabled)
        servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
}

/**
* @brief 设置旋转方向
* @param servo   舵机驱动结构体指针
* @param reverse 1 正向，-1 反向
*/
void Servo_Set_Reverse(SERVO_DRIVES *servo, const int8_t reverse) {
    servo->reverse = (reverse >= 0) ? 1 : -1;

    if (servo->enabled)
        servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
}

/**
* @brief 设置角速度上限
* @param servo    舵机驱动结构体指针
* @param deg_per_s 角速度上限 单位：度/秒，0 表示不限速
* @note  设置非 0 后 Servo_Set_Angle 只更新目标角度，
*        必须把 Servo_Handler 挂到 SysTick 任务里按 period 周期调用才会真正插补输出
*/
void Servo_Set_Speed(SERVO_DRIVES *servo, const float deg_per_s) {
    servo->max_speed = (deg_per_s > 0.0f) ? deg_per_s : 0.0f;
}

/**
* @brief 开启步进模式
* @param servo 舵机驱动结构体指针
* @param step  单步角度 单位：度，<= 0 表示关闭
* @note  用于按键微调（舵机夹爪、云台细调），配合 Servo_Step 使用
*/
void Servo_Set_Step_Mode(SERVO_DRIVES *servo, const float step) {
    servo->step = (step > 0.0f) ? servo_clamp(step, 0.0f, SERVO_ANGLE_RANGE) : 0.0f;
}

/**
* @brief 设置周期处理间隔
* @param servo     舵机驱动结构体指针
* @param period_ms 间隔 单位：ms，需与 SysTick 任务周期一致
*/
void Servo_Set_Task_Period(SERVO_DRIVES *servo, const uint32_t period_ms) {
    servo->period_s = (period_ms == 0U) ? 0.0f : (float)period_ms * 0.001f;
}

/**
* @brief 设置目标角度
* @param servo 舵机驱动结构体指针
* @param angle 目标角度 单位：度，按机械限位裁剪
* @note  未设置角速度上限时立即输出；设置了角速度上限时只记录目标，
*        由 Servo_Handler 周期插补逐步逼近
*/
void Servo_Set_Angle(SERVO_DRIVES *servo, const float angle) {
    servo->angle_target = servo_angle_clamp(servo, angle);

    if (servo->max_speed <= 0.0f) {
        servo->angle = servo->angle_target;
        servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
    }
}

/**
* @brief 直接按脉宽输出
* @param servo 舵机驱动结构体指针
* @param pulse 脉宽 单位：us，按当前量程裁剪
* @note  跳过角度限位与角速度限制，专用于找舵机中位/端点标定；
*        调用后当前角度由脉宽反算，避免下一次 Servo_Handler 把舵机拉回旧目标
*/
void Servo_Set_Pulse(SERVO_DRIVES *servo, const uint16_t pulse) {
    const uint16_t value = (pulse < servo->pulse_min) ? servo->pulse_min :
                           (pulse > servo->pulse_max) ? servo->pulse_max : pulse;

    servo_output(servo, value);

    servo->angle = Servo_Pulse_To_Angle(servo, value);
    servo->angle_target = servo->angle;
}

/**
* @brief 步进微调
* @param servo     舵机驱动结构体指针
* @param direction 方向：>0 正向走一步，<0 反向走一步
* @note  需先调用 Servo_Set_Step_Mode 设置步长，否则直接返回
*/
void Servo_Step(SERVO_DRIVES *servo, const int8_t direction) {
    if (servo->step <= 0.0f) return;

    const float delta = (direction >= 0) ? servo->step : -servo->step;

    /* 以目标角度为基准累加：连续按键时步数不会因插补未到位而丢失 */
    Servo_Set_Angle(servo, servo->angle_target + delta);
}

/**
* @brief 回到限位中位
* @param servo 舵机驱动结构体指针
*/
void Servo_Move_To_Mid(SERVO_DRIVES *servo) {
    Servo_Set_Angle(servo, 0.5f * (servo->angle_min + servo->angle_max));
}

/**
* @brief 使能输出
* @param servo 舵机驱动结构体指针
*/
void Servo_Enable(SERVO_DRIVES *servo) {
    if (servo->enabled) return;

    servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
    PWM_Start(&servo->pwm);
    servo->enabled = 1;
}

/**
* @brief 关闭输出（卸力）
* @param servo 舵机驱动结构体指针
* @note  停止发送脉宽后舵机不再出力，可以手动扳动，同时也失去位置保持能力
*/
void Servo_Disable(SERVO_DRIVES *servo) {
    PWM_Stop(&servo->pwm);
    servo->enabled = 0;
}

/**
* @brief 角度换算为脉宽
* @param servo 舵机驱动结构体指针
* @param angle 角度 单位：度
* @return 脉宽 单位：us
* @note  换算顺序：限位裁剪 → 方向取反 → 中位微调 → 脉宽线性映射
*/
uint16_t Servo_Angle_To_Pulse(const SERVO_DRIVES *servo, const float angle) {
    const float span = (float)servo->pulse_max - (float)servo->pulse_min;
    float value = servo_angle_clamp(servo, angle);

    if (servo->reverse < 0)
        value = SERVO_ANGLE_RANGE - value;

    value = servo_clamp(value + servo->angle_trim, SERVO_ANGLE_MIN, SERVO_ANGLE_MAX);

    return (uint16_t)((float)servo->pulse_min + value / SERVO_ANGLE_RANGE * span + 0.5f);
}

/**
* @brief 脉宽换算为角度
* @param servo 舵机驱动结构体指针
* @param pulse 脉宽 单位：us
* @return 角度 单位：度
* @note  为 Servo_Angle_To_Pulse 的逆运算，标定时用于把脉宽读数换成角度
*/
float Servo_Pulse_To_Angle(const SERVO_DRIVES *servo, const uint16_t pulse) {
    const float span = (float)servo->pulse_max - (float)servo->pulse_min;

    if (span <= 0.0f) return servo->angle_min;

    const float value = servo_clamp((float)pulse, (float)servo->pulse_min, (float)servo->pulse_max);
    float angle = (value - (float)servo->pulse_min) * SERVO_ANGLE_RANGE / span;

    angle -= servo->angle_trim;

    if (servo->reverse < 0)
        angle = SERVO_ANGLE_RANGE - angle;

    return servo_angle_clamp(servo, angle);
}

/**
* @brief 读取当前输出角度
* @param servo 舵机驱动结构体指针
* @return 角度 单位：度
*/
float Servo_Get_Angle(const SERVO_DRIVES *servo) {
    return servo->angle;
}

/**
* @brief 读取当前输出脉宽
* @param servo 舵机驱动结构体指针
* @return 脉宽 单位：us
*/
uint16_t Servo_Get_Pulse(const SERVO_DRIVES *servo) {
    return servo->pulse;
}

/**
* @brief 判断是否已到达目标
* @param servo 舵机驱动结构体指针
* @return 1 已到位，0 仍在插补
*/
uint8_t Servo_Is_Reached(const SERVO_DRIVES *servo) {
    return (fabsf(servo->angle_target - servo->angle) <= SERVO_ANGLE_EPSILON) ? 1U : 0U;
}

/**
* @brief 周期处理函数：按角速度上限逼近目标角度并输出
* @param servo 舵机驱动结构体指针
* @note  需挂到 SysTick 任务周期调用（周期与 Servo_Set_Task_Period 一致）。
*        未设置角速度上限时本函数只在目标与当前角度不一致时才写一次 CCR
*/
void Servo_Handler(SERVO_DRIVES *servo) {
    if (!servo->enabled) return;

    float delta = servo->angle_target - servo->angle;

    if (servo->max_speed > 0.0f && servo->period_s > 0.0f) {
        const float max_step = servo->max_speed * servo->period_s;

        if (delta > max_step)       delta = max_step;
        else if (delta < -max_step) delta = -max_step;
    }

    if (delta == 0.0f) return;      /* 无变化不重复写寄存器 */

    servo->angle = servo_angle_clamp(servo, servo->angle + delta);
    servo_output(servo, Servo_Angle_To_Pulse(servo, servo->angle));
}

/**
* @brief SysTick 周期任务回调
* @param arg 舵机驱动结构体指针
*/
void Servo_Task_Callback(void *arg) {
    Servo_Handler((SERVO_DRIVES*)arg);
}

#endif /* HAL_TIM_MODULE_ENABLED */
