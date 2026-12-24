/* 包含头文件 ----------------------------------------------------------------*/
#include "../launcher.h"

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化发射机构
* @param launcher 发射机构驱动结构体指针
* @param servo    推弹舵机驱动结构体指针
* @param htim     定时器硬件句柄（TIM8）
* @param channel  舵机 PWM 通道（TIM8_CH4 / PI2）
* @param clock    定时器时钟频率 TIM8_CLK (Hz)
* @param task     SysTick 周期任务
* @note  上电直接停在待发位，不回中位：位置舵机上电回中会把推杆顶出去，
*        可能直接把弹打出去或顶死推杆；同时默认不放行（armed = 0），
*        必须显式 Launcher_Set_Armed 才能发射
*/
void Launcher_Init(LAUNCHER_DRIVE *launcher, SERVO_DRIVES *servo, TIM_HandleTypeDef *htim,
                   const uint32_t channel, const uint32_t clock, SysTick_Task *task) {
    launcher->servo = servo;
    launcher->task = task;
    launcher->state = LAUNCHER_READY;

    launcher->angle_ready = LAUNCHER_ANGLE_READY;
    launcher->angle_push = LAUNCHER_ANGLE_PUSH;

    launcher->hold_ms = LAUNCHER_HOLD_MS;
    launcher->interval_ms = LAUNCHER_INTERVAL_MS;
    launcher->timeout_ms = LAUNCHER_TIMEOUT_MS;

    launcher->timer_ms = 0;
    launcher->shot_count = 0;
    launcher->armed = 0;
    launcher->dbus = NULL;
    launcher->rc_last_fire = 0;

    Servo_Init_At(servo, htim, channel, clock, launcher->angle_ready);
    Servo_Set_Speed(servo, LAUNCHER_MAX_SPEED);
}

/**
* @brief 设置待发位与推弹位
* @param launcher    发射机构驱动结构体指针
* @param angle_ready 待发位角度 单位：度
* @param angle_push  推弹位角度 单位：度
* @note  两个角度会被舵机机械限位裁剪；处于待发状态时会立刻把推杆移回待发位
*/
void Launcher_Set_Position(LAUNCHER_DRIVE *launcher, const float angle_ready, const float angle_push) {
    launcher->angle_ready = angle_ready;
    launcher->angle_push = angle_push;

    if (launcher->state == LAUNCHER_READY)
        Servo_Set_Angle(launcher->servo, launcher->angle_ready);
}

/**
* @brief 设置节拍参数
* @param launcher    发射机构驱动结构体指针
* @param hold_ms     推弹位保持时间 单位：ms
* @param interval_ms 两发之间最短间隔 单位：ms
*/
void Launcher_Set_Timing(LAUNCHER_DRIVE *launcher, const uint16_t hold_ms, const uint16_t interval_ms) {
    launcher->hold_ms = (hold_ms == 0U) ? 1U : hold_ms;
    launcher->interval_ms = interval_ms;
}

/**
* @brief 设置推杆角速度上限
* @param launcher  发射机构驱动结构体指针
* @param deg_per_s 角速度上限 单位：度/秒，0 表示不限速（推杆瞬间到位）
* @note  推弹速度决定初速稳定性：太快容易卡弹/电流冲击，太慢会被摩擦轮碾过
*/
void Launcher_Set_Speed(LAUNCHER_DRIVE *launcher, const float deg_per_s) {
    Servo_Set_Speed(launcher->servo, deg_per_s);
}

/**
* @brief 设置发射许可
* @param launcher 发射机构驱动结构体指针
* @param armed    1 允许发射，0 禁止发射
* @note  建议与裁判系统发射允许、摩擦轮转速到位、拨杆状态等条件串起来
*/
void Launcher_Set_Armed(LAUNCHER_DRIVE *launcher, const uint8_t armed) {
    launcher->armed = armed ? 1U : 0U;
}

/**
* @brief 绑定遥控器
* @param launcher 发射机构驱动结构体指针
* @param dbus     遥控器驱动结构体指针，NULL 表示解除绑定
* @note  绑定后 Launcher_Task_Callback 会先刷新遥控器输入再跑状态机，
*        操作方式：右拨杆 sw2 拨到下放行，右摇杆 ch1 推一次打一发
*/
void Launcher_Bind_RC(LAUNCHER_DRIVE *launcher, DBUS_DRIVES *dbus) {
    launcher->dbus = dbus;
    launcher->rc_last_fire = 0;
}

/**
* @brief 读取发射摇杆通道数据
* @param dbus 遥控器驱动结构体指针
* @return 通道数据 (-660 ~ 660)
*/
static int16_t launcher_rc_read(const DBUS_DRIVES *dbus) {
    switch (LAUNCHER_RC_FIRE_CHANNEL) {
        case 0:  return dbus->ch0;
        case 1:  return dbus->ch1;
        case 2:  return dbus->ch2;
        default: return dbus->ch3;
    }
}

/**
* @brief 刷新遥控器输入
* @param launcher 发射机构驱动结构体指针
* @note  两个动作：
*        1. sw2 拨到下 -> 放行，其余位置 -> 立即撤许可（安全开关）
*        2. 摇杆推过阈值 -> 打一发，用边沿检测保证"推一次一发"，
*           否则摇杆停在触发位置会连发
*/
void Launcher_RC_Update(LAUNCHER_DRIVE *launcher) {
    if (launcher->dbus == NULL) return;

    launcher->armed = (launcher->dbus->sw2 == RC_SWITCH_DOWN) ? 1U : 0U;

    const int16_t stick = (int16_t)(launcher_rc_read(launcher->dbus) * LAUNCHER_RC_FIRE_DIRECTION);
    const uint8_t fire = (stick > LAUNCHER_RC_FIRE_THRESHOLD) ? 1U : 0U;

    if (fire && !launcher->rc_last_fire)
        (void)Launcher_Fire(launcher);

    launcher->rc_last_fire = fire;
}

/**
* @brief 请求发射一发
* @param launcher 发射机构驱动结构体指针
* @return 1 已接受，0 被拒绝（未放行 / 上一发未完成 / 处于冷却）
* @note  非阻塞：只置目标角度并切换状态，实际推弹由 Launcher_Handler 完成
*/
uint8_t Launcher_Fire(LAUNCHER_DRIVE *launcher) {
    if (!launcher->armed) return 0;
    if (launcher->state != LAUNCHER_READY) return 0;

    Servo_Set_Angle(launcher->servo, launcher->angle_push);

    launcher->state = LAUNCHER_PUSHING;
    launcher->timer_ms = 0;
    launcher->shot_count++;

    return 1;
}

/**
* @brief 中止当前动作，立即回待发位
* @param launcher 发射机构驱动结构体指针
* @note  卡弹、急停、切模式时调用；回位过程仍受角速度上限约束
*/
void Launcher_Abort(LAUNCHER_DRIVE *launcher) {
    Servo_Set_Angle(launcher->servo, launcher->angle_ready);

    launcher->timer_ms = 0;

    if (launcher->state != LAUNCHER_READY)
        launcher->state = LAUNCHER_RETURNING;
}

/**
* @brief 发射机构周期处理函数
* @param launcher 发射机构驱动结构体指针
* @note  必须挂在 SysTick 任务上周期调用（周期 = LAUNCHER_TASK_PERIOD_MS）。
*        推程/回程都带超时保护：卡弹导致到位检测永远不满足时，超时后强制回位，
*        避免舵机长时间堵转发热
*/
void Launcher_Handler(LAUNCHER_DRIVE *launcher) {
    switch (launcher->state) {
        case LAUNCHER_READY:
            break;

        case LAUNCHER_PUSHING:
            launcher->timer_ms += LAUNCHER_TASK_PERIOD_MS;

            if (Servo_Is_Reached(launcher->servo) || launcher->timer_ms >= launcher->timeout_ms) {
                launcher->state = LAUNCHER_HOLDING;
                launcher->timer_ms = 0;
            }
            break;

        case LAUNCHER_HOLDING:
            launcher->timer_ms += LAUNCHER_TASK_PERIOD_MS;

            if (launcher->timer_ms >= launcher->hold_ms) {
                Servo_Set_Angle(launcher->servo, launcher->angle_ready);
                launcher->state = LAUNCHER_RETURNING;
                launcher->timer_ms = 0;
            }
            break;

        case LAUNCHER_RETURNING:
            launcher->timer_ms += LAUNCHER_TASK_PERIOD_MS;

            if (Servo_Is_Reached(launcher->servo) || launcher->timer_ms >= launcher->timeout_ms) {
                launcher->state = LAUNCHER_COOLDOWN;
                launcher->timer_ms = 0;
            }
            break;

        case LAUNCHER_COOLDOWN:
            launcher->timer_ms += LAUNCHER_TASK_PERIOD_MS;

            if (launcher->timer_ms >= launcher->interval_ms)
                launcher->state = LAUNCHER_READY;
            break;

        default:
            launcher->state = LAUNCHER_READY;
            break;
    }

    /* 状态机在前、插补输出在后：本周期算出的目标角度这一拍就能发出去 */
    Servo_Handler(launcher->servo);
}

/**
* @brief SysTick 周期任务回调
* @param arg 发射机构驱动结构体指针
*/
void Launcher_Task_Callback(void *arg) {
    LAUNCHER_DRIVE *launcher = (LAUNCHER_DRIVE*)arg;

    Launcher_RC_Update(launcher);   /* 未绑定遥控器时内部直接返回 */
    Launcher_Handler(launcher);
}

/**
* @brief 查询是否可以立即发射
* @param launcher 发射机构驱动结构体指针
* @return 1 已放行且推杆在待发位，0 不可发射
*/
uint8_t Launcher_Is_Ready(const LAUNCHER_DRIVE *launcher) {
    return (launcher->armed && launcher->state == LAUNCHER_READY) ? 1U : 0U;
}

/**
* @brief 查询累计发射次数
* @param launcher 发射机构驱动结构体指针
* @return 发射次数
*/
uint32_t Launcher_Get_Shot_Count(const LAUNCHER_DRIVE *launcher) {
    return launcher->shot_count;
}
