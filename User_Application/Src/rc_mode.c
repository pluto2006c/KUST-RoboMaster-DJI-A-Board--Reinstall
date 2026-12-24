/* 包含头文件 ----------------------------------------------------------------*/
#include "../../User_Application/rc_mode.h"

#include "bsp.h"

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 拨轮数据限幅与死区处理
* @param value 拨轮数据 (-660 ~ 660)
* @return 死区内返回 0，其余限幅到 -660 ~ 660
*/
static int16_t rc_mode_wheel_filter(const int16_t value) {
    if (value > -30 && value < 30) return 0;

    if (value > 660)  return 660;
    if (value < -660) return -660;

    return value;
}

/**
* @brief 读取拨轮数据
* @param dbus 遥控器驱动结构体指针
* @return 过滤后的拨轮值 (-660 ~ 660)
*/
static int16_t rc_mode_read_wheel(const DBUS_DRIVES *dbus) {
    return rc_mode_wheel_filter(dbus->roll);
}

/**
* @brief 读取左拨杆对应的目标状态
* @param dbus 遥控器驱动结构体指针
* @return 目标状态：上 = 发射，中 = 底盘，下 = 机械臂
*/
static RC_MODE rc_mode_read_switch(const DBUS_DRIVES *dbus) {
    if (dbus->sw1 == RC_SWITCH_UP)   return RC_MODE_LAUNCH;
    if (dbus->sw1 == RC_SWITCH_DOWN) return RC_MODE_ARM;
    return RC_MODE_CHASSIS;
}

/**
* @brief 状态进入处理
* @param rc_mode 模式驱动结构体指针
* @param mode    进入的状态
* @note  切入发射档时清掉触发标志和上一拍拨轮值，避免拨轮停在触发位置时误触发射
*/
static void rc_mode_state_enter(RC_MODE_DRIVE *rc_mode, const RC_MODE mode) {
    if (mode == RC_MODE_LAUNCH) {
        rc_mode->fire_request = 0;
        rc_mode->last_wheel = rc_mode->wheel;
    } else if (mode == RC_MODE_ARM) {
        rc_mode->wheel_output = 0;
    } else {
        /* 底盘档：预留 */
        rc_mode->wheel_output = 0;
    }
}

/**
* @brief 状态退出处理
* @param rc_mode 模式驱动结构体指针
* @param mode    退出的状态
*/
static void rc_mode_state_exit(RC_MODE_DRIVE *rc_mode, const RC_MODE mode) {
    if (mode == RC_MODE_LAUNCH) {
        rc_mode->fire_request = 0;
    }

    rc_mode->wheel_output = 0;
}

/**
* @brief 各状态下的拨轮效果
* @param rc_mode 模式驱动结构体指针
* @param mode    当前状态
* @param wheel   过滤后的拨轮值 (-660 ~ 660)
* @note  发射档：拨轮从阈值以下推过阈值（上升沿）产生一次 fire_request，按住不会连发；
*        底盘档：拨轮值放到 wheel_output 供底盘逻辑使用；
*        机械臂档：拨轮值放到 wheel_output 供机械臂逻辑使用。
*/
static void rc_mode_state_update(RC_MODE_DRIVE *rc_mode, const RC_MODE mode, const int16_t wheel) {
    if (mode == RC_MODE_LAUNCH) {
        rc_mode->wheel_output = 0;

        if (wheel >= 300 && rc_mode->last_wheel < 300) {
            rc_mode->fire_request = 1;
        }
    } else if (mode == RC_MODE_CHASSIS) {
        rc_mode->wheel_output = wheel;
    } else if (mode == RC_MODE_ARM) {
        rc_mode->wheel_output = wheel;
    } else {
        rc_mode->wheel_output = 0;
    }
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化遥控器模式驱动
* @param rc_mode 模式驱动结构体指针
* @param dbus    遥控器数据源
* @param task    SysTick 周期任务
* @note  上电默认底盘档，不触发发射也不占用机械臂
*/
void RC_Mode_Init(RC_MODE_DRIVE *rc_mode, DBUS_DRIVES *dbus, SysTick_Task *task) {
    rc_mode->dbus = dbus;
    rc_mode->task = task;
    rc_mode->mode = RC_MODE_CHASSIS;
    rc_mode->last_mode = RC_MODE_CHASSIS;
    rc_mode->pending_mode = RC_MODE_CHASSIS;
    rc_mode->debounce_count = 0;
    rc_mode->is_changed = 0;
    rc_mode->wheel = 0;
    rc_mode->last_wheel = 0;
    rc_mode->wheel_output = 0;
    rc_mode->fire_request = 0;
    /* 用函数参数而不是全局 user_rc_mode/user_rc_mode_task，多实例时也能各自调度 */
    if (task != NULL) {
        SysTick_InitTask(task, rc_mode, 0, 10,
                       Task_REPEAT, RC_Mode_Task_Callback);
        SysTick_StartTask(task);
    }
}

/**
* @brief 刷新遥控器状态机
* @param rc_mode 模式驱动结构体指针
* @note  左拨杆状态需连续保持 3 个周期才切换状态，
*        避免拨杆抖动误切；每个周期都按当前状态处理一次拨轮输入。
*/
void RC_Mode_Update(RC_MODE_DRIVE *rc_mode) {
    if (rc_mode == NULL || rc_mode->dbus == NULL) return;

    rc_mode->wheel = rc_mode_read_wheel(rc_mode->dbus);

    const RC_MODE target_mode = rc_mode_read_switch(rc_mode->dbus);

    if (target_mode == rc_mode->mode) {
        rc_mode->pending_mode = target_mode;
        rc_mode->debounce_count = 0;
    } else if (target_mode != rc_mode->pending_mode) {
        rc_mode->pending_mode = target_mode;
        rc_mode->debounce_count = 0;
    } else {
        if (++rc_mode->debounce_count >= 3) {
            rc_mode->debounce_count = 0;
            rc_mode->last_mode = rc_mode->mode;
            rc_mode_state_exit(rc_mode, rc_mode->mode);
            rc_mode->mode = target_mode;
            rc_mode_state_enter(rc_mode, rc_mode->mode);
            rc_mode->is_changed = 1;
        }
    }

    rc_mode_state_update(rc_mode, rc_mode->mode, rc_mode->wheel);
    rc_mode->last_wheel = rc_mode->wheel;
}

/**
* @brief SysTick 周期任务回调
* @param arg 模式驱动结构体指针
*/
void RC_Mode_Task_Callback(void *arg) {
    RC_Mode_Update((RC_MODE_DRIVE*)arg);
}

/**
* @brief 获取当前遥控器状态
* @param rc_mode 模式驱动结构体指针
* @return 当前状态，空指针时返回底盘档
*/
RC_MODE RC_Mode_Get(const RC_MODE_DRIVE *rc_mode) {
    if (rc_mode == NULL) return RC_MODE_CHASSIS;
    return rc_mode->mode;
}

/**
* @brief 查询是否发生状态切换
* @param rc_mode 模式驱动结构体指针
* @return 1 表示本周期发生了切换（读取后自动清除），0 表示未切换
*/
uint8_t RC_Mode_Is_Changed(RC_MODE_DRIVE *rc_mode) {
    const uint8_t is_changed = rc_mode->is_changed;
    rc_mode->is_changed = 0;
    return is_changed;
}

/**
* @brief 获取当前过滤后的拨轮值
* @param rc_mode 模式驱动结构体指针
* @return 拨轮值 (-660 ~ 660)，空指针返回 0
*/
int16_t RC_Mode_Get_Wheel(const RC_MODE_DRIVE *rc_mode) {
    if (rc_mode == NULL) return 0;
    return rc_mode->wheel;
}

/**
* @brief 获取当前状态下的拨轮输出
* @param rc_mode 模式驱动结构体指针
* @return 底盘/机械臂档为过滤后的拨轮值，发射档为 0，空指针返回 0
*/
int16_t RC_Mode_Get_Wheel_Output(const RC_MODE_DRIVE *rc_mode) {
    if (rc_mode == NULL) return 0;
    return rc_mode->wheel_output;
}

/**
* @brief 读取并清除发射档拨轮触发标志
* @param rc_mode 模式驱动结构体指针
* @return 1 表示发射档拨轮刚推过阈值，0 表示无触发
*/
uint8_t RC_Mode_Is_Fire(RC_MODE_DRIVE *rc_mode) {
    const uint8_t fire = rc_mode->fire_request;
    rc_mode->fire_request = 0;
    return fire;
}

/**
* @brief 计算底盘速度指令
* @param rc_mode 模式驱动结构体指针
* @param command 底盘速度指令输出
* @note  仅在底盘档输出摇杆速度；其余状态下输出 0，保证底盘停机保位。
*        底盘控制周期内应先调用本函数，再调用底盘运动学解算，例如：
*            RC_CHASSIS_COMMAND command;
*            RC_Chassis_Command(&user_rc_mode, &command);
*            MecanumChassis_Kinematics(&chassis, command.vx, command.vy, command.omega);
*            MecanumChassis_Set_Motor_Target(&chassis);
*        注意 omega 单位是 圈/秒；若接 SwerveChassis_Kinematics(需要 rad/s)，传 command.omega * 2π
*/
void RC_Chassis_Command(const RC_MODE_DRIVE *rc_mode, RC_CHASSIS_COMMAND *command) {
    command->vx = 0.0f;
    command->vy = 0.0f;
    command->omega = 0.0f;

    if (rc_mode == NULL || rc_mode->dbus == NULL) return;
    if (rc_mode->mode != RC_MODE_CHASSIS || rc_mode->dbus->sw1 != RC_SWITCH_MID) return;

    const DBUS_DRIVES *dbus = rc_mode->dbus;

    /* 左摇杆整体判定死区。车体坐标前为正 X、左为正 Y，后续解算等比限速。 */
    if (!RC_Left_Stick_Centered(dbus)) {
        command->vx =  dbus->ch3 * (3.0f / 660.0f);
        command->vy = -dbus->ch2 * (3.0f / 660.0f);
    }
    /* 右摇杆水平 ch0 控旋转：摇杆原始值 0~660 线性对应 0~1.5 圈/秒，
     * 满杆 ±660 正好等于 MecanumChassis_Init 里配置的 max_omega = 1.5 圈/秒 */
    command->omega = (float)dbus->ch0 / 660.0f * 1.5f;
    if (command->omega >  1.5f) command->omega =  1.5f;
    if (command->omega < -1.5f) command->omega = -1.5f;
}
