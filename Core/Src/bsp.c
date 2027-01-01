/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp.h"
#include <string.h>
#include <stdio.h>
#include "../../User_Algorithm/user_coord.h"


/* 主循环注册表 --------------------------------------------------------------*/
void (*loop_event[MAX_LOOP_EVENT])(void) = {0};
uint8_t loop_event_num = 0;

void LOOP_EVENT_Handle(void) {
    for (uint8_t event_index = 0 ; event_index < loop_event_num ; event_index++) {
        loop_event[event_index]();
    }
}

/* JScope ------------------------------------------------------------------*/
JScope_Transmit_t jscope_transmit = {0};
uint8_t JScope_RTT_UpBuffer[BUFFER_SIZE_UP] = {0};

/* 接口定义 --------------------------------------------------------------------*/

// 调试串口
UART_DRIVES user_debug_uart = {0};
UART_DRIVES user_uart_3 = {0};

// 状态灯
LED_DRIVES user_red_led = {0};
LED_DRIVES user_green_led = {0};

// can 总线
CAN_DRIVES user_can_1 = {0};
CAN_DRIVES user_can_2 = {0};

void user_can_2_callback(void * user_can) {
    const CAN_DRIVES *can = (CAN_DRIVES*)user_can;
    uint8_t receive_data[8];

    memcpy(receive_data, can->rx_msg.Data, 8);

}

// 蜂鸣器
BUZZER_DRIVES user_buzzer_1 = {0};

// 舵机（发射机构推弹）
SERVO_DRIVES user_launcher_servo = {0};

// 发射机构
LAUNCHER_DRIVE user_launcher = {0};
SysTick_Task user_launcher_task = {0};

// 启动音乐
STARTUP_MUSIC_DRIVES user_startup_music = {0};
SysTick_Task user_startup_music_task = {0};


// LED 闪烁
SysTick_Task LED_Blink_Task = {0};
void LED_Blink_Callback(void *arg) {
    const LED_DRIVES* led = (LED_DRIVES*)arg;
    LED_Toggle(led);
}

// 大疆电机
DJI_MOTOR_DRIVES user_top_motor    = {0};
DJI_MOTOR_DRIVES user_bottom_motor = {0};
DJI_MOTOR_DRIVES user_left_motor   = {0};
DJI_MOTOR_DRIVES user_right_motor  = {0};


//遥控器
DBUS_DRIVES user_dbus ={0};

// 遥控器左拨杆三档状态机（上=发射 / 中=底盘 / 下=机械臂）
RC_MODE_DRIVE user_rc_mode = {0};
SysTick_Task user_rc_mode_task = {0};

// 机械臂
ARM_DRIVE user_arm = {0};
SysTick_Task user_arm_task = {0};



//舵机
MY_SERVO_DRIVES user_my_servo = {0};
SysTick_Task user_my_servo_task = {0};

/* --- 摩擦轮组（3 个 M3508，CAN1 / ID 1、2、3）--- */
PID_Controller         my_pid[3]      = {0};
Feedforward_Controller my_ff[3]       = {0};
Parallel_Controller    my_parallel[3] = {0};
DJI_MOTOR_DRIVES       my_motors[3]   = {0};

/* --- 麦轮底盘（CAN2：FL=3、RL=4、RR=1、FR=2）--- */
PID_Controller      chassis_pid_fl = {0};
PID_Controller      chassis_pid_rl = {0};
PID_Controller      chassis_pid_rr = {0};
PID_Controller      chassis_pid_fr = {0};
DJI_MOTOR_DRIVES    chassis_motor_fl = {0};
DJI_MOTOR_DRIVES    chassis_motor_rl = {0};
DJI_MOTOR_DRIVES    chassis_motor_rr = {0};
DJI_MOTOR_DRIVES    chassis_motor_fr = {0};
MecanumChassisState chassis = {0};

/* 装脑袋 / 头部舵机（TIM4_CH1 / PD12，连续旋转型） */
MY_HEAD_DRIVES user_head = {0};
SysTick_Task user_head_task = {0};

/* 底盘遥控任务（5 ms 周期，main.c 里 SysTick_InitTask 注册） */
SysTick_Task chassis_rc_task = {0};

/**
 * @brief 底盘遥控周期回调：遥控速度指令 -> 麦轮逆解 -> 下发轮速 -> 功率分配
 * @param arg 未使用（任务注册时传 NULL）
 * @note  运行在 SysTick 中断里，只做纯计算 + 写目标值，不做阻塞操作。
 *        不在底盘档时 RC_Chassis_Command() 输出 0，四轮回零、停机保位。
 */
void Chassis_Rc_Cb(void *arg) {
    (void)arg;

    RC_CHASSIS_COMMAND command;
    RC_Chassis_Command(&user_rc_mode, &command);

    /* RC_Chassis_Command 输出的 omega 已经是 圈/秒，麦轮逆解也用 圈/秒，直接传 */
    MecanumChassis_Kinematics(&chassis, command.vx, command.vy, command.omega);
    MecanumChassis_Set_Motor_Target(&chassis);
    MecanumChassis_Power_Allocate(&chassis);
}

//上台阶
/* 左右台阶轮达妙电机 + 外置 LADRC 位置环（CAN2 左 id=5/回报 0x21 右 id=6/回报 0x22） */
DM_MOTOR_DRIVES DM_motor_left = {0};           /* 左台阶轮达妙电机驱动 */
DM_MOTOR_DRIVES DM_motor_right = {0};          /* 右台阶轮达妙电机驱动 */
FF_PID_Controller DM_motor_left_ff = {0};   /* 左台阶轮 PID+静态前馈（重力/摩擦查表） 输出 mA */
FF_PID_Controller DM_motor_right_ff = {0};  /* 右台阶轮 PID+静态前馈 输出 mA */
RefFilter DM_left_ref  = {0};   /* 左台阶轮 S 形给定（防超调） */
RefFilter DM_right_ref = {0};   /* 右台阶轮 S 形给定 */

/* 反馈角探针 Get_Angle 帧 已减 angle_offset 调试观察必须 float */
float DM_motor_left_angle = 0.0f;   /* 左电机当前角 deg */
float DM_motor_right_angle = 0.0f;  /* 右电机当前角 deg */

/* 台阶轮运动序列状态 SysTick 1ms 更新 共用时间戳+左右独立启动 */
uint32_t DM_step_seq_ms      = 0;    /* 共用时间戳 ms 任一侧就绪后自增 */
uint8_t  DM_left_seq_inited  = 0;    /* 左序列已启动 1=已采样起点可下发 */
uint8_t  DM_right_seq_inited = 0;    /* 右序列已启动 1=已采样起点可下发 */
float    DM_left_start       = 0.0f; /* 左序列起点角 deg 启动瞬间采样 */
float    DM_right_start      = 0.0f; /* 右序列起点角 deg 启动瞬间采样 */
float    DM_left_target      = 0.0f; /* 左序列目标角 deg 限幅后下发 */
float    DM_right_target     = 0.0f; /* 右序列目标角 deg 限幅后下发 */