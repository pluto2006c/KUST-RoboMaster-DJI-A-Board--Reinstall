#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_PID_FF_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_PID_FF_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "user_controller.h"
#include "user_pid.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 带前馈的 PID 控制器
* @note  内嵌工程 PID 负责反馈，额外叠加前馈项：
*        out = kff*set + kff_d*set_dot + ff_ext + PID(set - fdb)
*        user_pid.h / user_pid.c 保持原样，不受影响。
*/
typedef struct {
    CONTROLLER_INTERFACE_FUNC      /* 控制器接口函数，可直接传给 DJI_Motor_Init */

    PID_Controller pid;            /* 反馈部分：复用 user_pid */

    /* ---- 前馈参数 ---- */
    float kff;                     /* 目标值前馈增益 */
    float kff_d;                   /* 目标变化率前馈增益，不用填 0 */
    float ff_lpf;                  /* 目标变化率低通系数 0~1，1 表示不滤波 */
    float ff_ext;                  /* 外部模型前馈（重力/摩擦等），用户可写 */

    /* ---- 参考轨迹 ---- */
    float set;                     /* 当前目标值 */
    float set_last;                /* 上一拍目标值 */
    float set_dot;                 /* 目标变化率（滤波后） */
    uint8_t started;               /* 首拍标志，防止上电微分尖峰 */

    /* ---- 公共 ---- */
    float dt;                      /* 调用周期（秒），0 表示不启用微分前馈 */
    float max_out;                 /* 总输出限幅 */
    float ff_out;                  /* 前馈项输出（调试用） */
    float out;                     /* 总输出 */
} FF_PID_Controller;

/* 函数声明 ------------------------------------------------------------------*/
void  FF_PID_Init(FF_PID_Controller *ff,
                  float kp, float ki, float kd,
                  float kff, float kff_d, float ff_lpf,
                  float max_out, float max_iout, float dt);

void  FF_PID_Reset(FF_PID_Controller *ff, float feedback);

void  FF_PID_Set_FF(FF_PID_Controller *ff, float kff, float kff_d, float ff_lpf, float dt);

void  FF_PID_Set_FFExt(FF_PID_Controller *ff, float ff_ext);

float FF_PID_Get_FFOut(const FF_PID_Controller *ff);

/* 接口函数声明 --------------------------------------------------------------*/
void  FF_PID_Set_Target(void *controller, float target);
float FF_PID_Calculate(void *controller, float main_feedback, float sub_feedback);
float FF_PID_Get_Output(void *controller);
void  FF_PID_Set_MaxOut(void *controller, float max_out);
float FF_PID_Get_MaxOut(void *controller);

#endif // KUST_ROBOMASTER_DJI_A_BOARD_MAIN_USER_PID_FF_H
