/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_pid_ff.h"
#include <string.h>

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 对称限幅
* @param value  待限幅数值
* @param limit  限幅绝对值
* @return 限幅后的数值
*/
static float FF_PID_Clamp(float value, float limit) {
    if (value >  limit) return  limit;
    if (value < -limit) return -limit;
    return value;
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化带前馈的 PID 控制器
* @param ff       控制器结构体指针
* @param kp       PID 比例系数
* @param ki       PID 积分系数
* @param kd       PID 微分系数
* @param kff      目标值前馈增益
* @param kff_d    目标变化率前馈增益，不用填 0
* @param ff_lpf   目标变化率低通系数 0~1，1 表示不滤波
* @param max_out  总输出限幅
* @param max_iout 积分限幅
* @param dt       调用周期（秒），必须和实际调用周期一致
* @note  ki/kd 与 user_pid 一致，均为"每采样一次"的增益，不含 dt
*/
void FF_PID_Init(FF_PID_Controller *ff,
                 const float kp, const float ki, const float kd,
                 const float kff, const float kff_d, const float ff_lpf,
                 const float max_out, const float max_iout, const float dt) {
    memset(ff, 0, sizeof(FF_PID_Controller));

    /* ① 反馈部分交给工程 PID */
    PID_Init(&ff->pid, kp, ki, kd, max_out, max_iout);

    /* ② 绑定统一接口 */
    ff->Set_Target = FF_PID_Set_Target;
    ff->Calculate  = FF_PID_Calculate;
    ff->Get_Output = FF_PID_Get_Output;
    ff->Set_MaxOut = FF_PID_Set_MaxOut;
    ff->Get_MaxOut = FF_PID_Get_MaxOut;

    /* ③ 前馈参数 */
    ff->kff    = kff;
    ff->kff_d  = kff_d;
    ff->ff_lpf = (ff_lpf > 0.0f && ff_lpf <= 1.0f) ? ff_lpf : 1.0f;
    ff->ff_ext = 0.0f;

    /* ④ 公共参数 */
    ff->dt      = (dt > 0.0f) ? dt : 0.0f;
    ff->max_out = max_out;
}

/**
* @brief 复位控制器（清积分、微分历史、参考轨迹）
* @param ff       控制器结构体指针
* @param feedback 当前反馈值
*/
void FF_PID_Reset(FF_PID_Controller *ff, const float feedback) {
    ff->pid.err[0] = 0.0f;
    ff->pid.err[1] = 0.0f;
    ff->pid.Pout   = 0.0f;
    ff->pid.Iout   = 0.0f;
    ff->pid.Dout   = 0.0f;
    ff->pid.out    = 0.0f;
    ff->pid.fdb    = feedback;
    ff->pid.set    = ff->set;

    ff->set_dot  = 0.0f;
    ff->ff_out   = 0.0f;
    ff->out      = 0.0f;
    ff->set_last = ff->set;
    ff->started  = 1;
}

/**
* @brief 运行时修改前馈参数
* @param ff     控制器结构体指针
* @param kff    目标值前馈增益
* @param kff_d  目标变化率前馈增益
* @param ff_lpf 目标变化率低通系数 0~1
* @param dt     调用周期（秒）
*/
void FF_PID_Set_FF(FF_PID_Controller *ff, const float kff, const float kff_d,
                   const float ff_lpf, const float dt) {
    ff->kff    = kff;
    ff->kff_d  = kff_d;
    ff->ff_lpf = (ff_lpf > 0.0f && ff_lpf <= 1.0f) ? ff_lpf : 1.0f;
    ff->dt     = (dt > 0.0f) ? dt : 0.0f;
}

/**
* @brief 设置外部模型前馈（重力/摩擦等）
* @param ff     控制器结构体指针
* @param ff_ext 外部前馈量，单位与输出一致
* @note  每次 FF_PID_Calculate 都会把它加到输出上，不用时保持 0
*/
void FF_PID_Set_FFExt(FF_PID_Controller *ff, const float ff_ext) {
    ff->ff_ext = ff_ext;
}

/**
* @brief 获取前馈项输出（调试用）
* @param ff 控制器结构体指针
* @return 最近一次计算的前馈项
*/
float FF_PID_Get_FFOut(const FF_PID_Controller *ff) {
    return ff->ff_out;
}

/* 接口函数实现 --------------------------------------------------------------*/

/**
* @brief 设定目标值
* @param controller 控制器结构体指针
* @param target     目标值
*/
void FF_PID_Set_Target(void *controller, const float target) {
    FF_PID_Controller *ff = (FF_PID_Controller *)controller;

    ff->set = target;
    PID_Set_Target(&ff->pid, target);   /* 内部 PID 也要拿到目标 */
}

/**
* @brief 计算一次控制输出
* @param controller    控制器结构体指针
* @param main_feedback 反馈值（速度环为 rpm）
* @param sub_feedback  串级用，本模块忽略
* @return 总输出 = 前馈 + 反馈
*/
float FF_PID_Calculate(void *controller, const float main_feedback, const float sub_feedback) {
    FF_PID_Controller *ff = (FF_PID_Controller *)controller;

    /* ---------- 1. 参考轨迹微分（只给前馈用） ---------- */
    if (ff->started == 0) {
        ff->set_last = ff->set;        /* 首拍不产生微分尖峰 */
        ff->started  = 1;
    }

    if (ff->dt > 0.0f) {
        const float raw_dot = (ff->set - ff->set_last) / ff->dt;
        ff->set_dot += ff->ff_lpf * (raw_dot - ff->set_dot);
    } else {
        ff->set_dot = 0.0f;            /* 未设置 dt，不启用微分前馈 */
    }
    ff->set_last = ff->set;

    /* ---------- 2. 反馈部分：交给工程 PID ---------- */
    const float pid_out = PID_Calculate(&ff->pid, main_feedback, sub_feedback);

    /* ---------- 3. 前馈部分：模型逆 ---------- */
    ff->ff_out = ff->kff   * ff->set
               + ff->kff_d * ff->set_dot
               + ff->ff_ext;

    /* ---------- 4. 合成 + 输出限幅 ---------- */
    ff->out = FF_PID_Clamp(ff->ff_out + pid_out, ff->max_out);

    return ff->out;
}

/**
* @brief 获取总输出
* @param controller 控制器结构体指针
* @return 总输出
*/
float FF_PID_Get_Output(void *controller) {
    return ((FF_PID_Controller *)controller)->out;
}

/**
* @brief 设置总输出限幅
* @param controller 控制器结构体指针
* @param max_out    最大输出限幅值
*/
void FF_PID_Set_MaxOut(void *controller, const float max_out) {
    FF_PID_Controller *ff = (FF_PID_Controller *)controller;

    ff->max_out     = max_out;
    ff->pid.max_out = max_out;         /* 内部 PID 同步限幅 */
}

/**
* @brief 获取总输出限幅
* @param controller 控制器结构体指针
* @return 最大输出限幅值
*/
float FF_PID_Get_MaxOut(void *controller) {
    return ((FF_PID_Controller *)controller)->max_out;
}
