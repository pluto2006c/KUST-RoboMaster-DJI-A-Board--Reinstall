/* 包含头文件 ----------------------------------------------------------------*/
#include "user_ref_filter.h"
#include <math.h>

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化参考发生器
* @param f     结构体指针
* @param vmax  巡航速度上限 deg/s
* @param amax  加减速度 deg/s^2
* @param x0    初始参考值
*/
void RefFilter_Init(RefFilter *f, const float vmax, const float amax, const float x0) {
    f->vmax = vmax;
    f->amax = amax;
    f->pos = x0;
    f->vel = 0.0f;
    f->target = x0;
}

/**
* @brief 设定终点目标
* @param f       结构体指针
* @param target  终点值
*/
void RefFilter_Set(RefFilter *f, const float target) {
    f->target = target;
}

/**
* @brief 推进一拍，返回当前平滑参考值
* @param f   结构体指针
* @param dt  调用周期 秒
* @return 当前参考值
* @note  允许速度 = min(vmax, sqrt(2*amax*|e|))，方向恒指向目标且能随时刹停，
*        速度以 amax 斜坡趋近允许速度 → 加减速段为 S 形、匀速段平稳、
*        有限时间零速到位（无超调、无尾段爬行顶压）
*/
float RefFilter_Update(RefFilter *f, const float dt) {
    const float e = f->target - f->pos;

    /* 到点吸附：消除离散积分残差 */
    if (fabsf(e) < 0.01f && fabsf(f->vel) < 1.0f) {
        f->pos = f->target;
        f->vel = 0.0f;
        return f->pos;
    }

    const float dir = (e >= 0.0f) ? 1.0f : -1.0f;
    /* 允许速度：vmax 与"剩余距离能刹停"取小 */
    float v_allow = sqrtf(2.0f * f->amax * fabsf(e));
    if (v_allow > f->vmax) v_allow = f->vmax;
    const float v_cmd = v_allow * dir;

    /* 以 amax 斜坡趋近允许速度 */
    if (f->vel < v_cmd) {
        f->vel += f->amax * dt;
        if (f->vel > v_cmd) f->vel = v_cmd;
    } else {
        f->vel -= f->amax * dt;
        if (f->vel < v_cmd) f->vel = v_cmd;
    }

    f->pos += f->vel * dt;
    return f->pos;
}
