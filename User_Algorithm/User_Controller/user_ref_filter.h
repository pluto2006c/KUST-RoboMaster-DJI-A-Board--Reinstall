#ifndef USER_REF_FILTER_H
#define USER_REF_FILTER_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 梯形速度剖面参考发生器（S 形给定，防 PID 超调）
* @note  速度受 vmax 限幅、且始终按"能在剩余距离刹停"约束（sqrt(2*a*|e|)），
*        加减速段均以 amax 斜坡过渡——巡航段速度稳定、临近目标才减速、
*        有限时间零速到位（无渐近爬行，不会长时间顶压止点），结构上无超调
*/
typedef struct {
    float vmax;    /* 巡航速度上限 deg/s */
    float amax;    /* 加减速度 deg/s^2 */
    float pos;     /* 当前参考值 */
    float vel;     /* 参考速度 deg/s */
    float target;  /* 终点目标值 */
} RefFilter;

/* 函数声明 ------------------------------------------------------------------*/
void  RefFilter_Init(RefFilter *f, float vmax, float amax, float x0);
void  RefFilter_Set(RefFilter *f, float target);
float RefFilter_Update(RefFilter *f, float dt);

#endif /* USER_REF_FILTER_H */
