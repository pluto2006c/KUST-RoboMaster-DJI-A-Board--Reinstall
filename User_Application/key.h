#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Architect/user_systick.h"

/* 常量定义 ------------------------------------------------------------------*/

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 按键状态枚举
*/
typedef enum {
    KEY_RELEASED = 0,        /* 松开 */
    KEY_PRESSED,             /* 按下：按住未满 500ms */
    KEY_PRESSED_LONG,        /* 长按：持续按住超过 500ms */
    KEY_PRESSED_CONTINUOUS   /* 持续按住：长按后再过 500ms 进入，之后每 500ms 复位计时 */
} KEY_STATE;

/**
* @brief 按键驱动结构体
*/
typedef struct{
    GPIO_TypeDef *GPIOx;       /* 按键所在 GPIO 端口 */
    uint16_t GPIO_Pin;         /* 按键所在 GPIO 引脚 */
    KEY_STATE state;           /* 当前按键状态 */
    SysTick_Task *key_systick; /* 周期检测任务 */
    uint16_t time;             /* 当前状态累计时间 单位：ms */
   // const uint16_t (*key)[2];
} KEY_DRIVES;;
/* 函数声明 ------------------------------------------------------------------*/


#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
