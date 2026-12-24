#ifndef KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
#define KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../User_Architect/user_systick.h"

/* 常量定义 ------------------------------------------------------------------*/

/* 类型定义 ------------------------------------------------------------------*/
typedef enum {
    KEY_RELEASED = 0,
    KEY_PRESSED,
    KEY_PRESSED_LONG,
    KEY_PRESSED_CONTINUOUS
} KEY_STATE;

typedef struct{
    GPIO_TypeDef *GPIOx;
    uint16_t GPIO_Pin;
    KEY_STATE state;
    SysTick_Task *key_systick;
    uint16_t time;
   // const uint16_t (*key)[2];
} KEY_DRIVES;;
/* 函数声明 ------------------------------------------------------------------*/


#endif //KUST_ROBOMASTER_DJI_A_BOARD_MAIN_KEY_H
