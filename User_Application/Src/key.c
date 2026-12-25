#include "bsp.h"
#ifdef HAL_TIM_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include "../key.h"
#include "../../User_Architect/user_systick.h"

/* 私有函数声明 --------------------------------------------------------------*/
static void Key_Update(void *arg);
/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 按键状态机周期扫描（SysTick 任务回调）
* @param arg 按键驱动结构体指针
* @note  低电平有效：读到 GPIO_PIN_RESET 表示按下，GPIO_PIN_SET 表示松开；
*        各状态按住累计 500ms 触发一次转移：
*        PRESSED ->(500ms)-> PRESSED_LONG ->(500ms)-> PRESSED_CONTINUOUS，
*        松开任意时刻都回 KEY_RELEASED
*/
void Key_Update(void *arg) {
    KEY_DRIVES *key = (KEY_DRIVES *)arg;

    if (key->state == KEY_RELEASED) {
        if (HAL_GPIO_ReadPin(key->GPIOx, key->GPIO_Pin) == GPIO_PIN_RESET) {
            key->state = KEY_PRESSED;
            key->time = 0;
        }
    } else if (key->state == KEY_PRESSED) {
        if (HAL_GPIO_ReadPin(key->GPIOx, key->GPIO_Pin) == GPIO_PIN_SET) {
            key->state = KEY_RELEASED;
            key->time = 0;
        } else {
            key->time += key->key_systick->period;
            if (key->time >= 500) {              /* 按住累计 500ms 判定为长按 */
                key->state = KEY_PRESSED_LONG;
                key->time = 0;
            }
        }
    } else if (key->state == KEY_PRESSED_LONG) {
        if (HAL_GPIO_ReadPin(key->GPIOx, key->GPIO_Pin) == GPIO_PIN_SET) {
            key->state = KEY_RELEASED;
            key->time = 0;
        } else {
            key->time += key->key_systick->period;
            if (key->time >= 500) {              /* 长按后再持续 500ms 进入持续按住 */
                key->state = KEY_PRESSED_CONTINUOUS;
                key->time = 0;
            }
        }
    } else if (key->state == KEY_PRESSED_CONTINUOUS) {
        if (HAL_GPIO_ReadPin(key->GPIOx, key->GPIO_Pin) == GPIO_PIN_SET) {
            key->state = KEY_RELEASED;
            key->time = 0;
        } else {
            key->time += key->key_systick->period;
            if (key->time >= 500) {              /* 持续按住时每 500ms 复位一次计时 */
                key->time = 0;
            }
        }
    }
}

/**
* @brief 初始化按键驱动并注册周期扫描任务
* @param key         按键驱动结构体指针
* @param GPIOx       按键所在 GPIO 端口
* @param GPIO_Pin    按键所在 GPIO 引脚
* @param key_systick 周期任务（10ms 扫描一次）
*/
void Key_Init(KEY_DRIVES *key, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, SysTick_Task *key_systick) {
    key->GPIOx = GPIOx;
    key->GPIO_Pin = GPIO_Pin;
    key->state = KEY_RELEASED;
    key->key_systick = key_systick;
    key->time = 0;

    SysTick_InitTask(key_systick, (void *)key, 10, 10, Task_REPEAT, Key_Update);
    SysTick_StartTask(key_systick);
}

/**
* @brief 手动设置按键状态
* @param key   按键驱动结构体指针
* @param state 目标按键状态，非法值回退为 KEY_RELEASED
*/
void Key_SetState(KEY_DRIVES *key, KEY_STATE state) {
    key->state = state;
    key->time = 0;

    switch (state) {
        case KEY_RELEASED:
            break;
        case KEY_PRESSED:
            break;
        case KEY_PRESSED_LONG:
            break;
        case KEY_PRESSED_CONTINUOUS:
            break;
        default:
            key->state = KEY_RELEASED;
            key->time = 0;
            break;
    }

}
#endif
