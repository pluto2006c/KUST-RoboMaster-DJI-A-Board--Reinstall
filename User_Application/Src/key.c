#include "bsp.h"
#ifdef HAL_TIM_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include "../key.h"
#include "../../User_Architect/user_systick.h"

/* 私有函数声明 --------------------------------------------------------------*/
static void Key_Update(void *arg);
/* 函数体 --------------------------------------------------------------------*/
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
            if (key->time >= 500) {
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
            if (key->time >= 500) {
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
            if (key->time >= 500) {
                key->time = 0;
            }
        }
    }
}

void Key_Init(KEY_DRIVES *key, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, SysTick_Task *key_systick) {
    key->GPIOx = GPIOx;
    key->GPIO_Pin = GPIO_Pin;
    key->state = KEY_RELEASED;
    key->key_systick = key_systick;
    key->time = 0;

    SysTick_InitTask(key_systick, (void *)key, 10, 10, Task_REPEAT, Key_Update);
    SysTick_StartTask(key_systick);
}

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
