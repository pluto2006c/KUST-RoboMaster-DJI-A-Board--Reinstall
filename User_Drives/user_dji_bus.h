#ifndef USER_DJI_BUS_H
#define USER_DJI_BUS_H
#include "main.h"
#ifdef HAL_UART_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "../../Core/Inc/bsp_config.h"

/* 宏定义 --------------------------------------------------------------------*/
/* DBUS 单帧固定 18 字节，DMA 按帧长搬运；两者必须一致，
   否则 DMA 会往 18 字节的缓冲区里写更多数据，越界踩到后面的静态变量 */
#define DBUS_MAX_LEN      (18)
#define DBUS_BUF_LEN      (18)

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 大疆遥控器数据结构体
*/
typedef struct {
    UART_HandleTypeDef* huart;   /* UART 硬件句柄 */
    uint8_t is_update;           /* 数据更新标志 */
    uint32_t frame_count;        /* 接收帧计数，每收到一帧加 1，供多个使用者检测新数据 */
    int16_t ch0;                 /* 通道 0 数据 右手水平 (-660 ~ 660) */
    int16_t ch1;                 /* 通道 1 数据 右手垂直 (-660 ~ 660) */
    int16_t ch2;                 /* 通道 2 数据 左手水平 (-660 ~ 660) */
    int16_t ch3;                 /* 通道 3 数据 左手竖直 (-660 ~ 660) */
    int16_t roll;                /* 左上拨轮，第 16~17 字节 (-660 ~ 660) */
    uint8_t sw1;                 /* 左侧开关状态 */
    uint8_t sw2;                 /* 右侧开关状态 */
} DBUS_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void DBUS_Init(DBUS_DRIVES* user_dbus, UART_HandleTypeDef* huart);
void DBUS_Handler(const UART_HandleTypeDef* huart);

#endif /* HAL_UART_MODULE_ENABLED */
#endif //USER_DJI_BUS_H
