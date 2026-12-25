/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_systick.h"

/* 私有变量 ------------------------------------------------------------------*/
static SysTick_Task *systick_tasks[MAX_SYSTICK_TASK] = {0};
static uint8_t task_count = 0;

/* 函数实现 ------------------------------------------------------------------*/

/**
 * @brief 初始化（并注册）一个 SysTick 任务
 * @param Task:   任务结构体指针（必须是静态存储期，不能是栈变量）
 * @param arg:    回调函数参数
 * @param delay:  延迟时间 单位：ms
 * @param period: 周期时间，仅对重复任务有效 单位：ms
 * @param mode:   任务模式
 * @param callback 回调函数
 * @note  同一个任务重复注册只更新配置，不重复占用表项；
 *        任务表满（MAX_SYSTICK_TASK）时丢弃本次注册，不越界。
 */
void SysTick_InitTask(SysTick_Task *Task, void *arg, const uint32_t delay, const uint32_t period, const TaskMode mode, const SysTick_Callback callback) {
    if (Task == NULL || callback == NULL) return;
    if (mode == Task_REPEAT && period == 0) return;   /* 周期为 0 会每个 tick 都触发 */

    /* 已经注册过（例如模块 init 里注册、main 里又注册一次）：只更新配置 */
    uint8_t is_registered = 0;
    for (uint8_t i = 0; i < task_count; i++) {
        if (systick_tasks[i] == Task) {
            is_registered = 1;
            break;
        }
    }

    if (!is_registered) {
        if (task_count >= MAX_SYSTICK_TASK) return;
        systick_tasks[task_count] = Task;
        task_count++;
    }

    Task->arg = arg;
    Task->delay = delay;
    Task->period = period;
    Task->counter = 0;
    Task->mode = mode;
    Task->state = Task_STOPPED;
    Task->callback = callback;
}

/**
 * @brief 开始 SysTick 任务
 * @param Task: 任务结构体指针
 */
void SysTick_StartTask(SysTick_Task *Task) {
    if (Task == NULL) return;
    Task->state = Task_RUNNING;
}

/**
 * @brief 停止 SysTick 任务
 * @param Task: 任务结构体指针
 */
void SysTick_StopTask(SysTick_Task *Task) {
    if (Task == NULL) return;
    Task->state = Task_STOPPED;
}

/**
 * @brief 重置 SysTick 任务
 * @param Task: 任务结构体指针
 */
void SysTick_ResetTask(SysTick_Task *Task) {
    if (Task == NULL) return;
    Task->counter = 0;
    Task->state = Task_RUNNING;
}

/**
 * @brief 从任务表中移除一个任务
 * @param Task: 任务结构体指针
 * @note  移除后该任务不再被调度；结构体本身不被清除，可重新 Init 再用。
 */
void SysTick_DeleteTask(SysTick_Task *Task) {
    if (Task == NULL) return;

    for (uint8_t i = 0; i < task_count; i++) {
        if (systick_tasks[i] == Task) {
            task_count--;
            systick_tasks[i] = systick_tasks[task_count];
            systick_tasks[task_count] = NULL;
            Task->state = Task_STOPPED;
            return;
        }
    }
}

/**
 * @brief  SysTick 任务处理函数
 * @note  该函数需要在 SysTick_Handler 中调用
 */
void SysTick_Handle(void) {
    for (uint8_t i = 0; i < task_count; i++) {
        SysTick_Task *task = systick_tasks[i];

        if (task->state == Task_STOPPED) {
            continue;
        }

        task->counter++;

        // 达到延迟（首次）或周期阈值时触发回调
        if (task->counter >= task->delay) {
            task->callback((void *)task->arg);

            switch (task->mode) {
                case Task_ONCE:
                    task->state = Task_STOPPED;
                    break;
                case Task_REPEAT:
                    task->counter = 0;
                    task->delay = task->period;  // 首次按 delay 触发，之后按 period 周期触发
                    break;
            }
        }
    }
}
