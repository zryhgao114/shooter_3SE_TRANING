#ifndef MOTOR_SAFETY_H
#define MOTOR_SAFETY_H

#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
    TickType_t start;
    TickType_t last;
    uint8_t active;
} MotorSafetyTimer_t;

/* Feedback cadence is not the task period. Break continuity after a feedback gap. */
static inline uint16_t MotorSafetyDuration(MotorSafetyTimer_t *timer, uint8_t condition,
                                          uint32_t timeout_ms)
{
    const TickType_t tick = xTaskGetTickCount();
    if (!condition)
    {
        timer->active = 0U;
        return 0U;
    }
    if (!timer->active || (TickType_t)(tick - timer->last) >= pdMS_TO_TICKS(timeout_ms))
    {
        timer->start = tick;
        timer->active = 1U;
    }
    timer->last = tick;
    const uint32_t ms = (uint32_t)(tick - timer->start) * portTICK_PERIOD_MS;
    return (uint16_t)(ms > 65535U ? 65535U : ms);
}

#endif
