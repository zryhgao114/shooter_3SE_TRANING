#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "system.h"
#include "Data_Collect.h"
#include "RM_studio_task.h"

void TaskInit(void const *argument);
CAN_Instance_t CAN_Instance[CAN_COUNT];
static FDCAN_HandleTypeDef controllers[CAN_COUNT];
static TaskFunction_t entries[4];
static int task_count;
static int create_fail;
static unsigned deletes, notifications, tx_count, pitch_enabled;
static TickType_t tick;
static jmp_buf worker_idle;

void MX_USB_DEVICE_Init(void) {}
void RM_StudioBoardInit(void) {}
void RM_StudioTask(void *argument) { (void)argument; }
void CANInit(void)
{
    for (unsigned i = 0; i < CAN_COUNT; ++i)
        CAN_Instance[i].can = &controllers[i];
}
BaseType_t xTaskCreate(TaskFunction_t entry, const char *name, uint16_t stack,
                      void *argument, UBaseType_t priority, TaskHandle_t *handle)
{
    (void)name; (void)stack; (void)argument; (void)priority;
    if (create_fail) return pdFALSE;
    assert(task_count < 4);
    entries[task_count++] = entry;
    if (handle) *handle = (TaskHandle_t)entry;
    return pdPASS;
}
void vTaskDelete(TaskHandle_t task) { (void)task; ++deletes; }
void vTaskSuspend(TaskHandle_t task) { (void)task; assert(0); }
void vTaskResume(TaskHandle_t task) { (void)task; assert(0); }
TickType_t xTaskGetTickCount(void) { return tick; }
void vTaskDelay(TickType_t delay) { tick += delay; }
BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    assert(task != NULL);
    ++notifications;
    return pdPASS;
}
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t wait)
{
    (void)clear; (void)wait;
    if (notifications) { --notifications; return 1U; }
    longjmp(worker_idle, 1);
}
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait)
{
    (void)queue; (void)item; (void)wait;
    return pdFALSE;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(
    FDCAN_HandleTypeDef *can, FDCAN_TxHeaderTypeDef *header, uint8_t *data)
{
    assert(can != NULL && header->DataLength == 8U);
    ++tx_count;
    if (header->Identifier == 0x001U && data[0] == 0xFFU && data[7] == 0xFCU)
        ++pitch_enabled;
    return HAL_OK;
}

int main(void)
{
    create_fail = 1;
    TaskInit(NULL);
    assert(task_count == 0 && deletes == 1U);
    create_fail = 0;
    TaskInit(NULL);
    assert(task_count == 3 && deletes == 2U);
    assert(entries[0] == DataCollect_Task);
    assert(entries[1] == RM_StudioTask);
    assert(entries[2] == DataCollectBenchTask);
    assert(DataCollect_Init() && task_count == 3);

    DataCollect_Config_t config = {
        .motor = DATA_COLLECT_MOTOR_PITCH,
        .wave = DATA_COLLECT_WAVE_STEP,
        .offset = 0.0f, .amplitude = 0.2f,
        .pre_ms = 2U, .duration_ms = 3U
    };
    assert(DataCollect_Start(&config));
    assert(!DataCollect_Start(&config));
    if (setjmp(worker_idle) == 0) entries[0](NULL);
    assert(DataCollect_GetState() == DATA_COLLECT_STATE_DONE);
    assert(!DataCollect_IsRunning());
    assert(pitch_enabled == 1U && tx_count > 0U);
    assert(g_data_collect_input == 0.0f && g_data_collect_tx_errors == 0U);
    assert(DataCollect_Start(&config));
    DataCollect_Stop();
    if (setjmp(worker_idle) == 0) entries[0](NULL);
    assert(DataCollect_GetState() == DATA_COLLECT_STATE_STOPPED);
    puts("PASS: collection startup linkage, creation failure, excitation, completion and stop");
    return 0;
}
