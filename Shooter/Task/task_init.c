#include "FreeRTOS.h"
#include "task.h"

#include "system.h"
#include "statemachine.h"
#include "motor_init.h"
#include "can.h"
#include "usb_device.h"
#include "can_transmit.h"
#include "gymba_task.h"
#include "shoot_task.h"
#include "Remote_task.h"
#include "task_decision.h"

/* 任务句柄（与 system.h 中的 extern 声明一一对应） */
TaskHandle_t GymbaTaskHandle    = NULL;
TaskHandle_t ShootTaskHandle    = NULL;
TaskHandle_t CANTransmitHandle  = NULL;
TaskHandle_t UARTTransmitHandle = NULL;
TaskHandle_t DecisionTaskHandle = NULL;
TaskHandle_t RemoteTaskHandle   = NULL;

static void CreateRequiredTask(TaskFunction_t entry, const char *name, uint16_t stack,
                               UBaseType_t priority, TaskHandle_t *handle)
{
    const BaseType_t result = xTaskCreate(entry, name, stack, NULL, priority, handle);
    configASSERT(result == pdPASS);
    if (result != pdPASS)
    {
        /* Scheduler is suspended: no partially created actuator task may run. */
        taskDISABLE_INTERRUPTS();
        for (;;) {}
    }
}

/*
 * 由 freertos.c 中的 osThreadDef(defaultTask, TaskInit, ...) 创建。
 * 注意：这里负责一次性的板级/应用初始化，然后创建各个功能任务，
 * 因此本函数返回类型必须是 void、参数为 void const *，并且不能是 static。
 */
void TaskInit(void const *argument)
{
    (void)argument;

    MX_USB_DEVICE_Init();
    MotorInit();
    CANInit();
    //UARTinit();
    Remote_Init();
    StateInit();
    Gymba_Init();
    Shoot_Init();

    vTaskSuspendAll();
    CreateRequiredTask(GymbaTask, "GymbaTask_", GYMBA_YASK_SIZE, GYMBA_YASK_PRIORITY, &GymbaTaskHandle);
    CreateRequiredTask(ShootTask, "ShootTask_", SHOOT_TASK_SIZE, SHOOT_TASK_PRIORITY, &ShootTaskHandle);
    CreateRequiredTask(CANTransmit, "CANTransmit_", CAN_TRANSMIT_SIZE, CAN_TRANSMIT_PRIORITY, &CANTransmitHandle);
    CreateRequiredTask(RemoteTask, "RemoteTask_", REMOTE_TASK_SIZE, REMOTE_TASK_PRIORITY, &RemoteTaskHandle);
    //(void)xTaskCreate(UARTTransmit, "UARTTransmit_", UART_TRANSMIT_SIZE, NULL, UART_TRANSMIT_PRIORITY, &UARTTransmitHandle);
    CreateRequiredTask(DecisionTask, "DecisionTask_", TASK_DECISION_SIZE, TASK_DECISION_PRIORITY, &DecisionTaskHandle);
    (void)xTaskResumeAll();

    vTaskDelete(NULL);
}
