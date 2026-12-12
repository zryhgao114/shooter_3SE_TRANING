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

    (void)xTaskCreate(GymbaTask,   "GymbaTask_",   GYMBA_YASK_SIZE,   NULL, GYMBA_YASK_PRIORITY,     &GymbaTaskHandle);
    (void)xTaskCreate(ShootTask,   "ShootTask_",   SHOOT_TASK_SIZE,   NULL, SHOOT_TASK_PRIORITY,     &ShootTaskHandle);
    (void)xTaskCreate(CANTransmit, "CANTransmit_", CAN_TRANSMIT_SIZE, NULL, CAN_TRANSMIT_PRIORITY, &CANTransmitHandle);
    (void)xTaskCreate(RemoteTask,  "RemoteTask_",  REMOTE_TASK_SIZE,  NULL, REMOTE_TASK_PRIORITY,   &RemoteTaskHandle);
    //(void)xTaskCreate(UARTTransmit, "UARTTransmit_", UART_TRANSMIT_SIZE, NULL, UART_TRANSMIT_PRIORITY, &UARTTransmitHandle);
    (void)xTaskCreate(DecisionTask, "DecisionTask_", TASK_DECISION_SIZE, NULL, TASK_DECISION_PRIORITY, &DecisionTaskHandle);

    vTaskDelete(NULL);
}
