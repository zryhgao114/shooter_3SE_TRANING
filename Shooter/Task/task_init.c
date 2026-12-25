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
#include "RM_studio_task.h"
#include "RM_Studio.h"
#include "Data_Collect.h"
#include "safety.h"

/*
 * USB CDC 默认关闭：本板上 OTG_HS 内核软复位 (GRSTCTL.CSRST) 不能完成，
 * HAL_PCD_Init 失败会进入 Error_Handler，导致后续所有任务都无法创建。
 * 应用代码没有使用 CDC，RM Studio 走 UART10/UART7。需要 USB 时定义为 1。
 */
#ifndef ENABLE_USB_CDC
#define ENABLE_USB_CDC 0
#endif

/* 任务句柄（与 system.h 中的 extern 声明一一对应） */
TaskHandle_t GymbaTaskHandle       = NULL;
TaskHandle_t ShootTaskHandle       = NULL;
TaskHandle_t CANTransmitHandle     = NULL;
TaskHandle_t DecisionTaskHandle    = NULL;
TaskHandle_t RemoteTaskHandle      = NULL;
TaskHandle_t RM_StudioTaskHandle   = NULL;

/*
 * 由 freertos.c 中的 osThreadDef(defaultTask, TaskInit, ...) 创建。
 * 注意：这里负责一次性的板级/应用初始化，然后创建各个功能任务，
 * 因此本函数返回类型必须是 void、参数为 void const *，并且不能是 static。
 */
void TaskInit(void const *argument)
{
    (void)argument;

    #if COLLECET_FLAG == 0
#if ENABLE_USB_CDC
    MX_USB_DEVICE_Init();
#endif
    MotorInit();
    Safety_Init();
    CANInit();
    Remote_Init();
    StateInit();
    Gymba_Init();
    Shoot_Init();
    RM_StudioBoardInit();

    (void)xTaskCreate(GymbaTask,       "GymbaTask_",      GYMBA_YASK_SIZE,         NULL, GYMBA_YASK_PRIORITY,           &GymbaTaskHandle);
    (void)xTaskCreate(ShootTask,       "ShootTask_",      SHOOT_TASK_SIZE,         NULL, SHOOT_TASK_PRIORITY,           &ShootTaskHandle);
    (void)xTaskCreate(CANTransmit,     "CANTransmit_",    CAN_TRANSMIT_SIZE,       NULL, CAN_TRANSMIT_PRIORITY,       &CANTransmitHandle);
    (void)xTaskCreate(RemoteTask,      "RemoteTask_",     REMOTE_TASK_SIZE,        NULL, REMOTE_TASK_PRIORITY,         &RemoteTaskHandle);
    (void)xTaskCreate(DecisionTask,    "DecisionTask_",   TASK_DECISION_SIZE,      NULL, TASK_DECISION_PRIORITY,     &DecisionTaskHandle);
    (void)xTaskCreate(RM_StudioTask,   "RM_StudioTask_",  RM_STUDIOTASK_SIZE,      NULL, RM_STUDIOTASK_PRIORITY,    &RM_StudioTaskHandle);

    #elif COLLECET_FLAG == 1
#if ENABLE_USB_CDC
    MX_USB_DEVICE_Init();
#endif
    CANInit();
    RM_StudioBoardInit();
    if (!DataCollect_Init())
    {
        vTaskDelete(NULL);
        return;
    }

    (void)xTaskCreate(RM_StudioTask,       "RM_StudioTask_",        RM_STUDIOTASK_SIZE,         NULL, RM_STUDIOTASK_PRIORITY,       &RM_StudioTaskHandle);
    (void)xTaskCreate(DataCollectBenchTask,"DataCollectBenchTask_", DATACOLLECTBENCH_TASK_SIZE, NULL, DATACOLLECTBENCH_TASK_PRIORITY, NULL);
    #endif

    vTaskDelete(NULL);
}
