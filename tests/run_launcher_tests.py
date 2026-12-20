"""Host regression tests for launcher control/protection (main 12.16 logic + new pitch driver + CAN wiring).

Compiles the real control/HAL-agnostic application sources with small FreeRTOS/CAN stubs.
"""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "Shooter/MDK-ARM/dm_mcV610.uvprojx"

STUBS = {
    "FreeRTOS.h": """
#ifndef TEST_FREERTOS_H
#define TEST_FREERTOS_H
#include <stdint.h>
#include <stddef.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef void *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);
typedef void *QueueHandle_t;
typedef void *QueueSetHandle_t;
typedef void *QueueSetMemberHandle_t;
#define pdPASS 1
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portTICK_PERIOD_MS 1U
#define portMAX_DELAY 0xFFFFFFFFU
#define configASSERT(x) ((void)(x))
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif
""",
    "task.h": """
#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
TickType_t xTaskGetTickCountFromISR(void);
void vTaskDelay(TickType_t ticks);
void vTaskDelete(TaskHandle_t task);
void vTaskSuspend(TaskHandle_t task);
void vTaskResume(TaskHandle_t task);
void vTaskDelayUntil(TickType_t *last, TickType_t period);
BaseType_t xTaskCreate(TaskFunction_t entry, const char *name, uint16_t stack,
                      void *arg, UBaseType_t priority, TaskHandle_t *handle);
BaseType_t xTaskNotifyGive(TaskHandle_t task);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t wait);
""",
    "queue.h": """
#include "FreeRTOS.h"
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait);
QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size);
QueueSetHandle_t xQueueCreateSet(UBaseType_t len);
BaseType_t xQueueAddToSet(QueueHandle_t q, QueueSetHandle_t set);
QueueSetMemberHandle_t xQueueSelectFromSet(QueueSetHandle_t set, TickType_t wait);
""",
    "can.h": """
#ifndef TEST_CAN_H
#define TEST_CAN_H
#include <stdbool.h>
#include "queue.h"
#include "fdcan.h"
#define CAN_COUNT 2U
typedef struct {
    void *can;
    uint32_t id;
    uint8_t data[8];
    uint8_t dlc;
    uint8_t is_extended;
} CAN_TxFrame_t;
typedef struct {
    void *can;
    uint32_t rx_fifo;
    QueueHandle_t tx_queue;
} CAN_Instance_t;
extern CAN_Instance_t CAN_Instance[CAN_COUNT];
void CANInit(void);
void CAN_Tx(void);
bool Send_Data(FDCAN_HandleTypeDef *can, uint32_t id, const uint8_t *data, uint8_t dlc, uint8_t is_extended);
void Can1Received_infoHandle(uint32_t stdid, uint8_t adata[]);
void Can2Received_infoHandle(uint32_t stdid, uint8_t adata[]);
#endif
""",
    "portmacro.h": """
#ifndef TEST_PORTMACRO_H
#define TEST_PORTMACRO_H
#define portMAX_DELAY 0xFFFFFFFFU
#endif
""",
    "fdcan.h": """
#ifndef TEST_FDCAN_H
#define TEST_FDCAN_H
#include <stdint.h>
typedef struct { int dummy; } FDCAN_HandleTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
typedef struct {
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t RxFrameType;
    uint32_t DataLength;
} FDCAN_RxHeaderTypeDef;
typedef struct {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef int HAL_StatusTypeDef;
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2;
#define FDCAN_RX_FIFO0 0U
#define FDCAN_RX_FIFO1 1U
#define FDCAN_CFG_RX_FIFO0 0U
#define FDCAN_CFG_RX_FIFO1 1U
#define FDCAN_FILTER_MASK 0U
#define FDCAN_FILTER_TO_RXFIFO0 0U
#define FDCAN_FILTER_TO_RXFIFO1 1U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1U
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE 2U
#define FDCAN_REJECT 0U
#define FDCAN_ACCEPT_IN_RX_FIFO1 1U
#define FDCAN_REJECT_REMOTE 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_REMOTE_FRAME 1U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_NO_TX_EVENTS 0U
#define HAL_OK 0
#define HAL_ERROR 1
#define FDCAN1_IT0_IRQn 1
#define FDCAN2_IT1_IRQn 2
void HAL_NVIC_SetPriority(int irq, uint32_t pre, uint32_t sub);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t it, uint32_t buf);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_FDCAN_ConfigFifoWatermark(FDCAN_HandleTypeDef *h, uint32_t fifo, uint32_t wm);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t nr, uint32_t nre, uint32_t rr, uint32_t rre);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *hdr, uint8_t *data);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t its);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *h, uint32_t its);
#endif
""",
    # Fake CMSIS / HAL for RM Studio host tests
    "main.h": """
#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
typedef struct { volatile uint32_t gState, RxState; } UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0U
#define HAL_UART_STATE_BUSY 1U
#define HAL_OK 0
#define HAL_ERROR 1
typedef struct { volatile uint32_t CYCCNT; volatile uint32_t CTRL; } DWT_Type;
typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
extern DWT_Type test_dwt;
extern CoreDebug_Type test_coredebug;
extern uint32_t SystemCoreClock;
#define DWT (&test_dwt)
#define CoreDebug (&test_coredebug)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#ifdef __cplusplus
extern "C" {
#endif
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout);
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t v);
#ifdef __cplusplus
}
#endif
#endif
""",
    "usart.h": """
#include "main.h"
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart10;
""",
    "cmsis_os.h": """
#include <stdint.h>
void osDelay(uint32_t ms);
""",
}

LAUNCHER_SOURCES = [
    "Shooter/Application/PID/PID.c",
    "Shooter/Hardware/DM4310/DM4310.c",
    "Shooter/Hardware/DM4310/DM4310_pitch.c",
    "Shooter/Hardware/DM6006/DM6006.c",
    "Shooter/Hardware/DJI3508/DJI3508.c",
    "Shooter/Application/StateMachine/GymbaState/Gymba_state.c",
    "Shooter/Application/StateMachine/ShooterState/Shooter_state.c",
    "Shooter/Application/StateMachine/statemachine.c",
    "Shooter/Hardware/motor_init.c",
    "tests/test_launcher.c",
]


def include_dirs():
    tree = ET.parse(PROJECT)
    includes = tree.find(".//Cads/VariousControls/IncludePath").text.split(";")
    return [(PROJECT.parent / p.replace("\\", "/")).resolve() for p in includes]


def write_stubs(folder):
    for name, content in STUBS.items():
        (folder / name).write_text(content, encoding="utf-8")


def main():
    with tempfile.TemporaryDirectory(prefix="shooter-launcher-") as folder:
        folder = Path(folder)
        write_stubs(folder)
        exe = folder / "launcher.exe"
        cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               "-I", str(folder)]
        for directory in include_dirs():
            cmd += ["-I", str(directory)]
        subprocess.run(cmd + [str(ROOT / s) for s in LAUNCHER_SOURCES] +
                       ["-lm", "-o", str(exe)], check=True, timeout=60)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
