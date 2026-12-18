"""Compile real controller/driver/state-machine sources with host RTOS/CAN stubs."""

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
typedef void *TaskHandle_t;
typedef void *QueueHandle_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#endif
""",
    "task.h": """
#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
void vTaskDelay(TickType_t ticks);
""",
    "queue.h": """
#include "FreeRTOS.h"
int xQueueSend(QueueHandle_t queue, const void *item, TickType_t ticks);
""",
    "can.h": """
#ifndef TEST_CAN_H
#define TEST_CAN_H
#include "queue.h"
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
extern CAN_Instance_t CAN_Instance[3];
#endif
""",
}


def main():
    tree = ET.parse(PROJECT)
    includes = tree.find(".//Cads/VariousControls/IncludePath").text.split(";")
    include_dirs = [(PROJECT.parent / p.replace("\\", "/")).resolve() for p in includes]
    sources = [
        ROOT / "Shooter/Application/ADRC/adrc.c",
        ROOT / "Shooter/Application/PID/PID.c",
        ROOT / "Shooter/Hardware/DM6006/DM6006.c",
        ROOT / "Shooter/Hardware/MG6012-i8/MG6012-i8.c",
        ROOT / "Shooter/Application/StateMachine/GymbaState/Gymba_state.c",
        ROOT / "tests/test_gimbal_adrc.c",
    ]
    assert tree.find(".//File[FileName='adrc.c']") is not None
    with tempfile.TemporaryDirectory(prefix="shooter-adrc-") as tmp:
        tmp = Path(tmp)
        for name, contents in STUBS.items():
            (tmp / name).write_text(contents, encoding="utf-8")
        for yaw, pitch in ((1, 1), (0, 0), (1, 0), (0, 1)):
            exe = tmp / f"test_{yaw}_{pitch}.exe"
            cmd = [
                "gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-function", "-I", str(tmp),
                f"-DGYMBA_YAW_USE_ADRC={yaw}", f"-DGYMBA_PITCH_USE_ADRC={pitch}",
            ]
            for directory in include_dirs:
                cmd += ["-I", str(directory)]
            subprocess.run(cmd + list(map(str, sources)) + ["-lm", "-o", str(exe)],
                           check=True, timeout=30)
            subprocess.run([str(exe)], check=True, timeout=15)


if __name__ == "__main__":
    main()
