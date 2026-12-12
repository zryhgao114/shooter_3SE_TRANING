#include "task_decision.h"
#include "FreeRTOS.h"
#include "task.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "MG6012-i8.h"

void DecisionTask(void *argument)
{
    (void)argument;

    for(;;)
    {
        DJI3508_Judge();
        DM4310_Judge();
        DM6006_Judge();
        MG6012_Judge();

        StateUpdate();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
