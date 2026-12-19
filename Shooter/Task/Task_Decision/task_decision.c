#include "task_decision.h"
#include "FreeRTOS.h"
#include "task.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "DM4310_pitch.h"

void DecisionTask(void *argument)
{
    (void)argument;

    for(;;)
    {
        DJI3508_Judge();
        DM4310_Judge();
        DM6006_Judge();
        DM4310_PitchJudge();

        StateUpdate();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
