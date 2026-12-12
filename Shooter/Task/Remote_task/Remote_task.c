#include "Remote_Control.h"
#include "FreeRTOS.h"
#include "task.h"

void RemoteTask(void *argument)
{
    (void)argument;
    
    for (;;)
    {
        Remote_Update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}