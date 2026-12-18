#include "FreeRTOS.h"
#include "task.h"

#include "gymba_task.h"
#include "system.h"
#include "Gymba_state.h"
#include "DM4310_pitch.h"

void GymbaTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        /* 前两个函数只把 state 里的速度写进云台结构体；
         * 其余情况释放；真正的 1ms 控制在 Gymba_Run() 里。 */
        if (state.rc_state == ROUGH)
        {
            Gymba_Rough();
        }
        else if (state.rc_state == FINE)
        {
            Gymba_Fine();
        }
        else
        {
            Gymba_Release();
        }

        Gymba_Run();
       
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
