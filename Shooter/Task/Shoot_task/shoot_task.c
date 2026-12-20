#include "FreeRTOS.h"
#include "task.h"

#include "shoot_task.h"
#include "system.h"
#include "Shooter_state.h"

void ShootTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        /* 只有 FINE（云台慢档）才允许发射机构工作；PROTECT/LOCKED 一律释放。
         * 这里再判一次 rc_state，和 State_ForceStop() 形成双保险。 */
        if ((state.rc_state == FINE) && (state.shoot_state == READY))
        {
            Shoot_Ready();
        }
        else if ((state.rc_state == FINE) && (state.shoot_state == PUSH))
        {
            Shoot_Push();
        }
        else if ((state.rc_state == FINE) && (state.shoot_state == LOAD))
        {
            Shoot_Load();
        }
        else
        {
            Shoot_Block();
        }

        Shoot_Run();

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
