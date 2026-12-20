#include "motor_init.h"
#include <string.h>
#include "DJI3508.h"
#include "DM6006.h"
#include "DM4310.h"
#include "DM4310_pitch.h"

void MotorInit(void)
{
    DJIMotorInit();
    DM6006_MotorInit(&DM6006);
    DM4310_MotorInit(&DM4310);
    DM4310_PitchInit();
}

void Motor_ResetRuntime(motor_t *mot)
{
    if (mot == NULL) return;

    /* 只清运行期数据，不清 type/id/CAN_id/dir/mode/减速比/PID 指针等配置 */
    memset(&mot->feedback, 0, sizeof(mot->feedback));
    mot->error_id         = 0U;
    mot->initcirnum       = 0;
    mot->realcirnum       = 0;
    mot->initangle        = 0.0f;
    mot->realangle        = 0.0f;
    mot->realrotationrate = 0.0f;
    mot->targetcirnum     = 0;
    mot->targetangle      = 0.0f;
    mot->targetrotationrate = 0.0f;
    mot->out              = 0.0f;
    mot->protect          = 0U;

    if (mot->positionPID != NULL) PID_Reset(mot->positionPID);
    if (mot->speedPID != NULL)    PID_Reset(mot->speedPID);
}
