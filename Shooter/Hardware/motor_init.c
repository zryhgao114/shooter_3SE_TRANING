#include "motor_init.h"
#include "DJI3508.h"
#include "DM6006.h"
#include "DM4310.h"
#include "MG6012-i8.h"

void MotorInit(void)
{
    DJIMotorInit();
    DM6006_MotorInit(&DM6006);
    DM4310_MotorInit(&DM4310);
    MGMotorInit(&MG6012_i8);
}