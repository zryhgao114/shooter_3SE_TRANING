#include "can_transmit.h"
#include "can.h"
#include "system.h"

void CANTransmit(void *argument)
{
    (void)argument;

    for (;;)
    {
        CAN_Tx();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
