#ifndef _UART_TRANSMIT_H_
#define _UART_TRANSMIT_H_

/* FreeRTOS.h 必须先于 queue.h 包含 */
#include "FreeRTOS.h"
#include "queue.h"

extern QueueHandle_t TransmitUART1;
extern QueueHandle_t TransmitUART2;
extern QueueHandle_t TransmitUART3;

#endif
