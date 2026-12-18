#ifndef DM4310_PITCH_H
#define DM4310_PITCH_H

#include "motor_init.h"
#include "adrc.h"

#define GIMBAL_PITCH_CAN_INDEX       SYSTEM_CAN1_INDEX
#define GIMBAL_PITCH_MOTOR_ID        0x01U
#define GIMBAL_PITCH_FEEDBACK_ID     0x11U
#define GIMBAL_PITCH_MOTOR_MASK      0x7FFU
#define GIMBAL_PITCH_DIRECTION       1
#define GIMBAL_PITCH_GEAR_RATIO      1.0f

/* Must match the motor's PMAX/VMAX/TMAX, not the mechanical travel. */
#define PITCH_DM_P_MAX               12.5f
#define PITCH_DM_V_MAX               30.0f
#define PITCH_DM_T_MAX               10.0f
#define PITCH_DM_TORQUE_LIMIT        1.0f
#define PITCH_DM_SPEED_LIMIT         3.0f
#define PITCH_DM_TEMP_LIMIT          70
#define PITCH_DM_STALL_MS            600U
#define PITCH_DM_OVER_MS             50U
#define PITCH_DM_ADRC_R              12.0f
#define PITCH_DM_ADRC_WC             5.0f
#define PITCH_DM_ADRC_WO             15.0f
/* Initial estimate only; identify the loaded assembly before tuning bandwidth. */
#define PITCH_DM_ADRC_B              20.0f
#define PITCH_DM_ADRC_Z3_LIMIT       20.0f

typedef struct
{
    uint8_t calibrated;
    uint8_t feedback_lost;
    uint8_t motor_state;
    uint8_t fault;
    volatile uint8_t zero_request;
    volatile uint8_t reset_request;
    uint32_t tx_dropped;
    float raw_position;
    float zero_position;
} PitchDMStatus_t;

enum
{
    PITCH_FAULT_NONE = 0,
    PITCH_FAULT_MOTOR,
    PITCH_FAULT_TIMEOUT,
    PITCH_FAULT_LIMIT,
    PITCH_FAULT_OVERSPEED,
    PITCH_FAULT_STALL,
    PITCH_FAULT_INVALID,
    PITCH_FAULT_TX
};

extern motor_t DM4310_Pitch;
extern ADRC g_pitch_adrc;
extern PitchDMStatus_t g_pitch_dm;

void DM4310_PitchInit(void);
void DM4310_PitchReceive(const uint8_t data[8]);
void DM4310_PitchUpdate(void);
void DM4310_PitchControl(void);
void DM4310_PitchRelease(void);
void DM4310_PitchEnable(QueueHandle_t queue);
void DM4310_PitchSend(QueueHandle_t queue);

#endif
