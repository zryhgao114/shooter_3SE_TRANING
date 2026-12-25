#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "system.h"
#include "statemachine.h"
#include "motor_init.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM4310_pitch.h"
#include "DM6006.h"
#include "safety.h"

RC_Ctrl_t rc_ctrl;
CAN_Instance_t CAN_Instance[CAN_COUNT];
static TickType_t tick;
static CAN_TxFrame_t dial_tx;
static unsigned dial_frames;
static BaseType_t queue_result;
static uint32_t latch_on_tick;

TickType_t xTaskGetTickCount(void)
{
    if (latch_on_tick)
    {
        Safety_Latch(latch_on_tick);
        latch_on_tick = 0;
    }
    return tick;
}
TickType_t xTaskGetTickCountFromISR(void) { return tick; }
void vTaskDelay(TickType_t ticks) { tick += ticks; }
void Remote_Get(RC_Ctrl_t *out) { *out = rc_ctrl; }
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    (void)wait;
    if (q == CAN_Instance[DIAL_CAN_INDEX].tx_queue)
    {
        dial_tx = *(const CAN_TxFrame_t *)item;
        ++dial_frames;
    }
    return queue_result;
}

static void feedback(void)
{
    ++tick;
    for (int i = 0; i < 3; ++i) ++DJI3508[i].feedback.FrameCounter;
    ++DM4310.feedback.FrameCounter;
    ++DM4310_Pitch.feedback.FrameCounter;
}

static void judges(void)
{
    DJI3508_Judge();
    DM4310_Judge();
    DM4310_PitchJudge();
}

static void setup(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    tick = 100U;
    latch_on_tick = 0;
    queue_result = pdPASS;
    for (uint32_t i = 0; i < CAN_COUNT; ++i)
        CAN_Instance[i].tx_queue = (QueueHandle_t)(uintptr_t)(i + 1U);
    MotorInit();
    Safety_Init();
    StateInit();
    Gymba_Init();
    Shoot_Init();
    rc_ctrl.online = rc_ctrl.armed = 1U;
    rc_ctrl.rc.s1 = rc_ctrl.rc.s2 = RC_SW_DOWN;
    /* Two fresh samples also replace judge history from the preceding scenario. */
    feedback();
    judges();
    feedback();
    judges();
    Safety_Update();
    assert(!Safety_IsLocked());
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);
    dial_frames = 0U;
}

static void stop_position(uint16_t key)
{
    rc_ctrl.rc.s1 = rc_ctrl.rc.s2 = RC_SW_UP;
    rc_ctrl.protect = 1U;
    rc_ctrl.key = key;
}

static bool reset_edge(void)
{
    stop_position(0U);
    assert(!Safety_TryReset(&rc_ctrl));
    rc_ctrl.key = RC_KEY_B;
    return Safety_TryReset(&rc_ctrl);
}

static void test_01_single_wheel_stall(void)
{
    const uint32_t detail[3] = {SAFETY_DETAIL_FRIC_STALL_L,
                              SAFETY_DETAIL_FRIC_STALL_R, SAFETY_DETAIL_FRIC_STALL_U};
    const uint32_t code[3] = {SAFETY_FAULT_FRIC_LEFT, SAFETY_FAULT_FRIC_RIGHT,
                            SAFETY_FAULT_FRIC_UP};
    for (int wheel = 0; wheel < 3; ++wheel)
    {
        setup();
        DJI3508[wheel].out = 9000;
        for (unsigned i = 0; i < 149; ++i)
        {
            feedback();
            judges();
            Safety_Update();
            assert(!Safety_IsLocked());
        }
        feedback();
        judges();
        Safety_Update();
        assert(Safety_GetFaultDetail() == detail[wheel]);
        assert(Safety_GetFaultCode() == code[wheel]);
        assert(Safety_ShooterStopRequired() && !Safety_VehicleStopRequired());
    }
}

static void test_02_no_auto_clear(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_FRIC_STALL_L);
    for (unsigned i = 0; i < 1000; ++i)
    {
        feedback();
        judges();
        Safety_Update();
        StateUpdate();
        assert(Safety_IsLocked() && state.shoot_state == STOP);
    }
    Motor_ResetRuntime(&DJI3508[0]);
    assert(Safety_IsLocked());
}

static void test_03_whole_shooter_stops_pitch_stays_active(void)
{
    setup();
    Shoot_Push();
    Gymba_Fine();
    Safety_Latch(SAFETY_DETAIL_FRIC_STALL_L);
    for (int i = 0; i < 3; ++i)
    {
        DJI3508[i].realrotationrate = (i == 1 ? -10.0f : 10.0f);
        DJI3508[i].dir = REVERSE;
    }
    StateUpdate();
    Shoot_Run();
    Gymba_Run();
    assert(state.rc_state == FINE && state.shoot_state == STOP);
    assert(g_gymba_state.active && !Safety_VehicleStopRequired());
    for (int i = 0; i < 3; ++i)
    {
        assert(DJI3508[i].targetrotationrate == 0);
        assert(DJI3508[i].out * DJI3508[i].realrotationrate < 0);
    }
    assert(dial_frames && dial_tx.id == 0x108U && dial_tx.data[7] == 0xFDU);
    for (int i = 0; i < 3; ++i) DJI3508[i].realrotationrate = 0;
    Shoot_Run();
    for (int i = 0; i < 3; ++i) assert(DJI3508[i].out == 0);
}

static void test_04_dial_overspeed(void)
{
    setup();
    DM4310.realrotationrate = 30.0f;
    for (unsigned i = 0; i < 50; ++i)
    {
        feedback();
        judges();
    }
    assert(Safety_GetFaultCode() & SAFETY_FAULT_DIAL);
    DM4310.realrotationrate = 0;
    feedback();
    judges();
    assert(Safety_IsLocked() && !Safety_VehicleStopRequired());
}

static void test_05_pitch_stall(void)
{
    setup();
    DM4310_Pitch.targetangle = 1.0f;
    DM4310_Pitch.out = GIMBAL_PITCH_SPEED_OUT_MAX * 100.0f;
    for (unsigned i = 0; i < 600; ++i)
    {
        feedback();
        judges();
    }
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_PITCH_STALL);
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(state.rc_state == PROTECT && state.shoot_state == STOP);
    assert(DM4310_Pitch.out == 0 && Safety_VehicleStopRequired());
}

static void test_06_stop_without_b(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    stop_position(0U);
    for (unsigned i = 0; i < 20; ++i) StateUpdate();
    assert(Safety_IsLocked() && state.rc_state == PROTECT);
}

static void test_07_b_held_on_entry(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    stop_position(RC_KEY_B);
    for (unsigned i = 0; i < 20; ++i) assert(!Safety_TryReset(&rc_ctrl));
    assert(Safety_IsLocked());
}

static void test_08_b_pressed_before_stop(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    rc_ctrl.key = RC_KEY_B;
    assert(!Safety_TryReset(&rc_ctrl));
    stop_position(RC_KEY_B);
    assert(!Safety_TryReset(&rc_ctrl) && Safety_IsLocked());
    rc_ctrl.key = 0;
    assert(!Safety_TryReset(&rc_ctrl));
    rc_ctrl.key = RC_KEY_B;
    assert(Safety_TryReset(&rc_ctrl));
}

static void test_09_present_fault_rejects_reset(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    DM4310.realrotationrate = 30.0f;
    feedback();
    judges();
    Safety_Update();
    assert(!reset_edge());
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_DIAL_OVERSPEED);
    DM4310.realrotationrate = 0;
    feedback();
    judges();
    Safety_Update();
    assert(!Safety_TryReset(&rc_ctrl) && Safety_IsLocked());
    assert(reset_edge());
}

static void test_10_offline_feedback_rejects_reset(void)
{
    setup();
    tick += SAFETY_FB_TIMEOUT_MS;
    Safety_Update();
    assert(!reset_edge());
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_FB_DIAL);
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_FB_PITCH);
    feedback();
    judges();
    Safety_Update();
    assert(reset_edge());
}

static void test_11_clean_fresh_edge_resets(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_FRIC_STALL_L | SAFETY_DETAIL_DIAL_OVERSPEED);
    assert(reset_edge());
    assert(!Safety_IsLocked() && !Safety_GetFaultCode() && !Safety_GetResetBlockers());
    assert(!Safety_TryReset(&rc_ctrl));
}

static void reset_through_state_machine(void)
{
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    stop_position(0U);
    StateUpdate();
    rc_ctrl.key = RC_KEY_B;
    StateUpdate();
    assert(!Safety_IsLocked());
}

static void test_12_reset_stays_locked(void)
{
    setup();
    reset_through_state_machine();
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);
    setup();
    rc_ctrl.armed = 0;
    reset_through_state_machine();
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);
}

static void test_13_requires_rearm(void)
{
    setup();
    reset_through_state_machine();
    rc_ctrl.protect = 0;
    rc_ctrl.key = 0;
    rc_ctrl.rc.s1 = rc_ctrl.rc.s2 = RC_SW_DOWN;
    StateUpdate();
    assert(Safety_RearmRequired() && state.rc_state == LOCKED);
    rc_ctrl.armed = 0;
    StateUpdate();
    assert(!Safety_RearmRequired() && state.rc_state == LOCKED);
    rc_ctrl.armed = 1;
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);
}

static void test_14_fault_latches_again(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    assert(reset_edge());
    DM4310.realrotationrate = 30;
    for (unsigned i = 0; i < 50; ++i)
    {
        feedback();
        judges();
    }
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_DIAL_OVERSPEED);
}

static void test_15_remote_offline(void)
{
    setup();
    rc_ctrl.online = 0;
    Safety_Update();
    StateUpdate();
    assert(Safety_GetFaultCode() & SAFETY_FAULT_REMOTE);
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);
    assert(!Safety_TryReset(&rc_ctrl));
    rc_ctrl.online = 1;
    Safety_Update();
    StateUpdate();
    assert(state.rc_state == PROTECT && Safety_IsLocked());
    assert(reset_edge());
}

static void test_can_failures_and_busoff(void)
{
    const uint32_t faults[3] = {SAFETY_DETAIL_CAN1_TX, SAFETY_DETAIL_CAN2_TX, SAFETY_DETAIL_CAN3_TX};
    const uint32_t off[3] = {SAFETY_DETAIL_CAN1_BUSOFF, SAFETY_DETAIL_CAN2_BUSOFF,
                           SAFETY_DETAIL_CAN3_BUSOFF};
    for (uint32_t bus = 0; bus < CAN_COUNT; ++bus)
    {
        for (unsigned hardware = 0; hardware < 2; ++hardware)
        {
            setup();
            for (unsigned i = 0; i < SAFETY_CAN_TX_FAIL_LIMIT - 1; ++i)
            {
                if (hardware) Safety_ReportCanHwTx(bus, false);
                else Safety_ReportCanQueueTx(bus, false);
                Safety_Update();
                assert(!Safety_IsLocked());
            }
            if (hardware) Safety_ReportCanHwTx(bus, true);
            else Safety_ReportCanQueueTx(bus, true);
            Safety_Update();
            assert(!Safety_IsLocked());
            for (unsigned i = 0; i < SAFETY_CAN_TX_FAIL_LIMIT; ++i)
            {
                if (hardware) Safety_ReportCanHwTx(bus, false);
                else Safety_ReportCanQueueTx(bus, false);
            }
            /* The transmitter can finish a failure burst before DecisionTask runs. */
            if (hardware) Safety_ReportCanHwTx(bus, true);
            else Safety_ReportCanQueueTx(bus, true);
            Safety_Update();
            assert(Safety_GetFaultDetail() & faults[bus]);
            assert(Safety_VehicleStopRequired() == (bus == SYSTEM_CAN2_INDEX));
            for (unsigned i = 0; i < SAFETY_CAN_TX_FAIL_LIMIT; ++i)
            {
                if (hardware) Safety_ReportCanHwTx(bus, false);
                else Safety_ReportCanQueueTx(bus, false);
            }
            assert(!reset_edge());
            if (hardware) Safety_ReportCanHwTx(bus, true);
            else Safety_ReportCanQueueTx(bus, true);
            Safety_Update();
            assert(Safety_IsLocked() && reset_edge());
        }
        setup();
        Safety_ReportCanBusOff(bus, true);
        Safety_ReportCanBusOff(bus, false);
        Safety_Update();
        assert(Safety_GetFaultDetail() & off[bus]);
        assert(Safety_VehicleStopRequired() == (bus == SYSTEM_CAN2_INDEX));
        assert(reset_edge());
    }
    setup();
    queue_result = pdFALSE;
    for (unsigned i = 0; i < SAFETY_CAN_TX_FAIL_LIMIT; ++i)
        DM4310Send(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
    Safety_Update();
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_CAN3_TX);
}

static void test_pitch_range_and_dm_reset_blockers(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_PITCH_STALL);
    /* pitch 可整圈转：任意角度都不阻止复位 */
    DM4310_Pitch.realangle = 3.0f;
    DM4310_Pitch.error_id = 8;
    DM4310.error_id = 8;
    assert(!reset_edge());
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_DM_ERR_PITCH);
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_DM_ERR_DIAL);
    DM4310_Pitch.error_id = DM4310.error_id = 1;
    assert(reset_edge());
}

static void test_new_fault_during_reset(void)
{
    setup();
    Safety_Latch(SAFETY_DETAIL_DIAL_OVERSPEED);
    latch_on_tick = SAFETY_DETAIL_CAN2_BUSOFF;
    assert(!reset_edge());
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_DIAL_OVERSPEED);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_CAN2_BUSOFF);
    assert(Safety_GetResetBlockers() & SAFETY_DETAIL_CAN2_BUSOFF);
    assert(reset_edge());
}

int main(void)
{
    void (*const cases[])(void) = {
        test_01_single_wheel_stall, test_02_no_auto_clear,
        test_03_whole_shooter_stops_pitch_stays_active, test_04_dial_overspeed,
        test_05_pitch_stall, test_06_stop_without_b, test_07_b_held_on_entry,
        test_08_b_pressed_before_stop, test_09_present_fault_rejects_reset,
        test_10_offline_feedback_rejects_reset, test_11_clean_fresh_edge_resets,
        test_12_reset_stays_locked, test_13_requires_rearm,
        test_14_fault_latches_again, test_15_remote_offline,
        test_can_failures_and_busoff, test_pitch_range_and_dm_reset_blockers,
        test_new_fault_during_reset
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        cases[i]();
        printf("ok: safety scenario %u\n", i + 1);
        fflush(stdout);
    }
    puts("PASS: 15 safety scenarios + CAN failure matrix + reset blockers + reset race");
    return 0;
}
