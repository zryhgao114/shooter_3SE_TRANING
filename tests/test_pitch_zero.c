#define main legacy_launcher_main
#include "test_launcher.c"
#undef main

int main(void)
{
    const float measured_zero = 2.235396624f;
    const float deg = 0.01745329252f;
    /* deployed direction: protocol position = zero + D * mechanism angle */
    const float D = (float)GIMBAL_PITCH_DIRECTION;
    assert(D == 1.0f || D == -1.0f);
    reset_all();
    pitch_frame(measured_zero, 0.0f);
    near(DM4310_Pitch.realangle, 0.0f, 0.0001f);
    pitch_frame(measured_zero + 10.0f * deg, 2.0f);
    near(DM4310_Pitch.realangle, D * 10.0f * deg, 0.0001f);
    near(DM4310_Pitch.realrotationrate, D * 2.0f, 0.02f);
    DM4310_Pitch.dir = (D > 0.0f) ? REVERSE : FORWARD;
    pitch_frame(measured_zero + 10.0f * deg, 2.0f);
    near(DM4310_Pitch.realangle, -D * 10.0f * deg, 0.0001f);
    near(DM4310_Pitch.realrotationrate, -D * 2.0f, 0.02f);

    DM4310_PitchInit();
    pitch_frame(measured_zero, 0.0f);
    near(DM4310_Pitch.realangle, 0.0f, 0.0001f);
    DM4310_Pitch.targetangle = 0.1f;
    DM4310_PitchControl();
    const uint8_t *data = DM4310_Pitch.can_txframe.data;
    const unsigned raw = ((unsigned)data[0] << 8) | data[1];
    near((float)raw * 6.28f / 65535.0f - 3.14f, measured_zero + D * 0.1f, 0.0002f);
    DM4310_PitchRelease();
    near(DM4310_Pitch.targetangle, DM4310_Pitch.realangle, 0.0f);
    assert(DM4310_Pitch.out == 0);

    Motor_ResetRuntime(&DM4310_Pitch);
    pitch_frame(measured_zero + 10.0f * deg, 0.0f);
    near(DM4310_Pitch.realangle, D * 10.0f * deg, 0.0001f);

    /* A negative protocol position is still continuous relative to the calibrated zero. */
    reset_all();
    pitch_frame(-3.0f, 0.0f);
    near(DM4310_Pitch.realangle, D * (-3.0f - measured_zero + 6.2831853f), 0.0003f);

    /* no absolute limit: far outside the old 0~20 deg window, nothing latches */
    reset_all();
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    pitch_frame(measured_zero, 0.0f);
    StateUpdate();
    Gymba_Fine();
    rc_ctrl.rc.ch1 = 660;
    float raw_position = measured_zero;
    for (int i = 0; i < 600; ++i)
    {
        ++tick;
        pitch_frame(raw_position, 0.0f);
        Gymba_Run();
        clear_log();
        raw_position = measured_zero + D * DM4310_Pitch.targetangle;
    }
    near(DM4310_Pitch.targetangle, 0.6f, 0.01f);
    rc_ctrl.rc.ch1 = 0;
    ++tick;
    pitch_frame(measured_zero - 30.0f * deg, 0.0f);
    Gymba_Run();
    assert(!Safety_IsLocked());

    for (int direction = -1; direction <= 1; direction += 2)
    {
        reset_all();
        rc_drive(RC_SW_UP, RC_SW_DOWN);
        pitch_frame(measured_zero, 0.0f);
        StateUpdate();
        Gymba_Fine();
        rc_ctrl.rc.ch1 = (int16_t)(direction * 660);
        for (int i = 0; i < 15000; ++i)
        {
            const float physical_angle = direction * (float)i * FINE_GYMBA_PITCH_ANGLE_STEP;
            float protocol_position = fmodf(measured_zero + D * physical_angle + PITCH_DM_PI,
                                           PITCH_DM_TWO_PI);
            if (protocol_position < 0.0f) protocol_position += PITCH_DM_TWO_PI;
            protocol_position -= PITCH_DM_PI;
            ++tick;
            pitch_frame(protocol_position, D * direction * 1.0f);
            Gymba_Run();
            float error = fmodf(DM4310_Pitch.targetangle - physical_angle
                               - direction * FINE_GYMBA_PITCH_ANGLE_STEP, PITCH_DM_TWO_PI);
            if (error > PITCH_DM_PI) error -= PITCH_DM_TWO_PI;
            if (error < -PITCH_DM_PI) error += PITCH_DM_TWO_PI;
            near(error, 0.0f, 0.002f);
            assert(!Safety_IsLocked());
            clear_log();
        }
    }

    /* speed loop anti-windup: large error opposite to the integral clears it */
    reset_all();
    pid_type *sp = DM4310_Pitch.speedPID;
    near(sp->integral_sep, GIMBAL_PITCH_SPEED_I_SEP, 0.0f);
    PID_Reset(sp);
    (void)PID_Calculate(sp, 1.5f, 0.0f);
    near(sp->integral, 1.5f, 1e-6f);          /* same sign: integrates */
    (void)PID_Calculate(sp, -0.5f, 0.0f);
    near(sp->integral, 1.0f, 1e-6f);          /* small opposite error: normal unwinding */
    (void)PID_Calculate(sp, -3.0f, 0.0f);
    near(sp->integral, 0.0f, 0.0f);           /* large opposite error: cleared */
    for (int i = 0; i < 1000; ++i) (void)PID_Calculate(sp, 0.9f, 0.0f);
    near(sp->integral, GIMBAL_PITCH_SPEED_INT_MAX, 1e-3f);
    puts("Pitch zero: measured position, direction, fixed reconnect reference, control frame, wrap, no-limit and integral separation passed");
    return 0;
}
