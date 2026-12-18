#include "adrc.h"

#include <math.h>
#include <string.h>

static float wrap_signal(float value, float min, float max)
{
    if (min == max) return value;

    const float period = max - min;
    value = fmodf(value - min, period);
    if (value < 0.0f) value += period;
    return value + min;
}

static float clamp_abs(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void LADRCInitialize(ADRC *adrc, float h, float r, float wc, float wo,
                     float b, float z3_limit, float output_limit,
                     float min, float max)
{
    memset(adrc, 0, sizeof(*adrc));
    adrc->h = h;
    adrc->ltd.r = r;
    adrc->esf.k_1 = wc * wc;
    adrc->esf.k_2 = 2.0f * wc;
    adrc->eso.b = b;
    adrc->eso.beta_01 = 3.0f * wo;
    adrc->eso.beta_02 = 3.0f * wo * wo;
    adrc->eso.beta_03 = wo * wo * wo;
    adrc->eso.z3_limit = z3_limit;
    adrc->output_limit = output_limit;
    adrc->min = min;
    adrc->max = max;
}

void LADRCReset(ADRC *adrc, float feedback, float actual_velocity)
{
    adrc->initialized = (uint8_t)(isfinite(feedback) && isfinite(actual_velocity));
    adrc->ltd.x1 = adrc->initialized ? wrap_signal(feedback, adrc->min, adrc->max) : 0.0f;
    adrc->ltd.x2 = 0.0f;
    adrc->eso.z1 = adrc->ltd.x1;
    adrc->eso.z2 = adrc->initialized ? actual_velocity : 0.0f;
    adrc->eso.z3 = 0.0f;
    adrc->esf.e_1 = 0.0f;
    adrc->esf.e_2 = 0.0f;
    adrc->u_0 = 0.0f;
    adrc->u = 0.0f;
}

float LADRCUpdate(ADRC *adrc, float target, float feedback,
                  float actual_velocity, float feedforward)
{
    if (!isfinite(target) || !isfinite(feedback) ||
        !isfinite(actual_velocity) || !isfinite(feedforward) ||
        !isfinite(adrc->h) || adrc->h <= 0.0f ||
        !isfinite(adrc->ltd.r) || adrc->ltd.r <= 0.0f ||
        !isfinite(adrc->eso.b) || adrc->eso.b == 0.0f ||
        !isfinite(adrc->eso.beta_01) || !isfinite(adrc->eso.beta_02) ||
        !isfinite(adrc->eso.beta_03) || !isfinite(adrc->eso.z3_limit) ||
        adrc->eso.z3_limit < 0.0f ||
        !isfinite(adrc->esf.k_1) || !isfinite(adrc->esf.k_2) ||
        !isfinite(adrc->output_limit) || adrc->output_limit < 0.0f)
    {
        LADRCReset(adrc, feedback, actual_velocity);
        adrc->initialized = 0U;
        return 0.0f;
    }

    if (!adrc->initialized) LADRCReset(adrc, feedback, actual_velocity);

    const float h = adrc->h;
    const float r = adrc->ltd.r;
    const float delta = wrap_signal(adrc->ltd.x1 - target, adrc->min, adrc->max);
    adrc->ltd.x1 = wrap_signal(adrc->ltd.x1 + h * adrc->ltd.x2, adrc->min, adrc->max);
    adrc->ltd.x2 += h * (-2.0f * r * adrc->ltd.x2 - r * r * delta);

    /* Observe the interval that just elapsed using the previous applied output,
     * not the new, potentially saturated command. */
    const float e = wrap_signal(adrc->eso.z1 - feedback, adrc->min, adrc->max);
    adrc->eso.z1 = wrap_signal(adrc->eso.z1 + h * (adrc->eso.z2 - adrc->eso.beta_01 * e),
                              adrc->min, adrc->max);
    adrc->eso.z2 += h * (adrc->eso.z3 - adrc->eso.beta_02 * e + adrc->eso.b * adrc->u);
    adrc->eso.z3 = clamp_abs(adrc->eso.z3 - h * adrc->eso.beta_03 * e, adrc->eso.z3_limit);

    /* Like hero_up's measured-rate variant, damping uses the motor rate.
     * The linear ESO keeps bandwidth tuning independent of deg/rad scaling. */
    adrc->esf.e_1 = wrap_signal(adrc->ltd.x1 - adrc->eso.z1, adrc->min, adrc->max);
    adrc->esf.e_2 = adrc->ltd.x2 - actual_velocity;
    adrc->u_0 = adrc->esf.k_1 * adrc->esf.e_1 + adrc->esf.k_2 * adrc->esf.e_2;
    const float output = (adrc->u_0 - adrc->eso.z3) / adrc->eso.b + feedforward;

    if (!isfinite(adrc->ltd.x1) || !isfinite(adrc->ltd.x2) ||
        !isfinite(adrc->eso.z1) || !isfinite(adrc->eso.z2) ||
        !isfinite(adrc->eso.z3) || !isfinite(output))
    {
        LADRCReset(adrc, feedback, actual_velocity);
        return 0.0f;
    }

    adrc->u = clamp_abs(output, adrc->output_limit);
    return adrc->u;
}
