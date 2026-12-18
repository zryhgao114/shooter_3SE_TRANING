#ifndef _ADRC_H_
#define _ADRC_H_

#include <stdint.h>

typedef struct
{
    float x1;
    float x2;
    float r;
} LTD;

typedef struct
{
    float z1;
    float z2;
    float z3;
    float b;
    float beta_01;
    float beta_02;
    float beta_03;
    float z3_limit;
} ESO;

typedef struct
{
    float k_1;
    float k_2;
    float e_1;
    float e_2;
} ESF;

typedef struct
{
    LTD ltd;
    ESO eso;
    ESF esf;
    float h;
    float min;
    float max;
    float output_limit;
    float u_0;
    float u;
    uint8_t initialized;
} ADRC;

/* Angles: rad, rates: rad/s, b: rad/s^2 per output unit (N*m or iq). */
void LADRCInitialize(ADRC *adrc, float h, float r, float wc, float wo,
                     float b, float z3_limit, float output_limit,
                     float min, float max);
void LADRCReset(ADRC *adrc, float feedback, float actual_velocity);
float LADRCUpdate(ADRC *adrc, float target, float feedback,
                  float actual_velocity, float feedforward);

#endif
