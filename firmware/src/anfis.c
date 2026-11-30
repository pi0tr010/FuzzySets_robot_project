/*
 * ANFIS inference (Jang 1993), parameters from ml/ (anfis_params.h).
 *
 *   layer 1  mu_ij  = exp(-(x_i - c_ij)^2 / (2 s_ij^2))     Gaussian MFs
 *   layer 2  w_r    = prod_i mu_i,k(r,i)                     product T-norm
 *   layer 3  wn_r   = w_r / sum(w)                           normalisation
 *   layer 4  f_r,o  = p_r,o . [x, 1]                         first-order Sugeno
 *   layer 5  y_o    = sum_r wn_r f_r,o
 *
 * Inputs and outputs are standardised exactly as during training.
 */
#include <math.h>

#include "models.h"
#include "model_rom.h"
#include "anfis_params.h"

#if ANFIS_N_IN != 3 || ANFIS_N_OUT != 2
#error "robot ANFIS must map (right, front, angle) -> (steer, speed)"
#endif

static float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static void anfis_eval(const float *x_raw, float *y)
{
    float x[ANFIS_N_IN];
    float mu[ANFIS_N_MF_TOTAL];
    float wsum = 0.0f;
    float acc[ANFIS_N_OUT];
    uint8_t i, j, o;
    uint16_t r;

    for (i = 0; i < ANFIS_N_IN; i++)
        x[i] = (x_raw[i] - ROM_F(anfis_x_mean[i])) / ROM_F(anfis_x_std[i]);

    for (j = 0; j < ANFIS_N_MF_TOTAL; j++) {
        float d = x[ROM_U8(anfis_mf_input[j])] - ROM_F(anfis_c[j]);
        float s = ROM_F(anfis_s[j]);

        mu[j] = expf(-d * d / (2.0f * s * s));
    }

    for (o = 0; o < ANFIS_N_OUT; o++)
        acc[o] = 0.0f;

    for (r = 0; r < ANFIS_N_RULES; r++) {
        float w = 1.0f;

        for (i = 0; i < ANFIS_N_IN; i++)
            w *= mu[ROM_U8(anfis_rule_mf[r][i])];
        wsum += w;
        for (o = 0; o < ANFIS_N_OUT; o++) {
            float f = ROM_F(anfis_p[o][r][ANFIS_N_IN]);

            for (i = 0; i < ANFIS_N_IN; i++)
                f += ROM_F(anfis_p[o][r][i]) * x[i];
            acc[o] += w * f;
        }
    }

    for (o = 0; o < ANFIS_N_OUT; o++) {
        float yn = wsum > 1e-12f ? acc[o] / wsum : 0.0f;

        y[o] = yn * ROM_F(anfis_y_std[o]) + ROM_F(anfis_y_mean[o]);
    }
}

void anfis_wall_follow(uint16_t right_cm, uint16_t front_cm, float angle_deg, FuzzyOut *out)
{
    float x[3], y[ANFIS_N_OUT];

    x[0] = (float)right_cm;
    x[1] = (float)front_cm;
    x[2] = angle_deg;
    anfis_eval(x, y);
    out->steer = clampf(y[0], -1.0f, 1.0f);
    out->speed = clampf(y[1], 0.0f, 1.0f);
}
