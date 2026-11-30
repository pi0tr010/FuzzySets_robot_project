/*
 * MLP inference, parameters from ml/ (mlp_params.h).
 *   h = tanh(W1 x + b1),  y = W2 h + b2
 * Inputs and outputs are standardised exactly as during training.
 */
#include <math.h>

#include "models.h"
#include "model_rom.h"
#include "mlp_params.h"

#if MLP_N_IN != 3 || MLP_N_OUT != 2
#error "robot MLP must map (right, front, angle) -> (steer, speed)"
#endif

static float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static void mlp_eval(const float *x_raw, float *y)
{
    float x[MLP_N_IN];
    float h[MLP_N_HIDDEN];
    uint8_t i, k, o;

    for (i = 0; i < MLP_N_IN; i++)
        x[i] = (x_raw[i] - ROM_F(mlp_x_mean[i])) / ROM_F(mlp_x_std[i]);

    for (k = 0; k < MLP_N_HIDDEN; k++) {
        float a = ROM_F(mlp_b1[k]);

        for (i = 0; i < MLP_N_IN; i++)
            a += ROM_F(mlp_w1[k][i]) * x[i];
        h[k] = tanhf(a);
    }

    for (o = 0; o < MLP_N_OUT; o++) {
        float a = ROM_F(mlp_b2[o]);

        for (k = 0; k < MLP_N_HIDDEN; k++)
            a += ROM_F(mlp_w2[o][k]) * h[k];
        y[o] = a * ROM_F(mlp_y_std[o]) + ROM_F(mlp_y_mean[o]);
    }
}

void mlp_wall_follow(uint16_t right_cm, uint16_t front_cm, float angle_deg, FuzzyOut *out)
{
    float x[3], y[MLP_N_OUT];

    x[0] = (float)right_cm;
    x[1] = (float)front_cm;
    x[2] = angle_deg;
    mlp_eval(x, y);
    out->steer = clampf(y[0], -1.0f, 1.0f);
    out->speed = clampf(y[1], 0.0f, 1.0f);
}
