/*
 * Learned wall-following controllers (trained in ml/, exported to C).
 * Same inputs and outputs as fuzzy_wall_follow() in fuzzy.h.
 */
#ifndef MODELS_H
#define MODELS_H

#include <stdint.h>

#include "fuzzy.h"

/* ANFIS (first-order Sugeno, Gaussian MFs, grid partition). */
void anfis_wall_follow(uint16_t right_cm, uint16_t front_cm, float angle_deg, FuzzyOut *out);

/* Multilayer perceptron (one tanh hidden layer, linear output). */
void mlp_wall_follow(uint16_t right_cm, uint16_t front_cm, float angle_deg, FuzzyOut *out);

#endif
