#ifndef TRACTION_CONTROLLER_H
#define TRACTION_CONTROLLER_H

#include "controller_types.h"

typedef struct
{
    float filtered_slip;
    float integrator_a;
    float previous_reduction_a;
    uint16_t on_counter;
    uint16_t off_counter;
    uint16_t initialized;
    uint16_t active;
    uint16_t saturated;
} TractionWheelState;

typedef struct
{
    TractionWheelState fl;
    TractionWheelState fr;
} TractionControllerState;

void TractionController_init(TractionControllerState *state);

void TractionController_step(
    const ControllerInputs *inputs,
    TractionControllerState *state,
    ControllerOutputs *outputs);

#endif
