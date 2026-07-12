#ifndef TRACTION_CONTROLLER_H
#define TRACTION_CONTROLLER_H

#include "controller_types.h"

typedef struct
{
    uint16_t fl_active;
    uint16_t fr_active;
} TractionControllerState;

void TractionController_init(TractionControllerState *state);

void TractionController_step(
    const ControllerInputs *inputs,
    TractionControllerState *state,
    ControllerOutputs *outputs);

#endif
