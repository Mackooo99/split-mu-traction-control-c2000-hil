#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "controller_types.h"
#include "traction_controller.h"
#include "yaw_controller.h"

typedef struct
{
    TractionControllerState traction_state;
    YawControllerState yaw_state;
} ControllerState;

void Controller_init(ControllerState *state);

void Controller_step(
    const ControllerInputs *inputs,
    ControllerState *state,
    ControllerOutputs *outputs);

#endif
