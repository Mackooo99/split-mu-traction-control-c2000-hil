#ifndef YAW_CONTROLLER_H
#define YAW_CONTROLLER_H

#include "controller_types.h"

void YawController_step(
    const ControllerInputs *inputs,
    ControllerOutputs *outputs);

#endif
