#ifndef YAW_CONTROLLER_H
#define YAW_CONTROLLER_H

#include "controller_types.h"

typedef struct
{
    float filtered_yaw_rate_rad_s;
    float filtered_yaw_angle_rad;
    float previous_command_a;
    uint16_t initialized;
} YawControllerState;

void YawController_init(YawControllerState *state);

void YawController_step(
    const ControllerInputs *inputs,
    YawControllerState *state,
    ControllerOutputs *outputs);

#endif
