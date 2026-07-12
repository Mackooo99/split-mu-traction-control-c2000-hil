#ifndef CONTROLLER_TYPES_H
#define CONTROLLER_TYPES_H

#include <stdint.h>

typedef struct
{
    float slip_fl;
    float slip_fr;

    float fx_fl_n;
    float fx_fr_n;

    float yaw_rate_rad_s;
    float yaw_angle_rad;

    float iq_driver_fl_a;
    float iq_driver_fr_a;
} ControllerInputs;

typedef struct
{
    /* Longitudinal traction-control reductions */
    float delta_iq_slip_fl_a;
    float delta_iq_slip_fr_a;

    /* Yaw-control reductions */
    float delta_iq_yaw_fl_a;
    float delta_iq_yaw_fr_a;

    /* Final safe q-current references */
    float iq_safe_fl_a;
    float iq_safe_fr_a;

    /* Diagnostic/state flags */
    uint16_t tc_active;
    uint16_t yaw_active;
    uint16_t safety_active;
} ControllerOutputs;

#endif

