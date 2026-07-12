#ifndef CONTROLLER_TYPES_H
#define CONTROLLER_TYPES_H

#include <stdint.h>

#define CONTROLLER_FAULT_NONE               0x0000U
#define CONTROLLER_FAULT_SLIP_FL            0x0001U
#define CONTROLLER_FAULT_SLIP_FR            0x0002U
#define CONTROLLER_FAULT_FX_FL              0x0004U
#define CONTROLLER_FAULT_FX_FR              0x0008U
#define CONTROLLER_FAULT_YAW_RATE           0x0010U
#define CONTROLLER_FAULT_YAW_ANGLE          0x0020U
#define CONTROLLER_FAULT_IQ_DRIVER_FL       0x0040U
#define CONTROLLER_FAULT_IQ_DRIVER_FR       0x0080U
#define CONTROLLER_FAULT_ADC_OVERFLOW       0x0100U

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
    uint16_t fault_flags;
} ControllerInputs;

typedef struct
{
    float delta_iq_slip_fl_a;
    float delta_iq_slip_fr_a;
    float delta_iq_yaw_fl_a;
    float delta_iq_yaw_fr_a;
    float iq_safe_fl_a;
    float iq_safe_fr_a;

    /* Traction V2 diagnostics for CCS Watch and HIL logging. */
    float slip_filtered_fl;
    float slip_filtered_fr;
    float slip_error_fl;
    float slip_error_fr;
    float slip_integrator_fl_a;
    float slip_integrator_fr_a;

    uint16_t tc_fl_active;
    uint16_t tc_fr_active;
    uint16_t tc_fl_saturated;
    uint16_t tc_fr_saturated;
    uint16_t tc_active;
    uint16_t yaw_active;
    uint16_t safety_active;
    uint16_t fault_active;
    uint16_t fault_flags;
    uint16_t variant_id;
} ControllerOutputs;

#endif
