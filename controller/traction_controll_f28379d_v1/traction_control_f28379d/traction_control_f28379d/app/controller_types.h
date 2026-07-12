#ifndef CONTROLLER_TYPES_H
#define CONTROLLER_TYPES_H

#include <stdint.h>

/*
 * Fault bit mask. Zero means that no fault has been detected.
 * Bits 0..7 correspond to the eight HIL analog input channels.
 * ADC overflow is latched by the hardware layer in bit 8.
 */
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

    /* Faults detected before Controller_step(), primarily by hardware I/O. */
    uint16_t fault_flags;
} ControllerInputs;

typedef struct
{
    /* Longitudinal traction-control reductions. */
    float delta_iq_slip_fl_a;
    float delta_iq_slip_fr_a;

    /* Yaw-control reductions. */
    float delta_iq_yaw_fl_a;
    float delta_iq_yaw_fr_a;

    /* Final safe q-current references. */
    float iq_safe_fl_a;
    float iq_safe_fr_a;

    /* Diagnostic/state flags. */
    uint16_t tc_active;
    uint16_t yaw_active;
    uint16_t safety_active;
    uint16_t fault_active;
    uint16_t fault_flags;
} ControllerOutputs;

#endif
