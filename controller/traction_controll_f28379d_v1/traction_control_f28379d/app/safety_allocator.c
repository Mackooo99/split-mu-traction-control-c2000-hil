#include "safety_allocator.h"
#include "controller_config.h"

static float clampFloat(
    float value,
    float minimum,
    float maximum)
{
    if (value != value)
    {
        return minimum;
    }

    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}

void SafetyAllocator_step(
    const ControllerInputs *inputs,
    ControllerOutputs *outputs)
{
    float iq_driver_fl;
    float iq_driver_fr;

    float slip_reduction_fl;
    float slip_reduction_fr;

    float yaw_reduction_fl;
    float yaw_reduction_fr;

    if ((inputs == 0) || (outputs == 0))
    {
        return;
    }

    iq_driver_fl =
        clampFloat(inputs->iq_driver_fl_a, IQ_MIN_A, IQ_MAX_A);

    iq_driver_fr =
        clampFloat(inputs->iq_driver_fr_a, IQ_MIN_A, IQ_MAX_A);

    slip_reduction_fl =
        (outputs->tc_active != 0U)
            ? outputs->delta_iq_slip_fl_a
            : 0.0f;

    slip_reduction_fr =
        (outputs->tc_active != 0U)
            ? outputs->delta_iq_slip_fr_a
            : 0.0f;

    yaw_reduction_fl =
        (outputs->yaw_active != 0U)
            ? outputs->delta_iq_yaw_fl_a
            : 0.0f;

    yaw_reduction_fr =
        (outputs->yaw_active != 0U)
            ? outputs->delta_iq_yaw_fr_a
            : 0.0f;

    outputs->iq_safe_fl_a =
        iq_driver_fl - slip_reduction_fl - yaw_reduction_fl;

    outputs->iq_safe_fr_a =
        iq_driver_fr - slip_reduction_fr - yaw_reduction_fr;

    outputs->iq_safe_fl_a =
        clampFloat(outputs->iq_safe_fl_a,
                   IQ_MIN_A,
                   iq_driver_fl);

    outputs->iq_safe_fr_a =
        clampFloat(outputs->iq_safe_fr_a,
                   IQ_MIN_A,
                   iq_driver_fr);

    outputs->safety_active =
        ((outputs->tc_active != 0U) ||
         (outputs->yaw_active != 0U))
            ? 1U
            : 0U;
}
