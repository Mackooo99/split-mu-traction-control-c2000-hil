#include "safety_allocator.h"
#include "controller_config.h"

static float clampFloat(float value, float minimum, float maximum)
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

static float minimumFloat(float first, float second)
{
    return (first < second) ? first : second;
}

void SafetyAllocator_step(
    const ControllerInputs *inputs,
    ControllerOutputs *outputs)
{
    float iq_driver_fl;
    float iq_driver_fr;
    float iq_fl;
    float iq_fr;
    float yaw_command;

    if ((inputs == 0) || (outputs == 0))
    {
        return;
    }

    iq_driver_fl = clampFloat(inputs->iq_driver_fl_a, IQ_MIN_A, IQ_MAX_A);
    iq_driver_fr = clampFloat(inputs->iq_driver_fr_a, IQ_MIN_A, IQ_MAX_A);

    /* Traction has first priority and defines an upper current bound. */
    iq_fl = minimumFloat(
        iq_driver_fl,
        clampFloat(outputs->iq_tc_limit_fl_a, IQ_MIN_A, iq_driver_fl));
    iq_fr = minimumFloat(
        iq_driver_fr,
        clampFloat(outputs->iq_tc_limit_fr_a, IQ_MIN_A, iq_driver_fr));

    /* Signed yaw request always acts on exactly one side. */
    yaw_command = clampFloat(
        outputs->delta_iq_yaw_signed_a,
        -YAW_COMMAND_MAX_A,
        YAW_COMMAND_MAX_A);

    if (yaw_command > 0.0f)
    {
        iq_fr -= yaw_command;
    }
    else if (yaw_command < 0.0f)
    {
        iq_fl -= -yaw_command;
    }

    outputs->iq_safe_fl_a = clampFloat(iq_fl, IQ_MIN_A, iq_driver_fl);
    outputs->iq_safe_fr_a = clampFloat(iq_fr, IQ_MIN_A, iq_driver_fr);

    outputs->safety_active =
        ((outputs->tc_active != 0U) ||
         (outputs->yaw_active != 0U) ||
         (yaw_command > 0.001f) ||
         (yaw_command < -0.001f))
            ? 1U
            : 0U;
}
