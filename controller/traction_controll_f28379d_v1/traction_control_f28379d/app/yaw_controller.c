#include "yaw_controller.h"
#include "controller_config.h"

#define PI_F 3.14159265358979323846f
#define TWO_PI_F (2.0f * PI_F)

static float absFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float clampFloat(float value, float minimum, float maximum)
{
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

static float wrapAngle(float angle)
{
    while (angle > PI_F)
    {
        angle -= TWO_PI_F;
    }
    while (angle < -PI_F)
    {
        angle += TWO_PI_F;
    }
    return angle;
}

static float applyDeadZone(float value, float dead_zone)
{
    return (absFloat(value) <= dead_zone) ? 0.0f : value;
}

static float applySlewRate(float target, float previous)
{
    float difference = target - previous;
    float maximum_step = YAW_COMMAND_SLEW_RATE_A_S * CTRL_TS_SEC;

    if (difference > maximum_step)
    {
        difference = maximum_step;
    }
    else if (difference < -maximum_step)
    {
        difference = -maximum_step;
    }

    return previous + difference;
}

void YawController_init(YawControllerState *state)
{
    if (state == 0)
    {
        return;
    }

    state->filtered_yaw_rate_rad_s = 0.0f;
    state->filtered_yaw_angle_rad = 0.0f;
    state->previous_command_a = 0.0f;
    state->initialized = 0U;
}

void YawController_step(
    const ControllerInputs *inputs,
    YawControllerState *state,
    ControllerOutputs *outputs)
{
    float yaw_rate_error;
    float yaw_angle_error;
    float force_difference_n;
    float feedback;
    float feedforward;
    float unsaturated_command;
    float target_command;
    float command;

    if ((inputs == 0) || (state == 0) || (outputs == 0))
    {
        return;
    }

    if (state->initialized == 0U)
    {
        state->filtered_yaw_rate_rad_s = inputs->yaw_rate_rad_s;
        state->filtered_yaw_angle_rad = inputs->yaw_angle_rad;
        state->initialized = 1U;
    }
    else
    {
        state->filtered_yaw_rate_rad_s +=
            YAW_RATE_FILTER_ALPHA *
            (inputs->yaw_rate_rad_s - state->filtered_yaw_rate_rad_s);
        state->filtered_yaw_angle_rad +=
            YAW_ANGLE_FILTER_ALPHA *
            (inputs->yaw_angle_rad - state->filtered_yaw_angle_rad);
    }

    yaw_rate_error = applyDeadZone(
        state->filtered_yaw_rate_rad_s - inputs->yaw_rate_ref_rad_s,
        YAW_RATE_ERROR_DEAD_ZONE_RAD_S);
    yaw_angle_error = applyDeadZone(
        wrapAngle(state->filtered_yaw_angle_rad - inputs->yaw_angle_ref_rad),
        YAW_ANGLE_ERROR_DEAD_ZONE_RAD);

    force_difference_n = inputs->fx_fr_n - inputs->fx_fl_n;
    force_difference_n = applyDeadZone(
        force_difference_n,
        FORCE_DIFF_DEAD_ZONE_N);

    feedback =
        YAW_RATE_KP_IQ * yaw_rate_error +
        YAW_ANGLE_KP_IQ * yaw_angle_error;
    feedforward =
        FORCE_DIFF_FF_TO_IQ_GAIN * force_difference_n;

    unsaturated_command = feedback + feedforward;
    target_command = clampFloat(
        unsaturated_command,
        -YAW_COMMAND_MAX_A,
        YAW_COMMAND_MAX_A);
    command = applySlewRate(target_command, state->previous_command_a);
    command = clampFloat(command, -YAW_COMMAND_MAX_A, YAW_COMMAND_MAX_A);
    state->previous_command_a = command;

    outputs->delta_iq_yaw_signed_a = command;
    outputs->delta_iq_yaw_fl_a = (command < 0.0f) ? -command : 0.0f;
    outputs->delta_iq_yaw_fr_a = (command > 0.0f) ? command : 0.0f;
    outputs->yaw_rate_filtered_rad_s = state->filtered_yaw_rate_rad_s;
    outputs->yaw_angle_filtered_rad = state->filtered_yaw_angle_rad;
    outputs->yaw_rate_error_rad_s = yaw_rate_error;
    outputs->yaw_angle_error_rad = yaw_angle_error;
    outputs->yaw_feedback_iq_a = feedback;
    outputs->yaw_feedforward_iq_a = feedforward;
    outputs->yaw_saturated =
        (absFloat(unsaturated_command) > YAW_COMMAND_MAX_A) ? 1U : 0U;
    outputs->yaw_active =
        (absFloat(command) > YAW_ACTIVE_THRESHOLD_A) ? 1U : 0U;
}
