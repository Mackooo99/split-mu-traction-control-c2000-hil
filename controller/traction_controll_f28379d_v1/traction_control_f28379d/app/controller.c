#include "controller.h"
#include "controller_config.h"
#include "traction_controller.h"
#include "yaw_controller.h"
#include "safety_allocator.h"

static uint16_t isFiniteAndInRange(float value, float minimum, float maximum)
{
    if (value != value)
    {
        return 0U;
    }
    if ((value < minimum) || (value > maximum))
    {
        return 0U;
    }
    return 1U;
}

static uint16_t validateInputs(const ControllerInputs *inputs)
{
    uint16_t faults = inputs->fault_flags;

    if (isFiniteAndInRange(inputs->slip_fl, SLIP_MIN, SLIP_MAX) == 0U)
    {
        faults |= CONTROLLER_FAULT_SLIP_FL;
    }
    if (isFiniteAndInRange(inputs->slip_fr, SLIP_MIN, SLIP_MAX) == 0U)
    {
        faults |= CONTROLLER_FAULT_SLIP_FR;
    }
    if (isFiniteAndInRange(inputs->fx_fl_n, FORCE_MIN_N, FORCE_MAX_N) == 0U)
    {
        faults |= CONTROLLER_FAULT_FX_FL;
    }
    if (isFiniteAndInRange(inputs->fx_fr_n, FORCE_MIN_N, FORCE_MAX_N) == 0U)
    {
        faults |= CONTROLLER_FAULT_FX_FR;
    }
    if (isFiniteAndInRange(
            inputs->yaw_rate_rad_s,
            YAW_RATE_MIN_RAD_S,
            YAW_RATE_MAX_RAD_S) == 0U)
    {
        faults |= CONTROLLER_FAULT_YAW_RATE;
    }
    if (isFiniteAndInRange(
            inputs->yaw_angle_rad,
            YAW_ANGLE_MIN_RAD,
            YAW_ANGLE_MAX_RAD) == 0U)
    {
        faults |= CONTROLLER_FAULT_YAW_ANGLE;
    }
    if (isFiniteAndInRange(
            inputs->yaw_rate_ref_rad_s,
            YAW_RATE_MIN_RAD_S,
            YAW_RATE_MAX_RAD_S) == 0U)
    {
        faults |= CONTROLLER_FAULT_YAW_RATE_REF;
    }
    if (isFiniteAndInRange(
            inputs->yaw_angle_ref_rad,
            YAW_ANGLE_MIN_RAD,
            YAW_ANGLE_MAX_RAD) == 0U)
    {
        faults |= CONTROLLER_FAULT_YAW_ANGLE_REF;
    }
    if (isFiniteAndInRange(
            inputs->iq_driver_fl_a,
            IQ_MIN_A,
            IQ_MAX_A) == 0U)
    {
        faults |= CONTROLLER_FAULT_IQ_DRIVER_FL;
    }
    if (isFiniteAndInRange(
            inputs->iq_driver_fr_a,
            IQ_MIN_A,
            IQ_MAX_A) == 0U)
    {
        faults |= CONTROLLER_FAULT_IQ_DRIVER_FR;
    }

    return faults;
}

static void clearOutputs(ControllerOutputs *outputs)
{
    outputs->delta_iq_slip_fl_a = 0.0f;
    outputs->delta_iq_slip_fr_a = 0.0f;
    outputs->delta_iq_yaw_fl_a = 0.0f;
    outputs->delta_iq_yaw_fr_a = 0.0f;
    outputs->delta_iq_yaw_signed_a = 0.0f;
    outputs->iq_tc_limit_fl_a = 0.0f;
    outputs->iq_tc_limit_fr_a = 0.0f;
    outputs->iq_safe_fl_a = 0.0f;
    outputs->iq_safe_fr_a = 0.0f;

    outputs->slip_filtered_fl = 0.0f;
    outputs->slip_filtered_fr = 0.0f;
    outputs->slip_error_fl = 0.0f;
    outputs->slip_error_fr = 0.0f;
    outputs->slip_integrator_fl_a = 0.0f;
    outputs->slip_integrator_fr_a = 0.0f;
    outputs->yaw_rate_filtered_rad_s = 0.0f;
    outputs->yaw_angle_filtered_rad = 0.0f;
    outputs->yaw_rate_error_rad_s = 0.0f;
    outputs->yaw_angle_error_rad = 0.0f;
    outputs->yaw_feedback_iq_a = 0.0f;
    outputs->yaw_feedforward_iq_a = 0.0f;

    outputs->tc_fl_active = 0U;
    outputs->tc_fr_active = 0U;
    outputs->tc_fl_saturated = 0U;
    outputs->tc_fr_saturated = 0U;
    outputs->yaw_saturated = 0U;
    outputs->tc_active = 0U;
    outputs->yaw_active = 0U;
    outputs->safety_active = 0U;
    outputs->fault_active = 0U;
    outputs->fault_flags = CONTROLLER_FAULT_NONE;
    outputs->variant_id = CONTROLLER_VARIANT_ID;
}

void Controller_init(ControllerState *state)
{
    if (state == 0)
    {
        return;
    }

    TractionController_init(&state->traction_state);
    YawController_init(&state->yaw_state);
}

void Controller_step(
    const ControllerInputs *inputs,
    ControllerState *state,
    ControllerOutputs *outputs)
{
    uint16_t faults;

    if ((inputs == 0) || (state == 0) || (outputs == 0))
    {
        return;
    }

    clearOutputs(outputs);
    faults = validateInputs(inputs);
    outputs->fault_flags = faults;

    if (faults != CONTROLLER_FAULT_NONE)
    {
        outputs->iq_safe_fl_a = CONTROLLER_FAULT_SAFE_IQ_A;
        outputs->iq_safe_fr_a = CONTROLLER_FAULT_SAFE_IQ_A;
        outputs->fault_active = 1U;
        outputs->safety_active = 1U;
        TractionController_init(&state->traction_state);
        YawController_init(&state->yaw_state);
        return;
    }

    TractionController_step(inputs, &state->traction_state, outputs);
    YawController_step(inputs, &state->yaw_state, outputs);
    SafetyAllocator_step(inputs, outputs);
}
