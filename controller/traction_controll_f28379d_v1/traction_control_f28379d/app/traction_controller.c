#include "traction_controller.h"
#include "controller_config.h"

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

static float applyRateLimit(float target, float previous)
{
    float difference = target - previous;
    float positive_step = TC_REDUCTION_APPLY_RATE_A_S * CTRL_TS_SEC;
    float negative_step = TC_REDUCTION_RELEASE_RATE_A_S * CTRL_TS_SEC;

    if (difference > positive_step)
    {
        difference = positive_step;
    }
    else if (difference < -negative_step)
    {
        difference = -negative_step;
    }

    return previous + difference;
}

static void initWheel(TractionWheelState *wheel)
{
    wheel->filtered_slip = 0.0f;
    wheel->integrator_a = 0.0f;
    wheel->previous_reduction_a = 0.0f;
    wheel->on_counter = 0U;
    wheel->off_counter = 0U;
    wheel->initialized = 0U;
    wheel->active = 0U;
    wheel->saturated = 0U;
}

static float stepWheel(
    float slip,
    TractionWheelState *wheel,
    float *slip_error)
{
    float error = 0.0f;
    float proportional = 0.0f;
    float integrator_candidate;
    float unsaturated = 0.0f;
    float target_reduction = 0.0f;

    if (wheel->initialized == 0U)
    {
        wheel->filtered_slip = slip;
        wheel->initialized = 1U;
    }
    else
    {
        wheel->filtered_slip +=
            SLIP_FILTER_ALPHA * (slip - wheel->filtered_slip);
    }

    if (wheel->active == 0U)
    {
        wheel->off_counter = 0U;

        if (wheel->filtered_slip > SLIP_ON_THRESHOLD)
        {
            if (wheel->on_counter < SLIP_ON_CONFIRM_SAMPLES)
            {
                wheel->on_counter++;
            }

            if (wheel->on_counter >= SLIP_ON_CONFIRM_SAMPLES)
            {
                wheel->active = 1U;
                wheel->on_counter = 0U;
            }
        }
        else
        {
            wheel->on_counter = 0U;
        }
    }
    else
    {
        wheel->on_counter = 0U;

        if (wheel->filtered_slip < SLIP_OFF_THRESHOLD)
        {
            if (wheel->off_counter < SLIP_OFF_CONFIRM_SAMPLES)
            {
                wheel->off_counter++;
            }

            if (wheel->off_counter >= SLIP_OFF_CONFIRM_SAMPLES)
            {
                wheel->active = 0U;
                wheel->off_counter = 0U;
            }
        }
        else
        {
            wheel->off_counter = 0U;
        }
    }

    wheel->saturated = 0U;

    if (wheel->active != 0U)
    {
        error = wheel->filtered_slip - SLIP_REF;
        if (error < 0.0f)
        {
            error = 0.0f;
        }

        proportional = SLIP_KP_IQ * error;
        integrator_candidate = wheel->integrator_a +
            SLIP_KI_IQ * CTRL_TS_SEC * error;
        integrator_candidate = clampFloat(
            integrator_candidate,
            0.0f,
            SLIP_INTEGRATOR_MAX_A);

        unsaturated = proportional + integrator_candidate;
        target_reduction = clampFloat(
            unsaturated,
            0.0f,
            SLIP_REDUCTION_MAX_A);

        /* Conditional integration prevents positive windup at saturation. */
        if (unsaturated <= SLIP_REDUCTION_MAX_A)
        {
            wheel->integrator_a = integrator_candidate;
        }
        else
        {
            wheel->saturated = 1U;
        }

        if (error <= 0.0f)
        {
            wheel->integrator_a *= SLIP_INTEGRATOR_DECAY;
        }
    }
    else
    {
        wheel->integrator_a *= SLIP_INTEGRATOR_DECAY;
        if (wheel->integrator_a < 0.0001f)
        {
            wheel->integrator_a = 0.0f;
        }
    }

    wheel->previous_reduction_a = applyRateLimit(
        target_reduction,
        wheel->previous_reduction_a);
    wheel->previous_reduction_a = clampFloat(
        wheel->previous_reduction_a,
        0.0f,
        SLIP_REDUCTION_MAX_A);

    *slip_error = error;
    return wheel->previous_reduction_a;
}

void TractionController_init(TractionControllerState *state)
{
    if (state == 0)
    {
        return;
    }

    initWheel(&state->fl);
    initWheel(&state->fr);
}

void TractionController_step(
    const ControllerInputs *inputs,
    TractionControllerState *state,
    ControllerOutputs *outputs)
{
    if ((inputs == 0) || (state == 0) || (outputs == 0))
    {
        return;
    }

    outputs->delta_iq_slip_fl_a = stepWheel(
        inputs->slip_fl,
        &state->fl,
        &outputs->slip_error_fl);
    outputs->delta_iq_slip_fr_a = stepWheel(
        inputs->slip_fr,
        &state->fr,
        &outputs->slip_error_fr);

    outputs->slip_filtered_fl = state->fl.filtered_slip;
    outputs->slip_filtered_fr = state->fr.filtered_slip;
    outputs->slip_integrator_fl_a = state->fl.integrator_a;
    outputs->slip_integrator_fr_a = state->fr.integrator_a;

    outputs->iq_tc_limit_fl_a = clampFloat(
        inputs->iq_driver_fl_a - outputs->delta_iq_slip_fl_a,
        IQ_MIN_A,
        inputs->iq_driver_fl_a);
    outputs->iq_tc_limit_fr_a = clampFloat(
        inputs->iq_driver_fr_a - outputs->delta_iq_slip_fr_a,
        IQ_MIN_A,
        inputs->iq_driver_fr_a);

    outputs->tc_fl_active = state->fl.active;
    outputs->tc_fr_active = state->fr.active;
    outputs->tc_fl_saturated = state->fl.saturated;
    outputs->tc_fr_saturated = state->fr.saturated;
    outputs->tc_active =
        ((state->fl.active != 0U) ||
         (state->fr.active != 0U) ||
         (state->fl.previous_reduction_a > 0.001f) ||
         (state->fr.previous_reduction_a > 0.001f))
            ? 1U
            : 0U;
}
