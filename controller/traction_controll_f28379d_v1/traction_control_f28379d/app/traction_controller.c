#include "traction_controller.h"

#define SLIP_REFERENCE        0.12f
#define SLIP_ON_THRESHOLD     0.14f
#define SLIP_OFF_THRESHOLD    0.125f
#define SLIP_TO_IQ_GAIN       120.0f

void TractionController_init(TractionControllerState *state)
{
    if (state == 0)
    {
        return;
    }

    state->fl_active = 0U;
    state->fr_active = 0U;
}

void TractionController_step(
    const ControllerInputs *inputs,
    TractionControllerState *state,
    ControllerOutputs *outputs)
{
    float error_fl;
    float error_fr;

    if ((inputs == 0) || (state == 0) || (outputs == 0))
    {
        return;
    }

    /* FL hysteresis */
    if (state->fl_active == 0U)
    {
        if (inputs->slip_fl > SLIP_ON_THRESHOLD)
        {
            state->fl_active = 1U;
        }
    }
    else
    {
        if (inputs->slip_fl < SLIP_OFF_THRESHOLD)
        {
            state->fl_active = 0U;
        }
    }

    /* FR hysteresis */
    if (state->fr_active == 0U)
    {
        if (inputs->slip_fr > SLIP_ON_THRESHOLD)
        {
            state->fr_active = 1U;
        }
    }
    else
    {
        if (inputs->slip_fr < SLIP_OFF_THRESHOLD)
        {
            state->fr_active = 0U;
        }
    }

    outputs->delta_iq_slip_fl_a = 0.0f;
    outputs->delta_iq_slip_fr_a = 0.0f;

    if (state->fl_active != 0U)
    {
        error_fl = inputs->slip_fl - SLIP_REFERENCE;

        if (error_fl < 0.0f)
        {
            error_fl = 0.0f;
        }

        outputs->delta_iq_slip_fl_a =
            SLIP_TO_IQ_GAIN * error_fl;
    }

    if (state->fr_active != 0U)
    {
        error_fr = inputs->slip_fr - SLIP_REFERENCE;

        if (error_fr < 0.0f)
        {
            error_fr = 0.0f;
        }

        outputs->delta_iq_slip_fr_a =
            SLIP_TO_IQ_GAIN * error_fr;
    }

    outputs->tc_active =
        ((state->fl_active != 0U) ||
         (state->fr_active != 0U))
            ? 1U
            : 0U;
}
