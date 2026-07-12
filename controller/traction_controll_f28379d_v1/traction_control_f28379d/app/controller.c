#include "controller.h"
#include "traction_controller.h"
#include "yaw_controller.h"
#include "safety_allocator.h"

static void clearOutputs(ControllerOutputs *outputs)
{
    outputs->delta_iq_slip_fl_a = 0.0f;
    outputs->delta_iq_slip_fr_a = 0.0f;

    outputs->delta_iq_yaw_fl_a = 0.0f;
    outputs->delta_iq_yaw_fr_a = 0.0f;

    outputs->iq_safe_fl_a = 0.0f;
    outputs->iq_safe_fr_a = 0.0f;

    outputs->tc_active = 0U;
    outputs->yaw_active = 0U;
    outputs->safety_active = 0U;
}

void Controller_init(ControllerState *state)
{
    if (state == 0)
    {
        return;
    }

    TractionController_init(&state->traction_state);
}

void Controller_step(
    const ControllerInputs *inputs,
    ControllerState *state,
    ControllerOutputs *outputs)
{
    if ((inputs == 0) || (state == 0) || (outputs == 0))
    {
        return;
    }

    clearOutputs(outputs);

    TractionController_step(
        inputs,
        &state->traction_state,
        outputs);

    YawController_step(inputs, outputs);

    SafetyAllocator_step(inputs, outputs);
}
