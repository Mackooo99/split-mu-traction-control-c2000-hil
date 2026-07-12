#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "controller.h"
#include "controller_config.h"

#define FLOAT_TOLERANCE 0.01f

static uint32_t tests_run = 0U;
static uint32_t tests_failed = 0U;

static void checkTrue(const char *name, int condition)
{
    tests_run++;
    if (!condition)
    {
        tests_failed++;
        printf("[FAIL] %s\n", name);
    }
    else
    {
        printf("[PASS] %s\n", name);
    }
}

static void checkFloat(const char *name, float actual, float expected, float tolerance)
{
    tests_run++;
    if (fabsf(actual - expected) > tolerance)
    {
        tests_failed++;
        printf("[FAIL] %s: actual=%.6f expected=%.6f tol=%.6f\n",
               name, actual, expected, tolerance);
    }
    else
    {
        printf("[PASS] %s: %.6f\n", name, actual);
    }
}

static void checkUint(const char *name, uint16_t actual, uint16_t expected)
{
    tests_run++;
    if (actual != expected)
    {
        tests_failed++;
        printf("[FAIL] %s: actual=%u expected=%u\n",
               name, (unsigned int)actual, (unsigned int)expected);
    }
    else
    {
        printf("[PASS] %s: %u\n", name, (unsigned int)actual);
    }
}

static ControllerInputs validDefaultInputs(void)
{
    ControllerInputs inputs = {0};
    inputs.slip_fl = 0.10f;
    inputs.slip_fr = 0.10f;
    inputs.fx_fl_n = 1000.0f;
    inputs.fx_fr_n = 1000.0f;
    inputs.yaw_rate_rad_s = 0.0f;
    inputs.yaw_angle_rad = 0.0f;
    inputs.yaw_rate_ref_rad_s = 0.0f;
    inputs.yaw_angle_ref_rad = 0.0f;
    inputs.iq_driver_fl_a = 40.0f;
    inputs.iq_driver_fr_a = 40.0f;
    inputs.fault_flags = CONTROLLER_FAULT_NONE;
    return inputs;
}

static void runSteps(
    ControllerInputs *inputs,
    ControllerState *state,
    ControllerOutputs *outputs,
    uint32_t count)
{
    uint32_t index;
    for (index = 0U; index < count; index++)
    {
        Controller_step(inputs, state, outputs);
    }
}

static void testNoIntervention(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    Controller_step(&inputs, &state, &outputs);

    checkFloat("T1 iq_safe_fl", outputs.iq_safe_fl_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T1 iq_safe_fr", outputs.iq_safe_fr_a, 40.0f, FLOAT_TOLERANCE);
    checkUint("T1 yaw inactive", outputs.yaw_active, 0U);
    checkUint("T1 variant", outputs.variant_id, CONTROLLER_VARIANT_ID);
}

static void testIntentionalTurnTracking(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_rate_rad_s = 0.20f;
    inputs.yaw_rate_ref_rad_s = 0.20f;
    inputs.yaw_angle_rad = 0.10f;
    inputs.yaw_angle_ref_rad = 0.10f;
    runSteps(&inputs, &state, &outputs, 100U);

    checkFloat("T2 matching-reference command",
               outputs.delta_iq_yaw_signed_a, 0.0f, FLOAT_TOLERANCE);
    checkUint("T2 matching-reference inactive", outputs.yaw_active, 0U);
}

static void testPositiveAndNegativeYawErrors(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_rate_rad_s = 0.10f;
    runSteps(&inputs, &state, &outputs, 100U);

    checkFloat("T3 positive signed command", outputs.delta_iq_yaw_signed_a, 8.0f, 0.05f);
    checkFloat("T3 positive reduces FR", outputs.delta_iq_yaw_fr_a, 8.0f, 0.05f);
    checkFloat("T3 positive leaves FL", outputs.delta_iq_yaw_fl_a, 0.0f, FLOAT_TOLERANCE);
    checkFloat("T3 safe FR", outputs.iq_safe_fr_a, 32.0f, 0.05f);

    Controller_init(&state);
    inputs = validDefaultInputs();
    inputs.yaw_rate_rad_s = -0.10f;
    runSteps(&inputs, &state, &outputs, 100U);
    checkFloat("T3 negative signed command", outputs.delta_iq_yaw_signed_a, -8.0f, 0.05f);
    checkFloat("T3 negative reduces FL", outputs.delta_iq_yaw_fl_a, 8.0f, 0.05f);
    checkFloat("T3 safe FL", outputs.iq_safe_fl_a, 32.0f, 0.05f);
}

static void testForceFeedforward(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.fx_fr_n = 2000.0f;
    inputs.fx_fl_n = 1000.0f;
    runSteps(&inputs, &state, &outputs, 50U);

    checkFloat("T4 FF diagnostic", outputs.yaw_feedforward_iq_a, 2.0f, FLOAT_TOLERANCE);
    checkFloat("T4 FF signed command", outputs.delta_iq_yaw_signed_a, 2.0f, 0.05f);
    checkFloat("T4 FF safe FR", outputs.iq_safe_fr_a, 38.0f, 0.05f);
}

static void testSaturationAndSingleSideCommand(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_rate_rad_s = 1.5f;
    inputs.yaw_angle_rad = 0.5f;
    inputs.fx_fr_n = 6000.0f;
    inputs.fx_fl_n = -6000.0f;
    runSteps(&inputs, &state, &outputs, 300U);

    checkFloat("T5 max command", outputs.delta_iq_yaw_signed_a, YAW_COMMAND_MAX_A, 0.05f);
    checkUint("T5 saturation diagnostic", outputs.yaw_saturated, 1U);
    checkTrue("T5 only FR reduction",
              outputs.delta_iq_yaw_fr_a > 0.0f &&
              outputs.delta_iq_yaw_fl_a == 0.0f);
}

static void testReferenceFault(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_rate_ref_rad_s = 2.0f;
    Controller_step(&inputs, &state, &outputs);

    checkUint("T6 reference fault active", outputs.fault_active, 1U);
    checkUint("T6 reference fault flag",
              outputs.fault_flags, CONTROLLER_FAULT_YAW_RATE_REF);
    checkFloat("T6 fail-safe FL", outputs.iq_safe_fl_a, 0.0f, FLOAT_TOLERANCE);
    checkFloat("T6 fail-safe FR", outputs.iq_safe_fr_a, 0.0f, FLOAT_TOLERANCE);
}

int main(void)
{
    printf("Yaw Controller V2 tests\n");
    printf("-----------------------\n");
    testNoIntervention();
    testIntentionalTurnTracking();
    testPositiveAndNegativeYawErrors();
    testForceFeedforward();
    testSaturationAndSingleSideCommand();
    testReferenceFault();
    printf("-----------------------\n");
    printf("Tests run: %lu, failed: %lu\n",
           (unsigned long)tests_run, (unsigned long)tests_failed);
    if (tests_failed == 0U)
    {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("TEST FAILURE\n");
    return 1;
}
