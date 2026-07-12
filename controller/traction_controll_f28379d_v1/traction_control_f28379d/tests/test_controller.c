#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "controller.h"
#include "controller_config.h"

#define FLOAT_TOLERANCE 0.002f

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
    checkUint("T1 tc_active", outputs.tc_active, 0U);
    checkUint("T1 variant", outputs.variant_id, CONTROLLER_VARIANT_ID);
}

static void testActivationConfirmationAndPi(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.slip_fl = 0.20f;

    runSteps(&inputs, &state, &outputs, SLIP_ON_CONFIRM_SAMPLES - 1U);
    checkUint("T2 no single-sample activation", outputs.tc_fl_active, 0U);

    Controller_step(&inputs, &state, &outputs);
    checkUint("T2 confirmed activation", outputs.tc_fl_active, 1U);
    checkTrue("T2 reduction starts", outputs.delta_iq_slip_fl_a > 0.0f);
    checkTrue("T2 apply slew respected",
              outputs.delta_iq_slip_fl_a <=
              TC_REDUCTION_APPLY_RATE_A_S * CTRL_TS_SEC + FLOAT_TOLERANCE);

    runSteps(&inputs, &state, &outputs, 100U);
    checkTrue("T2 PI reduction exceeds P-only baseline",
              outputs.delta_iq_slip_fl_a > 9.6f);
    checkTrue("T2 integrator positive", outputs.slip_integrator_fl_a > 0.0f);
    checkTrue("T2 safe current reduced", outputs.iq_safe_fl_a < 30.4f);
}

static void testHysteresisAndReleaseRate(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    float before_release;
    float after_release;
    Controller_init(&state);
    inputs.slip_fl = 0.20f;
    runSteps(&inputs, &state, &outputs, 150U);
    before_release = outputs.delta_iq_slip_fl_a;

    inputs.slip_fl = 0.0f;
    runSteps(&inputs, &state, &outputs, 120U);
    checkUint("T3 eventually deactivated", outputs.tc_fl_active, 0U);
    after_release = outputs.delta_iq_slip_fl_a;
    Controller_step(&inputs, &state, &outputs);
    checkTrue("T3 release slew respected",
              (after_release - outputs.delta_iq_slip_fl_a) <=
              TC_REDUCTION_RELEASE_RATE_A_S * CTRL_TS_SEC + FLOAT_TOLERANCE);
    checkTrue("T3 reduction releases", outputs.delta_iq_slip_fl_a < before_release);
}

static void testAntiWindupAndSaturation(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.slip_fl = 1.0f;
    runSteps(&inputs, &state, &outputs, 1000U);

    checkTrue("T4 reduction bounded",
              outputs.delta_iq_slip_fl_a <= SLIP_REDUCTION_MAX_A + FLOAT_TOLERANCE);
    checkTrue("T4 integrator bounded",
              outputs.slip_integrator_fl_a <= SLIP_INTEGRATOR_MAX_A + FLOAT_TOLERANCE);
    checkUint("T4 saturation diagnostic", outputs.tc_fl_saturated, 1U);
    checkFloat("T4 allocator floor", outputs.iq_safe_fl_a, 0.0f, FLOAT_TOLERANCE);
}

static void testYawV1StillAvailable(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.fx_fr_n = 2000.0f;
    inputs.fx_fl_n = 1000.0f;
    Controller_step(&inputs, &state, &outputs);

    checkFloat("T5 yaw V1 FR reduction", outputs.delta_iq_yaw_fr_a, 2.0f, FLOAT_TOLERANCE);
    checkFloat("T5 yaw V1 safe FR", outputs.iq_safe_fr_a, 38.0f, FLOAT_TOLERANCE);
}

static void testFaultFailSafe(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_rate_rad_s = NAN;
    Controller_step(&inputs, &state, &outputs);

    checkFloat("T6 fault-safe FL", outputs.iq_safe_fl_a, 0.0f, FLOAT_TOLERANCE);
    checkFloat("T6 fault-safe FR", outputs.iq_safe_fr_a, 0.0f, FLOAT_TOLERANCE);
    checkUint("T6 fault active", outputs.fault_active, 1U);
    checkUint("T6 yaw fault", outputs.fault_flags, CONTROLLER_FAULT_YAW_RATE);
}

int main(void)
{
    printf("Traction Controller V2 tests\n");
    printf("----------------------------\n");
    testNoIntervention();
    testActivationConfirmationAndPi();
    testHysteresisAndReleaseRate();
    testAntiWindupAndSaturation();
    testYawV1StillAvailable();
    testFaultFailSafe();
    printf("----------------------------\n");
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
