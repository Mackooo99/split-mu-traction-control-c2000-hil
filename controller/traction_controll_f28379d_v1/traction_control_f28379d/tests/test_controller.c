#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "controller.h"
#include "controller_config.h"

#define FLOAT_TOLERANCE 0.02f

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

    checkFloat("T1 tc limit FL", outputs.iq_tc_limit_fl_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T1 tc limit FR", outputs.iq_tc_limit_fr_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T1 safe FL", outputs.iq_safe_fl_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T1 safe FR", outputs.iq_safe_fr_a, 40.0f, FLOAT_TOLERANCE);
    checkUint("T1 safety inactive", outputs.safety_active, 0U);
    checkUint("T1 variant", outputs.variant_id, CONTROLLER_VARIANT_ID);
}

static void testTractionLimitPriority(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.slip_fl = 0.20f;
    runSteps(&inputs, &state, &outputs, 150U);

    checkTrue("T2 FL traction limit below driver", outputs.iq_tc_limit_fl_a < 40.0f);
    checkFloat("T2 FR traction limit unchanged", outputs.iq_tc_limit_fr_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T2 allocator follows FL limit",
               outputs.iq_safe_fl_a, outputs.iq_tc_limit_fl_a, FLOAT_TOLERANCE);
    checkFloat("T2 allocator leaves FR", outputs.iq_safe_fr_a, 40.0f, FLOAT_TOLERANCE);
}

static void testYawReferenceTracking(void)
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

    checkFloat("T3 intended turn has no yaw cut",
               outputs.delta_iq_yaw_signed_a, 0.0f, FLOAT_TOLERANCE);
    checkFloat("T3 intended turn safe FL", outputs.iq_safe_fl_a, 40.0f, FLOAT_TOLERANCE);
    checkFloat("T3 intended turn safe FR", outputs.iq_safe_fr_a, 40.0f, FLOAT_TOLERANCE);
}

static void testCoordinatedSplitMu(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.slip_fl = 0.20f;
    inputs.fx_fl_n = 500.0f;
    inputs.fx_fr_n = 1500.0f;
    runSteps(&inputs, &state, &outputs, 150U);

    checkTrue("T4 traction acts on FL", outputs.delta_iq_slip_fl_a > 9.6f);
    checkFloat("T4 yaw signed request", outputs.delta_iq_yaw_signed_a, 2.0f, 0.05f);
    checkTrue("T4 yaw acts only on FR",
              outputs.delta_iq_yaw_fr_a > 0.0f &&
              outputs.delta_iq_yaw_fl_a == 0.0f);
    checkFloat("T4 FL equals traction limit",
               outputs.iq_safe_fl_a, outputs.iq_tc_limit_fl_a, FLOAT_TOLERANCE);
    checkFloat("T4 FR gets yaw reduction", outputs.iq_safe_fr_a, 38.0f, 0.05f);
    checkUint("T4 TC active", outputs.tc_active, 1U);
    checkUint("T4 yaw active", outputs.yaw_active, 1U);
    checkUint("T4 safety active", outputs.safety_active, 1U);
}

static void testOppositeDirectionCoordination(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.slip_fr = 0.20f;
    inputs.fx_fl_n = 1500.0f;
    inputs.fx_fr_n = 500.0f;
    runSteps(&inputs, &state, &outputs, 150U);

    checkTrue("T5 traction acts on FR", outputs.iq_tc_limit_fr_a < 40.0f);
    checkFloat("T5 negative yaw request", outputs.delta_iq_yaw_signed_a, -2.0f, 0.05f);
    checkFloat("T5 FL gets yaw reduction", outputs.iq_safe_fl_a, 38.0f, 0.05f);
    checkFloat("T5 FR equals traction limit",
               outputs.iq_safe_fr_a, outputs.iq_tc_limit_fr_a, FLOAT_TOLERANCE);
}

static void testFaultFailSafeAndReset(void)
{
    ControllerInputs inputs = validDefaultInputs();
    ControllerOutputs outputs = {0};
    ControllerState state;
    Controller_init(&state);
    inputs.yaw_angle_ref_rad = NAN;
    Controller_step(&inputs, &state, &outputs);

    checkUint("T6 fault active", outputs.fault_active, 1U);
    checkUint("T6 ref fault", outputs.fault_flags, CONTROLLER_FAULT_YAW_ANGLE_REF);
    checkFloat("T6 safe FL zero", outputs.iq_safe_fl_a, 0.0f, FLOAT_TOLERANCE);
    checkFloat("T6 safe FR zero", outputs.iq_safe_fr_a, 0.0f, FLOAT_TOLERANCE);
}

int main(void)
{
    printf("Coordinated Controller V2 tests\n");
    printf("-------------------------------\n");
    testNoIntervention();
    testTractionLimitPriority();
    testYawReferenceTracking();
    testCoordinatedSplitMu();
    testOppositeDirectionCoordination();
    testFaultFailSafeAndReset();
    printf("-------------------------------\n");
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
