#include <math.h>
#include <stdio.h>
#include <stdint.h>

#include "controller.h"

#define FLOAT_TOLERANCE 0.001f

static uint32_t tests_run = 0U;
static uint32_t tests_failed = 0U;

static int floatAlmostEqual(float actual, float expected)
{
    return fabsf(actual - expected) <= FLOAT_TOLERANCE;
}

static void checkFloat(
    const char *name,
    float actual,
    float expected)
{
    tests_run++;

    if (!floatAlmostEqual(actual, expected))
    {
        tests_failed++;

        printf(
            "[FAIL] %s: actual=%.6f expected=%.6f\n",
            name,
            actual,
            expected);
    }
    else
    {
        printf(
            "[PASS] %s: %.6f\n",
            name,
            actual);
    }
}

static void checkUint(
    const char *name,
    uint16_t actual,
    uint16_t expected)
{
    tests_run++;

    if (actual != expected)
    {
        tests_failed++;

        printf(
            "[FAIL] %s: actual=%u expected=%u\n",
            name,
            (unsigned int)actual,
            (unsigned int)expected);
    }
    else
    {
        printf(
            "[PASS] %s: %u\n",
            name,
            (unsigned int)actual);
    }
}

static void testNoIntervention(void)
{
    ControllerInputs inputs = {0};
    ControllerOutputs outputs = {0};
    ControllerState state;

    Controller_init(&state);

    inputs.slip_fl = 0.10f;
    inputs.slip_fr = 0.10f;

    inputs.fx_fl_n = 1000.0f;
    inputs.fx_fr_n = 1000.0f;

    inputs.yaw_rate_rad_s = 0.0f;
    inputs.yaw_angle_rad = 0.0f;

    inputs.iq_driver_fl_a = 40.0f;
    inputs.iq_driver_fr_a = 40.0f;

    Controller_step(&inputs, &state, &outputs);

    checkFloat("T1 iq_safe_fl", outputs.iq_safe_fl_a, 40.0f);
    checkFloat("T1 iq_safe_fr", outputs.iq_safe_fr_a, 40.0f);

    checkUint("T1 tc_active", outputs.tc_active, 0U);
    checkUint("T1 yaw_active", outputs.yaw_active, 0U);
    checkUint("T1 safety_active", outputs.safety_active, 0U);
}

static void testSplitMuIntervention(void)
{
    ControllerInputs inputs = {0};
    ControllerOutputs outputs = {0};
    ControllerState state;

    Controller_init(&state);

    inputs.slip_fl = 0.20f;
    inputs.slip_fr = 0.10f;

    inputs.fx_fl_n = 500.0f;
    inputs.fx_fr_n = 1500.0f;

    inputs.yaw_rate_rad_s = 0.0f;
    inputs.yaw_angle_rad = 0.0f;

    inputs.iq_driver_fl_a = 40.0f;
    inputs.iq_driver_fr_a = 40.0f;

    Controller_step(&inputs, &state, &outputs);

    /*
     * Slip FL:
     * 120 * (0.20 - 0.12) = 9.6 A
     */
    checkFloat(
        "T2 slip reduction FL",
        outputs.delta_iq_slip_fl_a,
        9.6f);

    checkFloat(
        "T2 slip reduction FR",
        outputs.delta_iq_slip_fr_a,
        0.0f);

    /*
     * Force difference:
     * 1500 - 500 = 1000 N
     * 0.002 * 1000 = 2 A reduction on FR
     */
    checkFloat(
        "T2 yaw reduction FL",
        outputs.delta_iq_yaw_fl_a,
        0.0f);

    checkFloat(
        "T2 yaw reduction FR",
        outputs.delta_iq_yaw_fr_a,
        2.0f);

    checkFloat("T2 iq_safe_fl", outputs.iq_safe_fl_a, 30.4f);
    checkFloat("T2 iq_safe_fr", outputs.iq_safe_fr_a, 38.0f);

    checkUint("T2 tc_active", outputs.tc_active, 1U);
    checkUint("T2 yaw_active", outputs.yaw_active, 1U);
    checkUint("T2 safety_active", outputs.safety_active, 1U);
}

static void testHysteresis(void)
{
    ControllerInputs inputs = {0};
    ControllerOutputs outputs = {0};
    ControllerState state;

    Controller_init(&state);

    inputs.fx_fl_n = 1000.0f;
    inputs.fx_fr_n = 1000.0f;

    inputs.iq_driver_fl_a = 40.0f;
    inputs.iq_driver_fr_a = 40.0f;

    /*
     * First step: above ON threshold.
     */
    inputs.slip_fl = 0.15f;
    inputs.slip_fr = 0.10f;

    Controller_step(&inputs, &state, &outputs);

    checkUint("T3 hysteresis ON", outputs.tc_active, 1U);

    /*
     * Second step: between OFF and ON.
     * Controller must stay active.
     */
    inputs.slip_fl = 0.13f;

    Controller_step(&inputs, &state, &outputs);

    checkUint("T3 hysteresis HOLD", outputs.tc_active, 1U);

    checkFloat(
        "T3 hold reduction",
        outputs.delta_iq_slip_fl_a,
        1.2f);

    /*
     * Third step: below OFF threshold.
     */
    inputs.slip_fl = 0.12f;

    Controller_step(&inputs, &state, &outputs);

    checkUint("T3 hysteresis OFF", outputs.tc_active, 0U);
}

static void testDriverSaturation(void)
{
    ControllerInputs inputs = {0};
    ControllerOutputs outputs = {0};
    ControllerState state;

    Controller_init(&state);

    inputs.slip_fl = 0.0f;
    inputs.slip_fr = 0.0f;

    inputs.fx_fl_n = 0.0f;
    inputs.fx_fr_n = 0.0f;

    inputs.iq_driver_fl_a = 80.0f;
    inputs.iq_driver_fr_a = -10.0f;

    Controller_step(&inputs, &state, &outputs);

    checkFloat(
        "T4 upper driver saturation",
        outputs.iq_safe_fl_a,
        60.0f);

    checkFloat(
        "T4 lower driver saturation",
        outputs.iq_safe_fr_a,
        0.0f);
}

static void testOutputCannotBecomeNegative(void)
{
    ControllerInputs inputs = {0};
    ControllerOutputs outputs = {0};
    ControllerState state;

    Controller_init(&state);

    inputs.slip_fl = 1.0f;
    inputs.slip_fr = 1.0f;

    inputs.fx_fl_n = 0.0f;
    inputs.fx_fr_n = 0.0f;

    inputs.iq_driver_fl_a = 10.0f;
    inputs.iq_driver_fr_a = 10.0f;

    Controller_step(&inputs, &state, &outputs);

    checkFloat(
        "T5 FL reduction-only floor",
        outputs.iq_safe_fl_a,
        0.0f);

    checkFloat(
        "T5 FR reduction-only floor",
        outputs.iq_safe_fr_a,
        0.0f);
}

int main(void)
{
    printf("Split-mu traction controller tests\n");
    printf("----------------------------------\n");

    testNoIntervention();
    testSplitMuIntervention();
    testHysteresis();
    testDriverSaturation();
    testOutputCannotBecomeNegative();

    printf("----------------------------------\n");
    printf(
        "Tests run: %lu, failed: %lu\n",
        (unsigned long)tests_run,
        (unsigned long)tests_failed);

    if (tests_failed == 0U)
    {
        printf("ALL TESTS PASSED\n");
        return 0;
    }

    printf("TEST FAILURE\n");
    return 1;
}
