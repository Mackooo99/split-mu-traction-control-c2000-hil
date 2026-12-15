#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/signal_scaling.h"

static uint32_t tests_run = 0U;
static uint32_t tests_failed = 0U;

static uint16_t voltageToRaw(float voltage)
{
    float raw = (voltage / ADC_VREF_V) * ADC_MAX_COUNT;
    return (uint16_t)(raw + 0.5f);
}

static void checkNear(
    const char *name,
    float actual,
    float expected,
    float tolerance)
{
    tests_run++;

    if (fabsf(actual - expected) > tolerance)
    {
        tests_failed++;
        printf(
            "[FAIL] %s: actual=%.6f expected=%.6f tol=%.6f\n",
            name,
            actual,
            expected,
            tolerance);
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
        printf(
            "[FAIL] %s: actual=%u expected=%u\n",
            name,
            (unsigned int)actual,
            (unsigned int)expected);
    }
    else
    {
        printf("[PASS] %s: %u\n", name, (unsigned int)actual);
    }
}

static void testAO1SlipFL(void)
{
    checkNear("AO1 slip_FL min", Scaling_adcToSlip(voltageToRaw(0.0f)), -1.0f, 0.002f);
    checkNear("AO1 slip_FL mid", Scaling_adcToSlip(voltageToRaw(1.5f)), 0.0f, 0.002f);
    checkNear("AO1 slip_FL max", Scaling_adcToSlip(voltageToRaw(3.0f)), 1.0f, 0.002f);
}

static void testAO2SlipFR(void)
{
    checkNear("AO2 slip_FR min", Scaling_adcToSlip(voltageToRaw(0.0f)), -1.0f, 0.002f);
    checkNear("AO2 slip_FR mid", Scaling_adcToSlip(voltageToRaw(1.5f)), 0.0f, 0.002f);
    checkNear("AO2 slip_FR max", Scaling_adcToSlip(voltageToRaw(3.0f)), 1.0f, 0.002f);
}

static void testAO3ForceFL(void)
{
    checkNear("AO3 Fx_FL min", Scaling_adcToForceN(voltageToRaw(0.0f)), -6000.0f, 5.0f);
    checkNear("AO3 Fx_FL mid", Scaling_adcToForceN(voltageToRaw(1.5f)), 0.0f, 5.0f);
    checkNear("AO3 Fx_FL max", Scaling_adcToForceN(voltageToRaw(3.0f)), 6000.0f, 5.0f);
}

static void testAO4ForceFR(void)
{
    checkNear("AO4 Fx_FR min", Scaling_adcToForceN(voltageToRaw(0.0f)), -6000.0f, 5.0f);
    checkNear("AO4 Fx_FR mid", Scaling_adcToForceN(voltageToRaw(1.5f)), 0.0f, 5.0f);
    checkNear("AO4 Fx_FR max", Scaling_adcToForceN(voltageToRaw(3.0f)), 6000.0f, 5.0f);
}

static void testAO5YawRate(void)
{
    checkNear("AO5 yaw_rate min", Scaling_adcToYawRate(voltageToRaw(0.0f)), -1.5f, 0.002f);
    checkNear("AO5 yaw_rate mid", Scaling_adcToYawRate(voltageToRaw(1.5f)), 0.0f, 0.002f);
    checkNear("AO5 yaw_rate max", Scaling_adcToYawRate(voltageToRaw(3.0f)), 1.5f, 0.002f);
}

static void testAO6YawAngle(void)
{
    checkNear("AO6 yaw_angle min", Scaling_adcToYawAngle(voltageToRaw(0.0f)), -0.5f, 0.001f);
    checkNear("AO6 yaw_angle mid", Scaling_adcToYawAngle(voltageToRaw(1.5f)), 0.0f, 0.001f);
    checkNear("AO6 yaw_angle max", Scaling_adcToYawAngle(voltageToRaw(3.0f)), 0.5f, 0.001f);
}

static void testAO7IqDriverFL(void)
{
    checkNear("AO7 iq_driver_FL min", Scaling_adcToIqA(voltageToRaw(0.0f)), 0.0f, 0.05f);
    checkNear("AO7 iq_driver_FL mid", Scaling_adcToIqA(voltageToRaw(1.5f)), 30.0f, 0.05f);
    checkNear("AO7 iq_driver_FL max", Scaling_adcToIqA(voltageToRaw(3.0f)), 60.0f, 0.05f);
}

static void testAO8IqDriverFR(void)
{
    checkNear("AO8 iq_driver_FR min", Scaling_adcToIqA(voltageToRaw(0.0f)), 0.0f, 0.05f);
    checkNear("AO8 iq_driver_FR mid", Scaling_adcToIqA(voltageToRaw(1.5f)), 30.0f, 0.05f);
    checkNear("AO8 iq_driver_FR max", Scaling_adcToIqA(voltageToRaw(3.0f)), 60.0f, 0.05f);
}

static void testClampingAndRangeDetection(void)
{
    checkNear("slip high clamp", Scaling_adcToSlip(4095U), 1.0f, 0.001f);
    checkNear("force high clamp", Scaling_adcToForceN(4095U), 6000.0f, 0.001f);
    checkNear("yaw-rate high clamp", Scaling_adcToYawRate(4095U), 1.5f, 0.001f);
    checkNear("yaw-angle high clamp", Scaling_adcToYawAngle(4095U), 0.5f, 0.001f);
    checkNear("iq high clamp", Scaling_adcToIqA(4095U), 60.0f, 0.001f);

    checkUint("3.0 V accepted", Scaling_isAdcRawInHilRange(voltageToRaw(3.0f)), 1U);
    /* ADC full scale is ADC_VREF_V (3.0 V), so an over-range HIL output
     * shows up as a raw value at the high rail. */
    checkUint("high rail detected", Scaling_isAdcRawAtHighRail(4095U), 1U);
    checkUint("below high rail", Scaling_isAdcRawAtHighRail(voltageToRaw(2.9f)), 0U);
}

static void testPwmEncoding(void)
{
    /* The PWM-DAC never runs at 0 % or 100 % duty: compare is kept in
     * [PWMDAC_COMPARE_MIN, PWMDAC_COMPARE_MAX]. */
    checkUint("PWM 0 A", Scaling_iqToPwmCompare(0.0f), PWMDAC_COMPARE_MIN);
    checkUint("PWM 4 A", Scaling_iqToPwmCompare(4.0f), 67U);
    checkUint("PWM 30 A", Scaling_iqToPwmCompare(30.0f), 500U);
    checkUint("PWM 60 A", Scaling_iqToPwmCompare(60.0f), PWMDAC_COMPARE_MAX);
    checkUint("PWM upper clamp", Scaling_iqToPwmCompare(80.0f), PWMDAC_COMPARE_MAX);
    checkUint("PWM lower clamp", Scaling_iqToPwmCompare(-5.0f), PWMDAC_COMPARE_MIN);
}

int main(void)
{
    printf("HIL signal-scaling tests\n");
    printf("------------------------\n");

    testAO1SlipFL();
    testAO2SlipFR();
    testAO3ForceFL();
    testAO4ForceFR();
    testAO5YawRate();
    testAO6YawAngle();
    testAO7IqDriverFL();
    testAO8IqDriverFR();
    testClampingAndRangeDetection();
    testPwmEncoding();

    printf("------------------------\n");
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
