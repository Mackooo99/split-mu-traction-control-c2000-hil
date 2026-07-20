#include "signal_scaling.h"

static float clampFloat(float value, float min_value, float max_value)
{
    if (value != value)
    {
        return min_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

float Scaling_adcToVoltage(uint16_t adc_raw)
{
    return ((float)adc_raw / ADC_MAX_COUNT) * ADC_VREF_V;
}

float Scaling_adcToSlip(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);
    float slip =
        (voltage - HIL_AO_OFFSET_V) / SLIP_SCALE_V_PER_UNIT;

    return clampFloat(slip, SLIP_MIN, SLIP_MAX);
}

float Scaling_adcToForceN(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);
    float force_n =
        (voltage - HIL_AO_OFFSET_V) / FORCE_SCALE_V_PER_N;

    return clampFloat(force_n, FORCE_MIN_N, FORCE_MAX_N);
}

float Scaling_adcToYawRate(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);
    float yaw_rate =
        (voltage - HIL_AO_OFFSET_V) /
        YAW_RATE_SCALE_V_PER_RAD_S;

    return clampFloat(
        yaw_rate,
        YAW_RATE_MIN_RAD_S,
        YAW_RATE_MAX_RAD_S);
}

float Scaling_adcToYawAngle(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);
    float yaw_angle =
        (voltage - HIL_AO_OFFSET_V) /
        YAW_ANGLE_SCALE_V_PER_RAD;

    return clampFloat(
        yaw_angle,
        YAW_ANGLE_MIN_RAD,
        YAW_ANGLE_MAX_RAD);
}

float Scaling_adcToIqA(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);
    float iq_a =
        voltage / HIL_TO_CONTROLLER_IQ_SCALE_V_PER_A;

    return clampFloat(iq_a, IQ_MIN_A, IQ_MAX_A);
}

uint16_t Scaling_iqToPwmCompare(float iq_a)
{
    float iq_limited;
    float duty;
    float compare_f;
    uint16_t compare;

    iq_limited = clampFloat(iq_a, IQ_MIN_A, IQ_MAX_A);
    duty = iq_limited / IQ_MAX_A;

    compare_f =
        duty * (float)PWMDAC_PERIOD_COUNTS;

    compare = (uint16_t)(compare_f + 0.5f);

    /*
     * Avoid exact 0% and 100%, where ZERO and COMPARE events can
     * occur at the same counter value.
     */
    if (compare < PWMDAC_COMPARE_MIN)
    {
        compare = PWMDAC_COMPARE_MIN;
    }

    if (compare > PWMDAC_COMPARE_MAX)
    {
        compare = PWMDAC_COMPARE_MAX;
    }

    return compare;
}

uint16_t Scaling_isAdcRawInHilRange(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);

    return (voltage <=
            (HIL_AO_MAX_V + HIL_AO_RANGE_TOLERANCE_V))
        ? 1U
        : 0U;
}

uint16_t Scaling_isAdcRawAtHighRail(uint16_t adc_raw)
{
    return (adc_raw >= ADC_HIGH_RAIL_THRESHOLD)
        ? 1U
        : 0U;
}