#include "signal_scaling.h"

static float clampFloat(float value, float min_value, float max_value)
{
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

    return (voltage - 1.65f) / 1.65f;
}


float Scaling_adcToForceN(uint16_t raw)
{
    float voltage;
    float force_n;

    voltage = Scaling_adcToVoltage(raw);

    force_n = (voltage - 1.5f) / 0.00025f;

    return clampFloat(force_n, -6000.0f, 6000.0f);
}

float Scaling_adcToYawRate(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);

    return ((voltage - 1.65f) / 1.65f) * 2.0f;
}


float Scaling_adcToYawAngle(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);

    return (voltage - 1.65f) / 1.65f;
}

float Scaling_adcToIqA(uint16_t adc_raw)
{
    float voltage = Scaling_adcToVoltage(adc_raw);

    return (voltage / ADC_VREF_V) * IQ_MAX_A;
}

uint16_t Scaling_iqToPwmCompare(float iq_a)
{
    float iq_limited = clampFloat(iq_a, IQ_MIN_A, IQ_MAX_A);
    float duty = iq_limited / IQ_MAX_A;

    return (uint16_t)(duty * (float)PWM_COMPARE_MAX);
}
