#ifndef SIGNAL_SCALING_H
#define SIGNAL_SCALING_H

#include <stdint.h>

#define ADC_MAX_COUNT       4095.0f
#define ADC_VREF_V          3.3f

#define PWM_COMPARE_MAX     1000U

#define IQ_MIN_A            0.0f
#define IQ_MAX_A            60.0f

float Scaling_adcToVoltage(uint16_t adc_raw);

float Scaling_adcToSlip(uint16_t adc_raw);
float Scaling_adcToForceN(uint16_t adc_raw);
float Scaling_adcToYawRate(uint16_t adc_raw);
float Scaling_adcToYawAngle(uint16_t adc_raw);
float Scaling_adcToIqA(uint16_t adc_raw);

uint16_t Scaling_iqToPwmCompare(float iq_a);

#endif
