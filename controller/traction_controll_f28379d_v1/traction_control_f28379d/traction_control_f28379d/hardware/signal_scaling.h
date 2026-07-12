#ifndef SIGNAL_SCALING_H
#define SIGNAL_SCALING_H

#include <stdint.h>
#include "app/controller_config.h"

#define ADC_MAX_COUNT                   4095.0f
#define ADC_VREF_V                      3.3f
#define PWM_COMPARE_MAX                 1000U

/* Typhoon HIL analog-output contract. */
#define HIL_AO_OFFSET_V                 1.5f
#define HIL_AO_MAX_V                    3.0f
#define HIL_AO_RANGE_TOLERANCE_V        0.05f
#define SLIP_SCALE_V_PER_UNIT           1.5f
#define FORCE_SCALE_V_PER_N             0.00025f
#define YAW_RATE_SCALE_V_PER_RAD_S      1.0f
#define YAW_ANGLE_SCALE_V_PER_RAD       3.0f
#define IQ_SCALE_V_PER_A                0.05f

float Scaling_adcToVoltage(uint16_t adc_raw);
float Scaling_adcToSlip(uint16_t adc_raw);
float Scaling_adcToForceN(uint16_t adc_raw);
float Scaling_adcToYawRate(uint16_t adc_raw);
float Scaling_adcToYawAngle(uint16_t adc_raw);
float Scaling_adcToIqA(uint16_t adc_raw);
uint16_t Scaling_iqToPwmCompare(float iq_a);

/* Returns 1 when the pin voltage is within the expected HIL 0..3 V range. */
uint16_t Scaling_isAdcRawInHilRange(uint16_t adc_raw);

#endif
