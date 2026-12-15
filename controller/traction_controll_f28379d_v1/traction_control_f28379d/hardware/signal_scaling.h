#ifndef SIGNAL_SCALING_H
#define SIGNAL_SCALING_H

#include <stdint.h>
#include "app/controller_config.h"

/* LAUNCHXL-F28379D ADC conversion. */
#define ADC_MAX_COUNT                         4095.0f
#define ADC_VREF_V                            3.0f

/*
 * Controller -> HIL:
 * ePWM7A/ePWM7B -> PWM-DAC3/PWM-DAC4 -> HIL AI5/AI6.
 *
 * HIL model:
 *   FL_input index = 5
 *   FR_input index = 6
 *   Gain32 = 19.0
 *   Gain33 = 19.0
 *   Limit1/Limit2 = 0..60 A
 */
#define PWMDAC_PERIOD_COUNTS                  1000U
#define PWMDAC_COMPARE_MIN                    1U
#define PWMDAC_COMPARE_MAX                    (PWMDAC_PERIOD_COUNTS - 1U)

/*
 * HIL -> controller:
 *
 * AO1  -> slip FL
 * AO2  -> slip FR
 * AO3  -> Fx FL
 * AO4  -> Fx FR
 * AO5  -> yaw rate
 * AO6  -> yaw angle
 * AO10 -> iq_driver FL magnitude
 * AO13 -> iq_driver FR magnitude
 */
#define HIL_AO_OFFSET_V                       1.5f
#define HIL_AO_MAX_V                          3.0f
#define HIL_AO_RANGE_TOLERANCE_V              0.05f

#define SLIP_SCALE_V_PER_UNIT                 1.5f
#define FORCE_SCALE_V_PER_N                   0.00025f
#define YAW_RATE_SCALE_V_PER_RAD_S            1.0f
#define YAW_ANGLE_SCALE_V_PER_RAD             3.0f

/*
 * Driver-current magnitude:
 *   0 A  -> 0 V
 *   60 A -> 3 V
 */
#define HIL_TO_CONTROLLER_IQ_SCALE_V_PER_A    0.05f

/* Diagnostic threshold only; not automatically treated as a controller fault. */
#define ADC_HIGH_RAIL_THRESHOLD               4090U

float Scaling_adcToVoltage(uint16_t adc_raw);
float Scaling_adcToSlip(uint16_t adc_raw);
float Scaling_adcToForceN(uint16_t adc_raw);
float Scaling_adcToYawRate(uint16_t adc_raw);
float Scaling_adcToYawAngle(uint16_t adc_raw);
float Scaling_adcToIqA(uint16_t adc_raw);

uint16_t Scaling_iqToPwmCompare(float iq_a);
uint16_t Scaling_isAdcRawInHilRange(uint16_t adc_raw);
uint16_t Scaling_isAdcRawAtHighRail(uint16_t adc_raw);

#endif