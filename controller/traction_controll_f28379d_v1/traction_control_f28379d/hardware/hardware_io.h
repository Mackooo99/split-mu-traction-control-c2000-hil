#ifndef HARDWARE_IO_H
#define HARDWARE_IO_H

#include <stdint.h>
#include "app/controller_types.h"

void HardwareIO_init(void);
void HardwareIO_start(void);
void HardwareIO_readInputs(ControllerInputs *inputs);
void HardwareIO_writeOutputs(const ControllerOutputs *outputs);
void HardwareIO_clearControlInterrupt(void);
void HardwareIO_resetFaults(void);

/* Last ePWM7 compare values written to the PWM-DAC outputs. */
extern volatile uint16_t g_hardware_pwm_fl_compare;
extern volatile uint16_t g_hardware_pwm_fr_compare;

/*
 * Raw and converted diagnostics for the two driver-current inputs.
 *
 * Final mapping:
 *   HIL AO10 -> ADCINC5 -> FL driver-current magnitude
 *   HIL AO13 -> ADCINC4 -> FR driver-current magnitude
 */
extern volatile uint16_t g_hardware_iq_driver_fl_raw;
extern volatile uint16_t g_hardware_iq_driver_fr_raw;
extern volatile float g_hardware_iq_driver_fl_voltage;
extern volatile float g_hardware_iq_driver_fr_voltage;

/* Bit 0 = FL ADC at high rail, bit 1 = FR ADC at high rail. */
extern volatile uint16_t g_hardware_iq_driver_high_rail_mask;

#endif