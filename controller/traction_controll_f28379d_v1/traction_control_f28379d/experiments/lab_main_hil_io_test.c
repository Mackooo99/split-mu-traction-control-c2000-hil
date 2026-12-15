/*
 * Hardware I/O validation program from the PWM-DAC HIL work (branch
 * fix/pwmdac-hil-interface). Kept for reference; excluded from the CCS
 * build because it defines its own main().
 */
#include "driverlib.h"
#include "device.h"

#include "hardware/hardware_io.h"

/*
 * Hardware communication validation:
 *
 * Phase 0: FL = 12 A, FR = 48 A
 * Phase 1: FL = 48 A, FR = 12 A
 *
 * The phase changes every three seconds when the ADC/control ISR
 * runs at 10 kHz.
 */
#define CONTROL_ISR_HZ             10000UL
#define TEST_PHASE_SECONDS             3UL
#define TEST_PHASE_ISR_COUNT       \
    (CONTROL_ISR_HZ * TEST_PHASE_SECONDS)

#define TEST_FL_LOW_A                 12.0f
#define TEST_FL_HIGH_A                48.0f

volatile ControllerInputs g_inputs;
volatile ControllerOutputs g_outputs;

volatile uint32_t g_isr_count = 0UL;
volatile uint32_t g_phase_isr_count = 0UL;
volatile uint16_t g_test_phase = 0U;
volatile uint16_t g_fault_flags = 0U;

volatile float g_command_fl_a = 0.0f;
volatile float g_command_fr_a = 0.0f;

volatile float g_measured_slip_fl = 0.0f;
volatile float g_measured_slip_fr = 0.0f;
volatile float g_measured_fx_fl_n = 0.0f;
volatile float g_measured_fx_fr_n = 0.0f;
volatile float g_measured_yaw_rate_rad_s = 0.0f;
volatile float g_measured_yaw_angle_rad = 0.0f;
volatile float g_measured_iq_driver_fl_a = 0.0f;
volatile float g_measured_iq_driver_fr_a = 0.0f;

__interrupt void controlISR(void);

int main(void)
{
    Device_init();
    Device_initGPIO();

    Interrupt_initModule();
    Interrupt_initVectorTable();

    HardwareIO_init();

    Interrupt_register(
        INT_ADCA1,
        &controlISR);

    Interrupt_enable(INT_ADCA1);

    EINT;
    ERTM;

    HardwareIO_start();

    while (1)
    {
        NOP;
    }
}

__interrupt void controlISR(void)
{
    ControllerInputs inputs;
    ControllerOutputs outputs = {0};

    g_isr_count++;
    g_phase_isr_count++;

    HardwareIO_readInputs(&inputs);

    outputs.iq_safe_fl_a =
    inputs.iq_driver_fl_a;

    outputs.iq_safe_fr_a =
    inputs.iq_driver_fr_a;

    outputs.tc_active = 0U;
    outputs.yaw_active = 0U;
    outputs.safety_active = 0U;

    HardwareIO_writeOutputs(&outputs);

    /*
     * CCS-visible diagnostics.
     */
    g_inputs = inputs;
    g_outputs = outputs;

    g_fault_flags = inputs.fault_flags;

    g_command_fl_a = outputs.iq_safe_fl_a;
    g_command_fr_a = outputs.iq_safe_fr_a;

    g_measured_slip_fl = inputs.slip_fl;
    g_measured_slip_fr = inputs.slip_fr;
    g_measured_fx_fl_n = inputs.fx_fl_n;
    g_measured_fx_fr_n = inputs.fx_fr_n;
    g_measured_yaw_rate_rad_s = inputs.yaw_rate_rad_s;
    g_measured_yaw_angle_rad = inputs.yaw_angle_rad;
    g_measured_iq_driver_fl_a = inputs.iq_driver_fl_a;
    g_measured_iq_driver_fr_a = inputs.iq_driver_fr_a;

    HardwareIO_clearControlInterrupt();
}