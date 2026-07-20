#include "driverlib.h"
#include "device.h"

#include "hardware/hardware_io.h"

/*
 * Safe pass-through validation.
 *
 * Keep EI = 0 in the HIL model.
 *
 * Expected steady-state driver magnitudes during this test are around 4 A.
 * If either ADC input reaches the high rail or exceeds the temporary
 * validation limit, both output commands are forced to zero.
 */
#define PASSTHROUGH_TEST_MAX_A       10.0f

volatile ControllerInputs g_inputs;
volatile ControllerOutputs g_outputs;

volatile uint32_t g_isr_count = 0UL;
volatile uint16_t g_fault_flags = 0U;
volatile uint16_t g_passthrough_valid = 0U;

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

    /*
     * The longest ADC sequence is now on ADCC.
     */
    Interrupt_register(
        INT_ADCC1,
        &controlISR);

    Interrupt_enable(INT_ADCC1);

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

    HardwareIO_readInputs(&inputs);

    g_passthrough_valid =
        ((g_hardware_iq_driver_high_rail_mask == 0U) &&
         (inputs.iq_driver_fl_a <= PASSTHROUGH_TEST_MAX_A) &&
         (inputs.iq_driver_fr_a <= PASSTHROUGH_TEST_MAX_A))
        ? 1U
        : 0U;

    if (g_passthrough_valid != 0U)
    {
        outputs.iq_safe_fl_a =
            inputs.iq_driver_fl_a;

        outputs.iq_safe_fr_a =
            inputs.iq_driver_fr_a;
    }
    else
    {
        outputs.iq_safe_fl_a = 0.0f;
        outputs.iq_safe_fr_a = 0.0f;
    }

    outputs.tc_active = 0U;
    outputs.yaw_active = 0U;
    outputs.safety_active =
        (g_passthrough_valid != 0U) ? 0U : 1U;

    HardwareIO_writeOutputs(&outputs);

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