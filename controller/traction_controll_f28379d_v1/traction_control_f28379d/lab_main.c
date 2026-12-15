#include "driverlib.h"
#include "device.h"

#include "app/controller.h"
#include "hardware/hardware_io.h"

static ControllerState g_controller_state;

volatile ControllerInputs g_inputs;
volatile ControllerOutputs g_outputs;
volatile uint32_t g_isr_count = 0U;

__interrupt void controlISR(void);

int main(void)
{
    Device_init();
    Device_initGPIO();

    Interrupt_initModule();
    Interrupt_initVectorTable();

    Controller_init(&g_controller_state);
    HardwareIO_init();

    Interrupt_register(INT_ADCA1, &controlISR);
    Interrupt_enable(INT_ADCA1);

    /* Start ePWM/ADC triggering only after the ISR is installed. */
    HardwareIO_start();

    EINT;
    ERTM;

    while (1)
    {
        /* Real-time control runs inside controlISR(). */
    }
}

__interrupt void controlISR(void)
{
    ControllerInputs inputs;
    ControllerOutputs outputs;

    g_isr_count++;

    HardwareIO_readInputs(&inputs);

    Controller_step(
        &inputs,
        &g_controller_state,
        &outputs);

    HardwareIO_writeOutputs(&outputs);

    /* Copies for CCS Watch/debugging. */
    g_inputs = inputs;
    g_outputs = outputs;

    HardwareIO_clearControlInterrupt();
}
