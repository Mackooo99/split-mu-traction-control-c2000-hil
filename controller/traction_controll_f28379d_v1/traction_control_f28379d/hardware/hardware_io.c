#include "driverlib.h"
#include "device.h"
#include "hardware_io.h"
#include "signal_scaling.h"

#define PWM_FL_BASE             EPWM2_BASE
#define PWM_FR_BASE             EPWM3_BASE
#define ADC_ACQUISITION_WINDOW  15U

static volatile uint16_t adc_slip_fl_raw = 0U;
static volatile uint16_t adc_slip_fr_raw = 0U;
static volatile uint16_t adc_fx_fl_raw = 0U;
static volatile uint16_t adc_fx_fr_raw = 0U;
static volatile uint16_t adc_yaw_rate_raw = 0U;
static volatile uint16_t adc_yaw_angle_raw = 0U;
static volatile uint16_t adc_iq_driver_fl_raw = 0U;
static volatile uint16_t adc_iq_driver_fr_raw = 0U;

static volatile uint16_t latched_hardware_faults = CONTROLLER_FAULT_NONE;

static void initGPIO(void)
{
    GPIO_setPadConfig(2U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_2_EPWM2A);

    GPIO_setPadConfig(4U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_4_EPWM3A);
}

static void initADCModule(uint32_t base)
{
    ADC_setPrescaler(base, ADC_CLK_DIV_4_0);
    ADC_setMode(base, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(base, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(base);
}

static void initADC(void)
{
    initADCModule(ADCA_BASE);
    initADCModule(ADCB_BASE);
    initADCModule(ADCC_BASE);

    /*
     * Use numerical SOC priority so that each module converts SOC0, SOC1,
     * ... deterministically after the common ePWM1 SOCA trigger.
     */
    ADC_setSOCPriority(ADCA_BASE, ADC_PRI_THRU_SOC3_HIPRI);
    ADC_setSOCPriority(ADCB_BASE, ADC_PRI_THRU_SOC1_HIPRI);
    ADC_setSOCPriority(ADCC_BASE, ADC_PRI_THRU_SOC1_HIPRI);

    /* TI requires at least 500 us after powering up the ADC cores. */
    DEVICE_DELAY_US(1000U);
}

static void initPWM(void)
{
    /* ePWM1: common trigger for all eight ADC SOCs. */
    EPWM_setTimeBasePeriod(EPWM1_BASE, 9999U);
    EPWM_setClockPrescaler(
        EPWM1_BASE,
        EPWM_CLOCK_DIVIDER_1,
        EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(
        EPWM1_BASE,
        EPWM_COUNTER_MODE_UP);
    EPWM_setCounterCompareValue(
        EPWM1_BASE,
        EPWM_COUNTER_COMPARE_A,
        1000U);
    EPWM_setADCTriggerSource(
        EPWM1_BASE,
        EPWM_SOC_A,
        EPWM_SOC_TBCTR_U_CMPA);
    EPWM_setADCTriggerEventPrescale(
        EPWM1_BASE,
        EPWM_SOC_A,
        1U);
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);

    /* ePWM2: FL safe-current output. */
    EPWM_setTimeBasePeriod(EPWM2_BASE, PWM_COMPARE_MAX);
    EPWM_setClockPrescaler(
        EPWM2_BASE,
        EPWM_CLOCK_DIVIDER_1,
        EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(
        EPWM2_BASE,
        EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setActionQualifierAction(
        EPWM2_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(
        EPWM2_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setCounterCompareValue(
        EPWM2_BASE,
        EPWM_COUNTER_COMPARE_A,
        0U);

    /* ePWM3: FR safe-current output. */
    EPWM_setTimeBasePeriod(EPWM3_BASE, PWM_COMPARE_MAX);
    EPWM_setClockPrescaler(
        EPWM3_BASE,
        EPWM_CLOCK_DIVIDER_1,
        EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(
        EPWM3_BASE,
        EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setActionQualifierAction(
        EPWM3_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(
        EPWM3_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setCounterCompareValue(
        EPWM3_BASE,
        EPWM_COUNTER_COMPARE_A,
        0U);
}

static void initADCSOC(void)
{
    /* AO1: slip_FL -> ADCIN14 -> ADCA SOC0. */
    ADC_setupSOC(
        ADCA_BASE,
        ADC_SOC_NUMBER0,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN14,
        ADC_ACQUISITION_WINDOW);

    /* AO2: slip_FR -> ADCINC3 -> ADCC SOC0. */
    ADC_setupSOC(
        ADCC_BASE,
        ADC_SOC_NUMBER0,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN3,
        ADC_ACQUISITION_WINDOW);

    /* AO3: Fx_FL -> ADCINB3 -> ADCB SOC0. */
    ADC_setupSOC(
        ADCB_BASE,
        ADC_SOC_NUMBER0,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN3,
        ADC_ACQUISITION_WINDOW);

    /* AO4: Fx_FR -> ADCINA3 -> ADCA SOC1. */
    ADC_setupSOC(
        ADCA_BASE,
        ADC_SOC_NUMBER1,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN3,
        ADC_ACQUISITION_WINDOW);

    /* AO5: yaw_rate -> ADCINC2 -> ADCC SOC1. */
    ADC_setupSOC(
        ADCC_BASE,
        ADC_SOC_NUMBER1,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN2,
        ADC_ACQUISITION_WINDOW);

    /* AO6: yaw_angle -> ADCINB2 -> ADCB SOC1. */
    ADC_setupSOC(
        ADCB_BASE,
        ADC_SOC_NUMBER1,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN2,
        ADC_ACQUISITION_WINDOW);

    /* AO7: iq_driver_FL -> ADCINA2 -> ADCA SOC2. */
    ADC_setupSOC(
        ADCA_BASE,
        ADC_SOC_NUMBER2,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN2,
        ADC_ACQUISITION_WINDOW);

    /* AO8: iq_driver_FR -> ADCINA0 -> ADCA SOC3. */
    ADC_setupSOC(
        ADCA_BASE,
        ADC_SOC_NUMBER3,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN0,
        ADC_ACQUISITION_WINDOW);

    /*
     * ADCA has the longest sequence: SOC0..SOC3.
     * Generate the control interrupt only after ADCA EOC3.
     * ADCB and ADCC finish their two conversions earlier.
     */
    ADC_setInterruptSource(
        ADCA_BASE,
        ADC_INT_NUMBER1,
        ADC_SOC_NUMBER3);
    ADC_disableContinuousMode(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}

static uint16_t rawInputFault(uint16_t raw, uint16_t fault_bit)
{
    return (Scaling_isAdcRawInHilRange(raw) != 0U)
        ? CONTROLLER_FAULT_NONE
        : fault_bit;
}

void HardwareIO_clearControlInterrupt(void)
{
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);

    if (ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1))
    {
        latched_hardware_faults |= CONTROLLER_FAULT_ADC_OVERFLOW;

        ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

void HardwareIO_init(void)
{
    /* Keep all ePWM time bases stopped until the ISR is registered. */
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM3);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCA);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCB);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_ADCC);

    HardwareIO_resetFaults();
    initGPIO();
    initADC();
    initPWM();
    initADCSOC();
}

void HardwareIO_start(void)
{
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

void HardwareIO_resetFaults(void)
{
    latched_hardware_faults = CONTROLLER_FAULT_NONE;
}

void HardwareIO_readInputs(ControllerInputs *inputs)
{
    uint16_t current_faults;

    if (inputs == 0)
    {
        return;
    }

    adc_slip_fl_raw =
        ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0);
    adc_slip_fr_raw =
        ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0);
    adc_fx_fl_raw =
        ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0);
    adc_fx_fr_raw =
        ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1);
    adc_yaw_rate_raw =
        ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER1);
    adc_yaw_angle_raw =
        ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER1);
    adc_iq_driver_fl_raw =
        ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER2);
    adc_iq_driver_fr_raw =
        ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER3);

    inputs->slip_fl = Scaling_adcToSlip(adc_slip_fl_raw);
    inputs->slip_fr = Scaling_adcToSlip(adc_slip_fr_raw);
    inputs->fx_fl_n = Scaling_adcToForceN(adc_fx_fl_raw);
    inputs->fx_fr_n = Scaling_adcToForceN(adc_fx_fr_raw);
    inputs->yaw_rate_rad_s = Scaling_adcToYawRate(adc_yaw_rate_raw);
    inputs->yaw_angle_rad = Scaling_adcToYawAngle(adc_yaw_angle_raw);

    /* Current HIL experiment is straight-line split-mu tracking. */
    inputs->yaw_rate_ref_rad_s = 0.0f;
    inputs->yaw_angle_ref_rad = 0.0f;

    inputs->iq_driver_fl_a = Scaling_adcToIqA(adc_iq_driver_fl_raw);
    inputs->iq_driver_fr_a = Scaling_adcToIqA(adc_iq_driver_fr_raw);

    current_faults = latched_hardware_faults;
    current_faults |= rawInputFault(
        adc_slip_fl_raw,
        CONTROLLER_FAULT_SLIP_FL);
    current_faults |= rawInputFault(
        adc_slip_fr_raw,
        CONTROLLER_FAULT_SLIP_FR);
    current_faults |= rawInputFault(
        adc_fx_fl_raw,
        CONTROLLER_FAULT_FX_FL);
    current_faults |= rawInputFault(
        adc_fx_fr_raw,
        CONTROLLER_FAULT_FX_FR);
    current_faults |= rawInputFault(
        adc_yaw_rate_raw,
        CONTROLLER_FAULT_YAW_RATE);
    current_faults |= rawInputFault(
        adc_yaw_angle_raw,
        CONTROLLER_FAULT_YAW_ANGLE);
    current_faults |= rawInputFault(
        adc_iq_driver_fl_raw,
        CONTROLLER_FAULT_IQ_DRIVER_FL);
    current_faults |= rawInputFault(
        adc_iq_driver_fr_raw,
        CONTROLLER_FAULT_IQ_DRIVER_FR);

    inputs->fault_flags = current_faults;
}

void HardwareIO_writeOutputs(const ControllerOutputs *outputs)
{
    uint16_t compare_fl;
    uint16_t compare_fr;

    if (outputs == 0)
    {
        return;
    }

    compare_fl = Scaling_iqToPwmCompare(outputs->iq_safe_fl_a);
    compare_fr = Scaling_iqToPwmCompare(outputs->iq_safe_fr_a);

    EPWM_setCounterCompareValue(
        PWM_FL_BASE,
        EPWM_COUNTER_COMPARE_A,
        compare_fl);
    EPWM_setCounterCompareValue(
        PWM_FR_BASE,
        EPWM_COUNTER_COMPARE_A,
        compare_fr);
}
