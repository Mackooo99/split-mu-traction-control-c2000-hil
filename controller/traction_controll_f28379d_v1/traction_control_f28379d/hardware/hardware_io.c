#include "driverlib.h"
#include "device.h"
#include "hardware_io.h"
#include "signal_scaling.h"

#define ADC_ACQUISITION_WINDOW  15U

volatile uint16_t g_hardware_pwm_fl_compare = PWMDAC_COMPARE_MIN;
volatile uint16_t g_hardware_pwm_fr_compare = PWMDAC_COMPARE_MIN;

volatile uint16_t g_hardware_iq_driver_fl_raw = 0U;
volatile uint16_t g_hardware_iq_driver_fr_raw = 0U;
volatile float g_hardware_iq_driver_fl_voltage = 0.0f;
volatile float g_hardware_iq_driver_fr_voltage = 0.0f;
volatile uint16_t g_hardware_iq_driver_high_rail_mask = 0U;

static volatile uint16_t adc_slip_fl_raw = 0U;
static volatile uint16_t adc_slip_fr_raw = 0U;
static volatile uint16_t adc_fx_fl_raw = 0U;
static volatile uint16_t adc_fx_fr_raw = 0U;
static volatile uint16_t adc_yaw_rate_raw = 0U;
static volatile uint16_t adc_yaw_angle_raw = 0U;
static volatile uint16_t adc_iq_driver_fl_raw = 0U;
static volatile uint16_t adc_iq_driver_fr_raw = 0U;

static volatile uint16_t latched_hardware_faults =
    CONTROLLER_FAULT_NONE;

static void initGPIO(void)
{
    /*
     * Controller -> HIL:
     *
     * GPIO157 / ePWM7A -> PWM-DAC3 -> HIL AI5 -> FL_input
     * GPIO158 / ePWM7B -> PWM-DAC4 -> HIL AI6 -> FR_input
     */
    GPIO_setPinConfig(GPIO_157_EPWM7A);
    GPIO_setDirectionMode(157U, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(157U, GPIO_PIN_TYPE_STD);

    GPIO_setPinConfig(GPIO_158_EPWM7B);
    GPIO_setDirectionMode(158U, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(158U, GPIO_PIN_TYPE_STD);
}

static void initADCModule(uint32_t base)
{
    ADC_setPrescaler(base, ADC_CLK_DIV_4_0);

    ADC_setMode(
        base,
        ADC_RESOLUTION_12BIT,
        ADC_MODE_SINGLE_ENDED);

    ADC_setInterruptPulseMode(
        base,
        ADC_PULSE_END_OF_CONV);

    ADC_enableConverter(base);
}

static void initADC(void)
{
    initADCModule(ADCA_BASE);
    initADCModule(ADCB_BASE);
    initADCModule(ADCC_BASE);

    /*
     * ADCC has the longest conversion sequence because both
     * driver-current magnitudes are now routed through AO10/AO13.
     */
    ADC_setSOCPriority(
        ADCA_BASE,
        ADC_PRI_THRU_SOC1_HIPRI);

    ADC_setSOCPriority(
        ADCB_BASE,
        ADC_PRI_THRU_SOC1_HIPRI);

    ADC_setSOCPriority(
        ADCC_BASE,
        ADC_PRI_THRU_SOC3_HIPRI);

    DEVICE_DELAY_US(1000U);
}

static void initADCTriggerPWM(void)
{
    /*
     * ePWM1 generates the common 10 kHz ADC trigger.
     */
    EPWM_setTimeBasePeriod(
        EPWM1_BASE,
        9999U);

    EPWM_setClockPrescaler(
        EPWM1_BASE,
        EPWM_CLOCK_DIVIDER_1,
        EPWM_HSCLOCK_DIVIDER_1);

    EPWM_setTimeBaseCounter(
        EPWM1_BASE,
        0U);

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

    EPWM_enableADCTrigger(
        EPWM1_BASE,
        EPWM_SOC_A);

    EPWM_setEmulationMode(
        EPWM1_BASE,
        EPWM_EMULATION_FREE_RUN);
}

static void initOutputPWMDAC(void)
{
    /*
     * ePWM7A/ePWM7B drive PWM-DAC3/PWM-DAC4.
     * With a 100 MHz TBCLK and TBPRD=1000, PWM is about 100 kHz.
     */
    EPWM_setTimeBasePeriod(
        EPWM7_BASE,
        PWMDAC_PERIOD_COUNTS);

    EPWM_setClockPrescaler(
        EPWM7_BASE,
        EPWM_CLOCK_DIVIDER_1,
        EPWM_HSCLOCK_DIVIDER_1);

    EPWM_setTimeBaseCounter(
        EPWM7_BASE,
        0U);

    EPWM_setTimeBaseCounterMode(
        EPWM7_BASE,
        EPWM_COUNTER_MODE_UP);

    EPWM_disablePhaseShiftLoad(EPWM7_BASE);

    EPWM_setCounterCompareShadowLoadMode(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_A,
        EPWM_COMP_LOAD_ON_CNTR_ZERO);

    EPWM_setCounterCompareShadowLoadMode(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_B,
        EPWM_COMP_LOAD_ON_CNTR_ZERO);

    EPWM_setActionQualifierAction(
        EPWM7_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_HIGH,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);

    EPWM_setActionQualifierAction(
        EPWM7_BASE,
        EPWM_AQ_OUTPUT_A,
        EPWM_AQ_OUTPUT_LOW,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);

    EPWM_setActionQualifierAction(
        EPWM7_BASE,
        EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_HIGH,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);

    EPWM_setActionQualifierAction(
        EPWM7_BASE,
        EPWM_AQ_OUTPUT_B,
        EPWM_AQ_OUTPUT_LOW,
        EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPB);

    EPWM_setCounterCompareValue(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_A,
        PWMDAC_COMPARE_MIN);

    EPWM_setCounterCompareValue(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_B,
        PWMDAC_COMPARE_MIN);

    EPWM_setEmulationMode(
        EPWM7_BASE,
        EPWM_EMULATION_FREE_RUN);
}

static void initPWM(void)
{
    initADCTriggerPWM();
    initOutputPWMDAC();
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

    /* AO4: Fx_FR -> ADCINA3 -> ADCA SOC1. */
    ADC_setupSOC(
        ADCA_BASE,
        ADC_SOC_NUMBER1,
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

    /* AO6: yaw_angle -> ADCINB2 -> ADCB SOC1. */
    ADC_setupSOC(
        ADCB_BASE,
        ADC_SOC_NUMBER1,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN2,
        ADC_ACQUISITION_WINDOW);

    /* AO2: slip_FR -> ADCINC3 -> ADCC SOC0. */
    ADC_setupSOC(
        ADCC_BASE,
        ADC_SOC_NUMBER0,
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

    /*
     * New current-input channels:
     *
     * AO10 -> ADCINC5 -> FL magnitude
     * AO13 -> ADCINC4 -> FR magnitude
     */
    ADC_setupSOC(
        ADCC_BASE,
        ADC_SOC_NUMBER2,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN5,
        ADC_ACQUISITION_WINDOW);

    ADC_setupSOC(
        ADCC_BASE,
        ADC_SOC_NUMBER3,
        ADC_TRIGGER_EPWM1_SOCA,
        ADC_CH_ADCIN4,
        ADC_ACQUISITION_WINDOW);

    /*
     * ADCC owns the longest sequence. Generate the CPU interrupt only
     * after its fourth conversion has completed.
     */
    ADC_setInterruptSource(
        ADCC_BASE,
        ADC_INT_NUMBER1,
        ADC_SOC_NUMBER3);

    ADC_disableContinuousMode(
        ADCC_BASE,
        ADC_INT_NUMBER1);

    ADC_enableInterrupt(
        ADCC_BASE,
        ADC_INT_NUMBER1);

    ADC_clearInterruptStatus(
        ADCC_BASE,
        ADC_INT_NUMBER1);
}

static uint16_t rawInputFault(
    uint16_t raw,
    uint16_t fault_bit)
{
    return (Scaling_isAdcRawInHilRange(raw) != 0U)
        ? CONTROLLER_FAULT_NONE
        : fault_bit;
}

void HardwareIO_clearControlInterrupt(void)
{
    ADC_clearInterruptStatus(
        ADCC_BASE,
        ADC_INT_NUMBER1);

    if (ADC_getInterruptOverflowStatus(
            ADCC_BASE,
            ADC_INT_NUMBER1))
    {
        latched_hardware_faults |=
            CONTROLLER_FAULT_ADC_OVERFLOW;

        ADC_clearInterruptOverflowStatus(
            ADCC_BASE,
            ADC_INT_NUMBER1);

        ADC_clearInterruptStatus(
            ADCC_BASE,
            ADC_INT_NUMBER1);
    }

    Interrupt_clearACKGroup(
        INTERRUPT_ACK_GROUP1);
}

void HardwareIO_init(void)
{
    SysCtl_disablePeripheral(
        SYSCTL_PERIPH_CLK_TBCLKSYNC);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_EPWM1);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_EPWM7);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_ADCA);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_ADCB);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_ADCC);

    HardwareIO_resetFaults();

    initGPIO();
    initADC();
    initPWM();
    initADCSOC();
}

void HardwareIO_start(void)
{
    ADC_clearInterruptStatus(
        ADCC_BASE,
        ADC_INT_NUMBER1);

    SysCtl_enablePeripheral(
        SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

void HardwareIO_resetFaults(void)
{
    latched_hardware_faults =
        CONTROLLER_FAULT_NONE;

    g_hardware_iq_driver_high_rail_mask = 0U;
}

void HardwareIO_readInputs(ControllerInputs *inputs)
{
    uint16_t current_faults;

    if (inputs == 0)
    {
        return;
    }

    adc_slip_fl_raw =
        ADC_readResult(
            ADCARESULT_BASE,
            ADC_SOC_NUMBER0);

    adc_fx_fr_raw =
        ADC_readResult(
            ADCARESULT_BASE,
            ADC_SOC_NUMBER1);

    adc_fx_fl_raw =
        ADC_readResult(
            ADCBRESULT_BASE,
            ADC_SOC_NUMBER0);

    adc_yaw_angle_raw =
        ADC_readResult(
            ADCBRESULT_BASE,
            ADC_SOC_NUMBER1);

    adc_slip_fr_raw =
        ADC_readResult(
            ADCCRESULT_BASE,
            ADC_SOC_NUMBER0);

    adc_yaw_rate_raw =
        ADC_readResult(
            ADCCRESULT_BASE,
            ADC_SOC_NUMBER1);

    /*
    * Temporary traction-control input mapping:
    *
    * HIL AO5 -> ADCC ADCIN2 -> FL driver-current magnitude
    * HIL AO6 -> ADCB ADCIN2 -> FR driver-current magnitude
    *
    * AO5/AO6 originally carried yaw signals.
    */
    adc_iq_driver_fl_raw = adc_yaw_rate_raw;
    adc_iq_driver_fr_raw = adc_yaw_angle_raw;
/*
    adc_iq_driver_fl_raw =
        ADC_readResult(
            ADCCRESULT_BASE,
            ADC_SOC_NUMBER2);

    adc_iq_driver_fr_raw =
        ADC_readResult(
            ADCCRESULT_BASE,
            ADC_SOC_NUMBER3);*/

    g_hardware_iq_driver_fl_raw =
        adc_iq_driver_fl_raw;

    g_hardware_iq_driver_fr_raw =
        adc_iq_driver_fr_raw;

    g_hardware_iq_driver_fl_voltage =
        Scaling_adcToVoltage(adc_iq_driver_fl_raw);

    g_hardware_iq_driver_fr_voltage =
        Scaling_adcToVoltage(adc_iq_driver_fr_raw);

    g_hardware_iq_driver_high_rail_mask = 0U;

    if (Scaling_isAdcRawAtHighRail(
            adc_iq_driver_fl_raw) != 0U)
    {
        g_hardware_iq_driver_high_rail_mask |= 0x0001U;
    }

    if (Scaling_isAdcRawAtHighRail(
            adc_iq_driver_fr_raw) != 0U)
    {
        g_hardware_iq_driver_high_rail_mask |= 0x0002U;
    }

    inputs->slip_fl =
        Scaling_adcToSlip(adc_slip_fl_raw);

    inputs->slip_fr =
        Scaling_adcToSlip(adc_slip_fr_raw);

    inputs->fx_fl_n =
        Scaling_adcToForceN(adc_fx_fl_raw);

    inputs->fx_fr_n =
        Scaling_adcToForceN(adc_fx_fr_raw);

    inputs->yaw_rate_rad_s =
        Scaling_adcToYawRate(adc_yaw_rate_raw);

    inputs->yaw_angle_rad =
        Scaling_adcToYawAngle(adc_yaw_angle_raw);

    /* Current HIL experiment is straight-line split-mu tracking. */
    inputs->yaw_rate_ref_rad_s = 0.0f;
    inputs->yaw_angle_ref_rad = 0.0f;

    inputs->iq_driver_fl_a =
        Scaling_adcToIqA(adc_iq_driver_fl_raw);

    inputs->iq_driver_fr_a =
        Scaling_adcToIqA(adc_iq_driver_fr_raw);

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

void HardwareIO_writeOutputs(
    const ControllerOutputs *outputs)
{
    if (outputs == 0)
    {
        return;
    }

    g_hardware_pwm_fl_compare =
        Scaling_iqToPwmCompare(
            outputs->iq_safe_fl_a);

    g_hardware_pwm_fr_compare =
        Scaling_iqToPwmCompare(
            outputs->iq_safe_fr_a);

    EPWM_setCounterCompareValue(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_A,
        g_hardware_pwm_fl_compare);

    EPWM_setCounterCompareValue(
        EPWM7_BASE,
        EPWM_COUNTER_COMPARE_B,
        g_hardware_pwm_fr_compare);
}