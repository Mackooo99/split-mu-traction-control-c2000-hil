#include "driverlib.h"
#include "device.h"

#include "hardware_io.h"
#include "signal_scaling.h"

#define PWM_FL_BASE EPWM2_BASE
#define PWM_FR_BASE EPWM3_BASE

static volatile uint16_t adc_slip_fl_raw = 0U;
static volatile uint16_t adc_slip_fr_raw = 0U;
static volatile uint16_t adc_fx_fl_raw = 0U;
static volatile uint16_t adc_fx_fr_raw = 0U;
static volatile uint16_t adc_yaw_rate_raw = 0U;
static volatile uint16_t adc_yaw_angle_raw = 0U;
static volatile uint16_t adc_iq_driver_fl_raw = 0U;
static volatile uint16_t adc_iq_driver_fr_raw = 0U;

static void initGPIO(void)
{
    GPIO_setPadConfig(2U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_2_EPWM2A);

    GPIO_setPadConfig(4U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_4_EPWM3A);
}

static void initADC(void)
{
    ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_4_0);
    ADC_setMode(ADCA_BASE,
                ADC_RESOLUTION_12BIT,
                ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(ADCA_BASE,
                              ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(ADCA_BASE);

    DEVICE_DELAY_US(1000U);
}

static void initPWM(void)
{
    /*
     * ePWM1: trigger za ADC
     */
    EPWM_setTimeBasePeriod(EPWM1_BASE, 9999U);
    EPWM_setClockPrescaler(EPWM1_BASE,
                           EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE,
                                EPWM_COUNTER_MODE_UP);

    EPWM_setCounterCompareValue(EPWM1_BASE,
                                EPWM_COUNTER_COMPARE_A,
                                1000U);

    EPWM_setADCTriggerSource(EPWM1_BASE,
                             EPWM_SOC_A,
                             EPWM_SOC_TBCTR_U_CMPA);

    EPWM_setADCTriggerEventPrescale(EPWM1_BASE,
                                    EPWM_SOC_A,
                                    1U);

    EPWM_enableADCTrigger(EPWM1_BASE,
                          EPWM_SOC_A);

    /*
     * ePWM2: privremeni FL izlaz
     */
    EPWM_setTimeBasePeriod(EPWM2_BASE, 1000U);
    EPWM_setClockPrescaler(EPWM2_BASE,
                           EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(EPWM2_BASE,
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

    /*
     * ePWM3: privremeni FR izlaz
     */
    EPWM_setTimeBasePeriod(EPWM3_BASE, 1000U);
    EPWM_setClockPrescaler(EPWM3_BASE,
                           EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBaseCounterMode(EPWM3_BASE,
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
    /*
     * Privremeno samo jedan ADC kanal.
     * ADCIN14 preuzet iz postojećeg asinhroni_motor.c primera.
     */
    ADC_setupSOC(ADCA_BASE,
                 ADC_SOC_NUMBER0,
                 ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN14,
                 15U);

    ADC_setInterruptSource(ADCA_BASE,
                           ADC_INT_NUMBER1,
                           ADC_SOC_NUMBER0);

    ADC_enableInterrupt(ADCA_BASE,
                        ADC_INT_NUMBER1);

    ADC_clearInterruptStatus(ADCA_BASE,
                             ADC_INT_NUMBER1);
}

void HardwareIO_clearControlInterrupt(void)
{
    ADC_clearInterruptStatus(ADCA_BASE,
                             ADC_INT_NUMBER1);

    if (ADC_getInterruptOverflowStatus(
            ADCA_BASE,
            ADC_INT_NUMBER1))
    {
        ADC_clearInterruptOverflowStatus(
            ADCA_BASE,
            ADC_INT_NUMBER1);

        ADC_clearInterruptStatus(
            ADCA_BASE,
            ADC_INT_NUMBER1);
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

void HardwareIO_init(void)
{
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM1);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM2);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_EPWM3);

    initGPIO();
    initADC();
    initPWM();
    initADCSOC();

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

void HardwareIO_readInputs(ControllerInputs *inputs)
{
    uint16_t raw;

    if (inputs == 0)
    {
        return;
    }

    raw = ADC_readResult(ADCARESULT_BASE,
                         ADC_SOC_NUMBER0);

    adc_slip_fl_raw = raw;

    inputs->slip_fl =
        Scaling_adcToSlip(adc_slip_fl_raw);

    /*
     * Ostali signali privremeno na nulu dok ne mapiramo kanale.
     */
    inputs->slip_fr = 0.0f;
    inputs->fx_fl_n = 0.0f;
    inputs->fx_fr_n = 0.0f;
    inputs->yaw_rate_rad_s = 0.0f;
    inputs->yaw_angle_rad = 0.0f;
    inputs->iq_driver_fl_a = 30.0f;
    inputs->iq_driver_fr_a = 30.0f;
}

void HardwareIO_writeOutputs(const ControllerOutputs *outputs)
{
    uint16_t compare_fl;
    uint16_t compare_fr;

    if (outputs == 0)
    {
        return;
    }

    compare_fl =
        Scaling_iqToPwmCompare(outputs->iq_safe_fl_a);

    compare_fr =
        Scaling_iqToPwmCompare(outputs->iq_safe_fr_a);

    EPWM_setCounterCompareValue(
        PWM_FL_BASE,
        EPWM_COUNTER_COMPARE_A,
        compare_fl);

    EPWM_setCounterCompareValue(
        PWM_FR_BASE,
        EPWM_COUNTER_COMPARE_A,
        compare_fr);
}

