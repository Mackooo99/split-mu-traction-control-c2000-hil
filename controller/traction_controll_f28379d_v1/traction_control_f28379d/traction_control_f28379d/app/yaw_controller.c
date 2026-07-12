#include "yaw_controller.h"

#define YAW_RATE_TO_IQ_GAIN       80.0f
#define YAW_ANGLE_TO_IQ_GAIN      30.0f
#define FORCE_DIFF_TO_IQ_GAIN     0.002f

#define YAW_METRIC_DEAD_ZONE      0.02f
#define FORCE_DIFF_DEAD_ZONE_N    100.0f

void YawController_step(
    const ControllerInputs *inputs,
    ControllerOutputs *outputs)
{
    float yaw_metric;
    float force_difference_n;

    if ((inputs == 0) || (outputs == 0))
    {
        return;
    }

    yaw_metric =
        YAW_RATE_TO_IQ_GAIN * inputs->yaw_rate_rad_s +
        YAW_ANGLE_TO_IQ_GAIN * inputs->yaw_angle_rad;

    outputs->delta_iq_yaw_fl_a = 0.0f;
    outputs->delta_iq_yaw_fr_a = 0.0f;

    /*
     * Positive yaw metric:
     * reduce FR current.
     *
     * Negative yaw metric:
     * reduce FL current.
     */
    if (yaw_metric > YAW_METRIC_DEAD_ZONE)
    {
        outputs->delta_iq_yaw_fr_a += yaw_metric;
    }
    else if (yaw_metric < -YAW_METRIC_DEAD_ZONE)
    {
        outputs->delta_iq_yaw_fl_a += -yaw_metric;
    }

    force_difference_n =
        inputs->fx_fr_n - inputs->fx_fl_n;

    if (force_difference_n > FORCE_DIFF_DEAD_ZONE_N)
    {
        outputs->delta_iq_yaw_fr_a +=
            FORCE_DIFF_TO_IQ_GAIN * force_difference_n;
    }
    else if (force_difference_n < -FORCE_DIFF_DEAD_ZONE_N)
    {
        outputs->delta_iq_yaw_fl_a +=
            FORCE_DIFF_TO_IQ_GAIN * (-force_difference_n);
    }

    outputs->yaw_active =
        ((outputs->delta_iq_yaw_fl_a > 0.1f) ||
         (outputs->delta_iq_yaw_fr_a > 0.1f))
            ? 1U
            : 0U;
}
