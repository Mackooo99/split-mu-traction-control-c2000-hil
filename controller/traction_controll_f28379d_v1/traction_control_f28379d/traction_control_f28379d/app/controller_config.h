#ifndef CONTROLLER_CONFIG_H
#define CONTROLLER_CONFIG_H

/* Controller execution period. */
#define CTRL_TS_SEC                     0.0001f

/* Physical input ranges from the HIL I/O contract. */
#define SLIP_MIN                        (-1.0f)
#define SLIP_MAX                        1.0f
#define FORCE_MIN_N                     (-6000.0f)
#define FORCE_MAX_N                     6000.0f
#define YAW_RATE_MIN_RAD_S              (-1.5f)
#define YAW_RATE_MAX_RAD_S              1.5f
#define YAW_ANGLE_MIN_RAD               (-0.5f)
#define YAW_ANGLE_MAX_RAD               0.5f
#define IQ_MIN_A                        0.0f
#define IQ_MAX_A                        60.0f

/* Traction-control parameters. */
#define SLIP_REF                        0.12f
#define SLIP_ON_THRESHOLD               0.14f
#define SLIP_OFF_THRESHOLD              0.125f
#define SLIP_KP_IQ                      120.0f

/* Yaw-control parameters. */
#define YAW_RATE_TO_IQ_GAIN             80.0f
#define YAW_ANGLE_TO_IQ_GAIN            30.0f
#define FORCE_DIFF_TO_IQ_GAIN           0.002f
#define YAW_METRIC_DEAD_ZONE            0.02f
#define FORCE_DIFF_DEAD_ZONE_N          100.0f

/* Conservative fail-safe output used when an input fault is detected. */
#define CONTROLLER_FAULT_SAFE_IQ_A      0.0f

#endif
