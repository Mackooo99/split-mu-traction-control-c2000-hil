#ifndef CONTROLLER_CONFIG_H
#define CONTROLLER_CONFIG_H

#define CONTROLLER_VARIANT_ID               203U
#define CTRL_TS_SEC                         0.0001f

#define SLIP_MIN                            (-1.0f)
#define SLIP_MAX                            1.0f
#define FORCE_MIN_N                         (-6000.0f)
#define FORCE_MAX_N                         6000.0f
#define YAW_RATE_MIN_RAD_S                  (-1.5f)
#define YAW_RATE_MAX_RAD_S                  1.5f
#define YAW_ANGLE_MIN_RAD                   (-0.5f)
#define YAW_ANGLE_MAX_RAD                   0.5f
#define IQ_MIN_A                            0.0f
#define IQ_MAX_A                            60.0f

/* Traction Controller V2. */
#define SLIP_REF                            0.12f
#define SLIP_ON_THRESHOLD                   0.14f
#define SLIP_OFF_THRESHOLD                  0.125f
#define SLIP_FILTER_ALPHA                   0.0305f
#define SLIP_ON_CONFIRM_SAMPLES             20U
#define SLIP_OFF_CONFIRM_SAMPLES            20U
#define SLIP_KP_IQ                          120.0f
#define SLIP_KI_IQ                          400.0f
#define SLIP_INTEGRATOR_MAX_A               25.0f
#define SLIP_INTEGRATOR_DECAY               0.995f
#define SLIP_REDUCTION_MAX_A                55.0f
#define TC_REDUCTION_APPLY_RATE_A_S         3000.0f
#define TC_REDUCTION_RELEASE_RATE_A_S       600.0f

/* Yaw Controller V2. */
#define YAW_RATE_FILTER_ALPHA               0.0155f
#define YAW_ANGLE_FILTER_ALPHA              0.0078f
#define YAW_RATE_KP_IQ                      80.0f
#define YAW_ANGLE_KP_IQ                     30.0f
#define FORCE_DIFF_FF_TO_IQ_GAIN            0.002f
#define YAW_RATE_ERROR_DEAD_ZONE_RAD_S      0.002f
#define YAW_ANGLE_ERROR_DEAD_ZONE_RAD       0.001f
#define FORCE_DIFF_DEAD_ZONE_N              100.0f
#define YAW_COMMAND_MAX_A                   30.0f
#define YAW_COMMAND_SLEW_RATE_A_S           2000.0f
#define YAW_ACTIVE_THRESHOLD_A              0.1f

#define CONTROLLER_FAULT_SAFE_IQ_A          0.0f

#endif
