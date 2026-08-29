#ifndef MY_FOC_BRIDGE__H
#define MY_FOC_BRIDGE__H

#define LOOP_PERIOD_MS  1U

/* Safe motor lifecycle. None of these functions changes the CubeMX pin map. */
int foc_prepare(void);
int foc_start_alignment(void);
int foc_poll_alignment(void);
void foc_stop(void);

/* Controllers are executed only while the application is RUNNING. */
float velocityLoop(float target_velocity);
float positionLoop(float target_angle);

/* Status values used by the serial STATUS command. */
float foc_get_angle(void);
float foc_get_position(void);
float foc_get_position_error(void);
float foc_get_velocity_target(void);
float foc_get_velocity(void);
float foc_get_torque(void);
float foc_get_pwm_percent(void);
int foc_sensor_ok(void);

#endif
