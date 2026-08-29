#ifndef MY_FOC_BRIDGE__H
#define MY_FOC_BRIDGE__H

#define LOOP_PERIOD_MS  1U

/* Safe motor lifecycle. None of these functions changes the CubeMX pin map. */
int foc_prepare(void);
int foc_start_alignment(void);
int foc_poll_alignment(void);
void foc_stop(void);

/* Existing velocity controller, executed only while the application is RUNNING. */
float velocityLoop(float target_velocity);

/* Status values used by the serial STATUS command. */
float foc_get_angle(void);
float foc_get_velocity(void);
float foc_get_torque(void);
float foc_get_pwm_percent(void);
int foc_sensor_ok(void);

#endif
