#ifndef MY_FOC_BRIDGE__H
#define MY_FOC_BRIDGE__H
#define LOOP_PERIOD_MS  1 

float readEncoderAngle(void);
void calibrateEncoder(void);
void setTorque(float torque, float mech_angle);
void initMotor(void);
void my_foc_init(void);
float velocityLoop(float target_velocity);

#endif
