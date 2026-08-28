#include "my_foc_bridge.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim8;

static float last_angle = 0.0f;
static float velocity_raw = 0.0f;
static float velocity_filtered = 0.0f;
static float integral = 0.0f;
static int32_t turn_count = 0;       
static float last_raw_angle = 0.0f; 
float zero_elec_offset = 0.0f;

float debug_velocity = 0.0f;
float debug_torque = 0.0f;

#define PWM_PERIOD 4199.0f
#define _2PI    6.283185307f
#define _PI     3.141592653f     //速度环变量
#define POLE_PAIRS 7
#define VOLT_LIMIT 6.0f

#define VELOCITY_KP     0.06f
#define VELOCITY_KI     0.12f
#define LPF_ALPHA       0.05f    
#define INTEGRAL_LIMIT  3.0f    //速度环参数
#define LOOP_PERIOD_MS  1 

float readEncoderAngle(void)
{
    uint8_t data[2];
    if (HAL_I2C_Mem_Read(&hi2c1, 0x36<<1, 0x0C, I2C_MEMADD_SIZE_8BIT, data, 2, 10) == HAL_OK) 
    {
        uint16_t raw = (data[0] << 8) | data[1];
        float raw_angle = (float)raw / 4095.0f * _2PI;

        float delta = raw_angle - last_raw_angle;

        if (delta > _PI) {
            turn_count--;
        } else if (delta < -_PI) {
            turn_count++;
        }
        last_raw_angle = raw_angle;
    }
    return turn_count * _2PI + last_raw_angle;
}

void calibrateEncoder(void)
{
    printf("Starting Calibration...\r\n");
    float test_voltage = 3.0f; 
    float test_angle = 1.5708f; 
    
    float dc_a = 0.5f + 0.5f * test_voltage * sinf(test_angle) / VOLT_LIMIT;
    float dc_b = 0.5f + 0.5f * test_voltage * sinf(test_angle + 2.0944f) / VOLT_LIMIT;
    float dc_c = 0.5f + 0.5f * test_voltage * sinf(test_angle + 4.1888f) / VOLT_LIMIT;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint32_t)(PWM_PERIOD * dc_a));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, (uint32_t)(PWM_PERIOD * dc_b));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, (uint32_t)(PWM_PERIOD * dc_c));

    HAL_Delay(1500); 

    float mech_zero = readEncoderAngle();

    zero_elec_offset = fmodf(mech_zero * POLE_PAIRS - 1.5708f, _2PI); 
	if(zero_elec_offset < 0) zero_elec_offset += _2PI;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0);
    
    printf("Calibration Done! Offset: %.2f rad\r\n", zero_elec_offset);
}

float readEncoderVelocity(float current_angle) 
{

    float delta_angle = current_angle - last_angle;

    velocity_raw = delta_angle * 1000.0f / LOOP_PERIOD_MS;
    velocity_filtered = LPF_ALPHA * velocity_raw + (1.0f - LPF_ALPHA) * velocity_filtered;

    last_angle = current_angle;
    return velocity_filtered;
}

void setTorque(float torque, float mech_angle)
{
    float voltage = torque * 2.0f;
    
    mech_angle = fmodf(mech_angle, _2PI);
    if(mech_angle < 0) mech_angle += _2PI;

    float elec_angle = mech_angle * POLE_PAIRS - zero_elec_offset;

    float torque_angle = elec_angle + 1.5708f;

    torque_angle = fmodf(torque_angle, _2PI);
    if(torque_angle < 0) torque_angle += _2PI;

    if(voltage > VOLT_LIMIT) voltage = VOLT_LIMIT;
    if(voltage < -VOLT_LIMIT) voltage = -VOLT_LIMIT;

    float dc_a = 0.5f + 0.5f * voltage * sinf(torque_angle) / VOLT_LIMIT;
    float dc_b = 0.5f + 0.5f * voltage * sinf(torque_angle + 2.0944f) / VOLT_LIMIT;
    float dc_c = 0.5f + 0.5f * voltage * sinf(torque_angle + 4.1888f) / VOLT_LIMIT;

    dc_a = (dc_a>1.0f)?1.0f:(dc_a<0.0f)?0.0f:dc_a;
    dc_b = (dc_b>1.0f)?1.0f:(dc_b<0.0f)?0.0f:dc_b;
    dc_c = (dc_c>1.0f)?1.0f:(dc_c<0.0f)?0.0f:dc_c;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint32_t)(PWM_PERIOD * dc_a));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, (uint32_t)(PWM_PERIOD * dc_b));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, (uint32_t)(PWM_PERIOD * dc_c));
}

void initMotor(void)
{
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);
    __HAL_TIM_MOE_ENABLE(&htim8);
    printf("Motor Init Done\r\n");
}

void my_foc_init(void)
{
    initMotor();
    HAL_Delay (500);
    calibrateEncoder(); 
    printf("Motor Init Done\r\n");
}

float velocityLoop(float target_velocity)
{
    float current_angle = readEncoderAngle(); 
    float current_velocity = readEncoderVelocity(current_angle); // ??????

    float error = target_velocity - current_velocity;

	if(error > -1.5f && error < 1.5f) {
	error = 0.0f; 
	}
	float p_term= VELOCITY_KP * error;
	
    integral += VELOCITY_KI * error * (LOOP_PERIOD_MS / 1000.0f);
    if(integral > INTEGRAL_LIMIT) integral = INTEGRAL_LIMIT;
    if(integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;
    
    float torque = p_term + integral;

    if (torque > 3.0f) torque = 3.0f; 
    if (torque < -3.0f) torque = -3.0f;

    static int cnt = 0;
    if (++cnt >= 100) {
        printf("T_Vel:%.1f C_Vel:%.1f Torq:%.2f\r\n", target_velocity, current_velocity, torque);
        cnt = 0;
    }
	
	debug_velocity = current_velocity;
    debug_torque = torque;
	
    setTorque(torque, current_angle);
    return torque;
}