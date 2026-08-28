#include "my_foc_bridge.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim8;

#define PWM_PERIOD 4199.0f
#define _2PI    6.283185307f
#define _PI     3.141592653f
#define POLE_PAIRS 7
#define VOLT_LIMIT 6.0f

float readEncoderAngle(void)
{
    uint8_t data[2];
    HAL_I2C_Mem_Read(&hi2c1, 0x36<<1, 0x0C, I2C_MEMADD_SIZE_8BIT, data, 2, 100);
    uint16_t raw = (data[0] << 8) | data[1];
    return (float)raw / 4095.0f * _2PI;
}

void setTorque(float torque)
{
    float voltage = torque * 2.0f;
    float mech_angle = readEncoderAngle();
    float elec_angle = mech_angle * POLE_PAIRS;

    while(elec_angle > _2PI) elec_angle -= _2PI;
    while(elec_angle < 0) elec_angle += _2PI;

	if(voltage > VOLT_LIMIT) voltage = VOLT_LIMIT;
	if(voltage < -VOLT_LIMIT) voltage = -VOLT_LIMIT;

	float min_voltage = 0.6f;
	if(fabs(voltage) > 0.1f && fabs(voltage) < min_voltage)
	{
		voltage = voltage > 0 ? min_voltage : -min_voltage;
	}
		float torque_angle = elec_angle;
	
    if(torque > 0) {
        torque_angle -= 1.5708f;
    } else {
        torque_angle += 1.5708f;
    }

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
	
	float test_angle = readEncoderAngle();
    printf("Encoder Check: %.2f rad\r\n", test_angle);
    
    printf("Motor Init Done\r\n");
}

void my_foc_loop(float target_angle)
{
    float current_angle = readEncoderAngle();
    float error = target_angle - current_angle;

    while(error > _PI) error -= _2PI;
    while(error < -_PI) error += _2PI;

    float Kp = 2.2f;   
	float Kd = 1.0f;  

    static float last_error = 0;
    float delta_error = error - last_error;
    last_error = error;

    float torque = error * Kp + delta_error * Kd;
	
	static int print_cnt = 0;
    if(++print_cnt >= 100)  
    {
        printf("Target:%.2f Current:%.2f Error:%.2f\r\n", target_angle, current_angle, error);
        print_cnt = 0;
    }
    setTorque(torque);
}