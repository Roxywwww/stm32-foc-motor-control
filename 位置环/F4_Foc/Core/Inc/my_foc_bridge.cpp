#include "my_foc_bridge.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim8;

#define PWM_PERIOD 4199
#define _2PI 6.283185307f

float readEncoderAngle() {
    uint8_t high, low;
    uint16_t raw;
    HAL_I2C_Mem_Read(&hi2c1, 0x36 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, &high, 1, 100);
    HAL_I2C_Mem_Read(&hi2c1, 0x36 << 1, 0x0D, I2C_MEMADD_SIZE_8BIT, &low, 1, 100);
    raw = (high << 8) | low;
    return ((float)raw / 4095.0f) * _2PI;
}

void setTorque(float torque) {
    float voltage = torque * 2.0f;
    float mechanical_angle = readEncoderAngle();
    float electrical_angle = mechanical_angle * 7.0f;  
    while(electrical_angle > _2PI) electrical_angle -= _2PI;
	while(electrical_angle < 0) electrical_angle += _2PI;
	
    if (voltage > 3.0f) voltage = 3.0f;
    if (voltage < -3.0f) voltage = -3.0f;

    float torque_angle = electrical_angle;
    if (torque > 0) {
        torque_angle += 1.5708f;  
    } else {
        torque_angle -= 1.5708f;  
    }
    
    float dc_a = 0.5f + 0.5f * abs_voltage * sinf(torque_angle) / 3.0f;
    float dc_b = 0.5f + 0.5f * abs_voltage * sinf(torque_angle + 2.0944f) / 3.0f;
    float dc_c = 0.5f + 0.5f * abs_voltage * sinf(torque_angle + 4.1888f) / 3.0f;
    
    if(dc_a > 1) dc_a = 1; if(dc_a < 0) dc_a = 0;
    if(dc_b > 1) dc_b = 1; if(dc_b < 0) dc_b = 0;
    if(dc_c > 1) dc_c = 1; if(dc_c < 0) dc_c = 0;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint32_t)(PWM_PERIOD * dc_a));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, (uint32_t)(PWM_PERIOD * dc_b));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, (uint32_t)(PWM_PERIOD * dc_c));
}

void initMotor() {
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);
	
    __HAL_TIM_MOE_ENABLE(&htim8);
	
    printf("Motor Init Done\r\n");
}

void my_foc_init() {
    initMotor();
}

void my_foc_loop(float target_angle) {
    float current_angle = readEncoderAngle();
    float error = target_angle - current_angle;
    while(error > _PI) error -= _2PI;
	while(error < -_PI) error += _2PI;
	
    float Kp = 10f;
    float torque = error * Kp;
    
    setTorque(torque);
    
    
    static int counter = 0;
    if (++counter > 100) {
        printf("Target: %.2f, Current: %.2f, Error: %.2f\n", target_angle, current_angle, error);
        counter = 0;
    }
}