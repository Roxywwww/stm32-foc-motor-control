#include "my_foc_bridge.h"
#include "main.h"
#include <math.h>
#include <stdint.h>

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim8;

#define PWM_PERIOD         4199.0f
#define _2PI               6.283185307f
#define _PI                3.141592653f
#define POLE_PAIRS          7
#define VOLT_LIMIT          6.0f
#define ALIGN_VOLTAGE       3.0f
#define ALIGN_ANGLE         1.5708f
#define ALIGN_TIME_MS       1500U

#define VELOCITY_KP         0.03f
#define VELOCITY_KI         0.04f
#define POSITION_VELOCITY_KP       0.05f
#define POSITION_VELOCITY_KI       0.05f
#define VELOCITY_LPF_TAU    0.010f
#define INTEGRAL_LIMIT      2.2f
#define TORQUE_LIMIT        3.0f
#define POSITION_INTEGRAL_LIMIT    0.8f
#define POSITION_TORQUE_LIMIT      1.5f
#define FRICTION_FEEDFORWARD       0.28f
#define FRICTION_TARGET_MAX       10.0f
#define FRICTION_FADE_SPEED        8.0f
#define POSITION_KP                4.0f
#define POSITION_SPEED_LIMIT       6.0f
#define POSITION_SPEED_SLEW       20.0f
#define POSITION_TOLERANCE         0.02f

static float last_angle = 0.0f;
static float last_raw_angle = 0.0f;
static float current_angle = 0.0f;
static float velocity_filtered = 0.0f;
static float integral = 0.0f;
static float zero_elec_offset = 0.0f;
static float pwm_percent = 0.0f;
static float torque_command = 0.0f;
static float velocity_target_command = 0.0f;
static float position_error = 0.0f;
static float last_position_error = 0.0f;
static int32_t turn_count = 0;
static uint32_t alignment_started_at = 0U;
static uint8_t encoder_initialized = 0U;
static uint8_t sensor_ok = 0U;
static uint8_t pwm_started = 0U;
static uint8_t alignment_active = 0U;
static uint32_t last_sample_cycle = 0U;

static void reset_control_timing(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_sample_cycle = DWT->CYCCNT;
}

static float get_control_period(void)
{
    uint32_t current_cycle = DWT->CYCCNT;
    uint32_t elapsed_cycles = current_cycle - last_sample_cycle;
    float period;

    last_sample_cycle = current_cycle;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U ||
        SystemCoreClock == 0U || elapsed_cycles == 0U) {
        return (float)LOOP_PERIOD_MS / 1000.0f;
    }

    period = (float)elapsed_cycles / (float)SystemCoreClock;
    if (period < 0.0002f || period > 0.0200f) {
        period = (float)LOOP_PERIOD_MS / 1000.0f;
    }
    return period;
}

static float get_friction_feedforward(float target_velocity,
                                      float measured_velocity)
{
    float target_magnitude = fabsf(target_velocity);
    float speed_magnitude = fabsf(measured_velocity);
    float compensation;

    if (target_magnitude < 0.05f || target_magnitude > FRICTION_TARGET_MAX ||
        speed_magnitude >= FRICTION_FADE_SPEED) {
        return 0.0f;
    }

    compensation = FRICTION_FEEDFORWARD
                 * (1.0f - speed_magnitude / FRICTION_FADE_SPEED);
    return (target_velocity > 0.0f) ? compensation : -compensation;
}

static void set_compare_raw(uint32_t channel_1,
                            uint32_t channel_2,
                            uint32_t channel_3)
{
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, channel_1);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, channel_2);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, channel_3);
}

static void set_pwm_duty(float dc_a, float dc_b, float dc_c)
{
    float max_duty;

    dc_a = (dc_a > 1.0f) ? 1.0f : ((dc_a < 0.0f) ? 0.0f : dc_a);
    dc_b = (dc_b > 1.0f) ? 1.0f : ((dc_b < 0.0f) ? 0.0f : dc_b);
    dc_c = (dc_c > 1.0f) ? 1.0f : ((dc_c < 0.0f) ? 0.0f : dc_c);

    set_compare_raw((uint32_t)(PWM_PERIOD * dc_a),
                    (uint32_t)(PWM_PERIOD * dc_b),
                    (uint32_t)(PWM_PERIOD * dc_c));

    max_duty = dc_a;
    if (dc_b > max_duty) {
        max_duty = dc_b;
    }
    if (dc_c > max_duty) {
        max_duty = dc_c;
    }
    pwm_percent = max_duty * 100.0f;
}

static int read_encoder_sample(float *angle)
{
    uint8_t data[2];
    uint16_t raw;
    float raw_angle;
    float delta;

    if (HAL_I2C_Mem_Read(&hi2c1, 0x36U << 1, 0x0CU,
                         I2C_MEMADD_SIZE_8BIT, data, 2U, 10U) != HAL_OK) {
        sensor_ok = 0U;
        return 0;
    }

    raw = (uint16_t)(((uint16_t)data[0] << 8) | data[1]) & 0x0FFFU;
    raw_angle = (float)raw / 4095.0f * _2PI;

    if (encoder_initialized == 0U) {
        encoder_initialized = 1U;
        turn_count = 0;
        last_raw_angle = raw_angle;
    } else {
        delta = raw_angle - last_raw_angle;
        if (delta > _PI) {
            turn_count--;
        } else if (delta < -_PI) {
            turn_count++;
        }
        last_raw_angle = raw_angle;
    }

    current_angle = (float)turn_count * _2PI + last_raw_angle;
    *angle = current_angle;
    sensor_ok = 1U;
    return 1;
}

static int start_pwm_outputs(void)
{
    set_compare_raw(0U, 0U, 0U);
    __HAL_TIM_MOE_DISABLE(&htim8);

    if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3) != HAL_OK) {
        foc_stop();
        return 0;
    }

    pwm_started = 1U;
    return 1;
}

int foc_prepare(void)
{
    float angle;

    foc_stop();
    encoder_initialized = 0U;
    sensor_ok = 0U;
    turn_count = 0;
    last_raw_angle = 0.0f;
    current_angle = 0.0f;
    last_angle = 0.0f;
    velocity_filtered = 0.0f;
    integral = 0.0f;

    if (!read_encoder_sample(&angle)) {
        return 0;
    }

    last_angle = angle;
    reset_control_timing();
    return 1;
}

int foc_start_alignment(void)
{
    float dc_a;
    float dc_b;
    float dc_c;

    if (sensor_ok == 0U || !start_pwm_outputs()) {
        return 0;
    }

    dc_a = 0.5f + 0.5f * ALIGN_VOLTAGE * sinf(ALIGN_ANGLE) / VOLT_LIMIT;
    dc_b = 0.5f + 0.5f * ALIGN_VOLTAGE * sinf(ALIGN_ANGLE + 2.0944f) / VOLT_LIMIT;
    dc_c = 0.5f + 0.5f * ALIGN_VOLTAGE * sinf(ALIGN_ANGLE + 4.1888f) / VOLT_LIMIT;
    set_pwm_duty(dc_a, dc_b, dc_c);

    alignment_started_at = HAL_GetTick();
    alignment_active = 1U;
    __HAL_TIM_MOE_ENABLE(&htim8);
    return 1;
}

int foc_poll_alignment(void)
{
    float mech_zero;

    if (alignment_active == 0U) {
        return -1;
    }

    if ((HAL_GetTick() - alignment_started_at) < ALIGN_TIME_MS) {
        return 0;
    }

    if (!read_encoder_sample(&mech_zero)) {
        foc_stop();
        return -1;
    }

    zero_elec_offset = fmodf(mech_zero * (float)POLE_PAIRS - ALIGN_ANGLE, _2PI);
    if (zero_elec_offset < 0.0f) {
        zero_elec_offset += _2PI;
    }

    set_compare_raw(0U, 0U, 0U);
    pwm_percent = 0.0f;
    alignment_active = 0U;
    last_angle = mech_zero;
    velocity_filtered = 0.0f;
    integral = 0.0f;
    reset_control_timing();
    return 1;
}

void foc_stop(void)
{
    __HAL_TIM_MOE_DISABLE(&htim8);
    set_compare_raw(0U, 0U, 0U);

    if (pwm_started != 0U) {
        (void)HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
        (void)HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_1);
        (void)HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_2);
        (void)HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_2);
        (void)HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_3);
        (void)HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_3);
    }

    pwm_started = 0U;
    alignment_active = 0U;
    pwm_percent = 0.0f;
    torque_command = 0.0f;
    velocity_target_command = 0.0f;
    position_error = 0.0f;
    last_position_error = 0.0f;
    integral = 0.0f;
    velocity_filtered = 0.0f;
}

static void set_torque(float torque, float mech_angle)
{
    float voltage = torque * 2.0f;
    float elec_angle;
    float torque_angle;
    float dc_a;
    float dc_b;
    float dc_c;

    mech_angle = fmodf(mech_angle, _2PI);
    if (mech_angle < 0.0f) {
        mech_angle += _2PI;
    }

    elec_angle = mech_angle * (float)POLE_PAIRS - zero_elec_offset;
    torque_angle = fmodf(elec_angle + ALIGN_ANGLE, _2PI);
    if (torque_angle < 0.0f) {
        torque_angle += _2PI;
    }

    if (voltage > VOLT_LIMIT) {
        voltage = VOLT_LIMIT;
    }
    if (voltage < -VOLT_LIMIT) {
        voltage = -VOLT_LIMIT;
    }

    dc_a = 0.5f + 0.5f * voltage * sinf(torque_angle) / VOLT_LIMIT;
    dc_b = 0.5f + 0.5f * voltage * sinf(torque_angle + 2.0944f) / VOLT_LIMIT;
    dc_c = 0.5f + 0.5f * voltage * sinf(torque_angle + 4.1888f) / VOLT_LIMIT;
    set_pwm_duty(dc_a, dc_b, dc_c);
}

static float run_velocity_control(float target_velocity, float angle,
                                  float velocity_kp, float velocity_ki,
                                  float integral_limit, float torque_limit,
                                  float target_slew_rate)
{
    float delta_angle;
    float control_period;
    float filter_alpha;
    float velocity_raw;
    float error;
    float p_term;
    float friction_feedforward;
    float integral_candidate;
    float unsaturated_torque;
    float torque;
    float target_delta;
    float target_delta_limit;

    delta_angle = angle - last_angle;
    control_period = get_control_period();

    if (target_slew_rate > 0.0f) {
        target_delta = target_velocity - velocity_target_command;
        target_delta_limit = target_slew_rate * control_period;
        if (target_delta > target_delta_limit) {
            target_velocity = velocity_target_command + target_delta_limit;
        } else if (target_delta < -target_delta_limit) {
            target_velocity = velocity_target_command - target_delta_limit;
        }
    }
    velocity_target_command = target_velocity;

    velocity_raw = delta_angle / control_period;
    filter_alpha = control_period / (VELOCITY_LPF_TAU + control_period);
    velocity_filtered = filter_alpha * velocity_raw
                      + (1.0f - filter_alpha) * velocity_filtered;
    last_angle = angle;

    error = target_velocity - velocity_filtered;
    p_term = velocity_kp * error;
    friction_feedforward = get_friction_feedforward(target_velocity,
                                                    velocity_filtered);

    integral_candidate = integral + velocity_ki * error * control_period;
    if (integral_candidate > integral_limit) {
        integral_candidate = integral_limit;
    }
    if (integral_candidate < -integral_limit) {
        integral_candidate = -integral_limit;
    }

    unsaturated_torque = p_term + integral_candidate + friction_feedforward;
    if ((unsaturated_torque < torque_limit && unsaturated_torque > -torque_limit) ||
        (unsaturated_torque >= torque_limit && error < 0.0f) ||
        (unsaturated_torque <= -torque_limit && error > 0.0f)) {
        integral = integral_candidate;
    }

    torque = p_term + integral + friction_feedforward;
    if (torque > torque_limit) {
        torque = torque_limit;
    }
    if (torque < -torque_limit) {
        torque = -torque_limit;
    }

    torque_command = torque;
    set_torque(torque, angle);
    return torque;
}

float velocityLoop(float target_velocity)
{
    float angle;

    if (!read_encoder_sample(&angle)) {
        foc_stop();
        return 0.0f;
    }

    position_error = 0.0f;
    return run_velocity_control(target_velocity, angle,
                                VELOCITY_KP, VELOCITY_KI,
                                INTEGRAL_LIMIT, TORQUE_LIMIT, 0.0f);
}

float positionLoop(float target_angle)
{
    float angle;
    float position;
    float normalized_target;
    float target_velocity;

    if (!read_encoder_sample(&angle)) {
        foc_stop();
        return 0.0f;
    }

    position = fmodf(angle, _2PI);
    if (position < 0.0f) {
        position += _2PI;
    }

    normalized_target = fmodf(target_angle, _2PI);
    if (normalized_target < 0.0f) {
        normalized_target += _2PI;
    }

    position_error = normalized_target - position;
    if (position_error > _PI) {
        position_error -= _2PI;
    } else if (position_error < -_PI) {
        position_error += _2PI;
    }

    if ((position_error > POSITION_TOLERANCE &&
         last_position_error < -POSITION_TOLERANCE) ||
        (position_error < -POSITION_TOLERANCE &&
         last_position_error > POSITION_TOLERANCE)) {
        integral = 0.0f;
    }
    last_position_error = position_error;

    if (fabsf(position_error) <= POSITION_TOLERANCE) {
        target_velocity = 0.0f;
    } else {
        target_velocity = POSITION_KP * position_error;
        if (target_velocity > POSITION_SPEED_LIMIT) {
            target_velocity = POSITION_SPEED_LIMIT;
        } else if (target_velocity < -POSITION_SPEED_LIMIT) {
            target_velocity = -POSITION_SPEED_LIMIT;
        }
    }

    return run_velocity_control(target_velocity, angle,
                                POSITION_VELOCITY_KP,
                                POSITION_VELOCITY_KI,
                                POSITION_INTEGRAL_LIMIT,
                                POSITION_TORQUE_LIMIT,
                                POSITION_SPEED_SLEW);
}

float foc_get_angle(void)
{
    return current_angle;
}

float foc_get_position(void)
{
    float position = fmodf(current_angle, _2PI);

    if (position < 0.0f) {
        position += _2PI;
    }
    return position;
}

float foc_get_position_error(void)
{
    return position_error;
}

float foc_get_velocity_target(void)
{
    return velocity_target_command;
}

float foc_get_velocity(void)
{
    return velocity_filtered;
}

float foc_get_torque(void)
{
    return torque_command;
}

float foc_get_pwm_percent(void)
{
    return pwm_percent;
}

int foc_sensor_ok(void)
{
    return sensor_ok != 0U;
}
