/*
 * motion_controller.c
 *
 *  Created on: Sep 20, 2025
 *      Author: atomic
 */

#include <math.h>
#include <stdint.h>

#include "main.h"
#include "motion_controller.h"

void init_motor_pid_controller(MotorPIDController* controller) {
  controller->motor_id = 0;
  controller->seq_id = 0;
  controller->enable = false;
  controller->max_speed = 50.0f;
  controller->max_accel = 750.0f;
  controller->alpha = 0.85f;
  controller->kp = 300.f;
  controller->ki = 10.0f;
  controller->kd = 1.0;
  controller->dt = 0.0002f;
  controller->steps_per_unit = 1280;

  controller->target_position = 0.f;
  controller->errors[0] = 0.f;
  controller->errors[1] = 0.f;
  controller->errors[2] = 0.f;
  controller->error_index = 0;
  controller->u_k_1 = 0.f; 
  controller->timer_clock = 84000000;
  controller->max_arr = 0xFFFF;
  controller->pwm_channel = TIM_CHANNEL_2;
  controller->direction_flag = 1.0;
  controller->enable_hard_limit = true;
}

void set_motor_target_position(MotorPIDController* controller, float target_position) {
  if (!controller->enable) {
    return;
  }
  if (fabsf(target_position - controller->target_position) > 1e-8) {
    float current_position = get_motor_position(controller);
    float error = target_position - current_position;
    controller->errors[0] = error;
    controller->errors[1] = error;
    controller->errors[2] = error;
    controller->error_index = 0;
    controller->target_position = target_position;
  }
}

float get_motor_speed(MotorPIDController* controller) {
  if (!controller->enable) {
    return 0.f;
  }
  float motor_position = get_motor_position(controller);
  float error = controller->target_position - motor_position;
  if (fabsf(error) < 1e-4) {
    error = 0.f;
  }
  controller->errors[controller->error_index] = error;
  float e_k = controller->errors[controller->error_index];
  float e_k_1 = controller->errors[(controller->error_index + 2) % 3];
  float e_k_2 = controller->errors[(controller->error_index + 1) % 3];
  controller->error_index = (controller->error_index + 1) % 3;
  float p_v = e_k - e_k_1;
  float i_v = e_k;
  float d_v = e_k - 2 * e_k_1 + e_k_2;
  float delta_u = controller->kp * p_v + controller->ki * i_v + controller->kd * d_v;
  if (fabsf(delta_u) < 1e-4) {
    delta_u = 0.f;
  }
  float u_k = controller->u_k_1 + delta_u;
  u_k = fminf(controller->max_speed, fmaxf(-controller->max_speed, u_k));
  float accel = (u_k - controller->u_k_1) / controller->dt;
  accel = fminf(controller->max_accel, fmaxf(-controller->max_accel, accel));
  u_k = controller->u_k_1 + accel * controller->dt;
  u_k = low_pass_filter(u_k, controller->u_k_1, controller->alpha);
  controller->u_k_1 = u_k;
  return u_k;
}

float planning_stop(MotorPIDController* controller) {
  if (!controller->enable) {
    return 0.f;
  }
  if (fabsf(controller->u_k_1) < 1e-8) {
    return 0.f;
  }
  float accel_sign = controller->u_k_1 > 1e-8 ? -1 : 1;
  float delta_u = controller->max_accel * controller->dt * accel_sign;
  float u_k = controller->u_k_1 + delta_u;
  if (u_k * accel_sign > 1e-8) {
    u_k = 0.f;
  }
  controller->u_k_1 = u_k;
  return u_k;
}

float get_motor_position(MotorPIDController* controller) {
  if (!controller->enable) {
    return 0.f;
  }
  return get_encoder_count(&controller->encoder) * 1.0 / controller->steps_per_unit;
}

void update_pwm_freq(MotorPIDController* controller) {
  if (!controller->enable) {
    return;
  }
  float speed = 0.f;
  if (controller->enable_hard_limit && 
    controller->home_sw_max_port != NULL && 
    controller->home_sw_min_port != NULL) {
    float error = controller->target_position - get_motor_position(controller);
  	GPIO_PinState sw_p_state = HAL_GPIO_ReadPin(controller->home_sw_max_port, controller->home_sw_max_pin);
  	GPIO_PinState sw_n_state = HAL_GPIO_ReadPin(controller->home_sw_min_port, controller->home_sw_min_pin);
  	if (((error > 1e-8) && (sw_p_state == GPIO_PIN_RESET)) ||
  	    ((error < -1e-8) && (sw_n_state == GPIO_PIN_RESET))) {
  	  speed = planning_stop(controller);
  	} else {
  	  speed = get_motor_speed(controller);
  	}
  } else {
  	speed = get_motor_speed(controller);
  }

  int8_t direction = speed > 1e-8 ? 1 : -1;
  set_encoder_direction(&controller->encoder, direction);
  HAL_GPIO_WritePin(controller->direction_port, controller->direction_pin,
    direction * controller->direction_flag > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

  uint32_t pwm_freq = (uint32_t)(fabsf(speed) * controller->steps_per_unit);
  if (pwm_freq < 1) {
  	__HAL_TIM_SET_COMPARE(controller->timer, controller->pwm_channel, 0);
    return;
  }

  uint32_t arr_value = controller->timer_clock / pwm_freq;
  if (arr_value < 2) {
    arr_value = 2;
  }
  if (arr_value > controller->max_arr) {
    arr_value = controller->max_arr;
  }
  __HAL_TIM_SET_AUTORELOAD(controller->timer, arr_value - 1);
  __HAL_TIM_SET_COMPARE(controller->timer, controller->pwm_channel, arr_value / 2);
}

float low_pass_filter(float new_value, float old_value, float alpha) {
  return alpha * new_value + (1 - alpha) * old_value;
}

void get_psc_arr(uint32_t pwm_freq, uint32_t timer_clock, uint32_t max_arr, uint32_t* arr_val, uint32_t* prescaler) {
  uint32_t prescaler_tmp = 1;
  while (1) {
    uint32_t arr_tmp = timer_clock / ((prescaler_tmp + 1) * pwm_freq);
    if (arr_tmp < max_arr) {
      *arr_val = arr_tmp - 1;
      *prescaler = prescaler_tmp - 1;
      return;
    }
    prescaler_tmp *= 2;
  }
}
