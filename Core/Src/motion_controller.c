/*
 * motion_controller.c
 *
 *  Created on: Sep 20, 2025
 *      Author: atomic
 */

#include <math.h>
#include <stdint.h>

#include "motion_controller.h"

void init_motor_pid_controller(MotorPIDController* controller) {
  controller->seq_id = 0;
  controller->max_speed = 50.0f;
  controller->max_accel = 1000.0f;
  controller->alpha = 0.5f;
  controller->kp = 80.f;
  controller->ki = 0.3f;
  controller->kd = 0.1f;
  controller->dt = 0.0001f;
  controller->steps_per_unit = 640;

  controller->target_position = 0.f;
  controller->errors[0] = 0.f;
  controller->errors[1] = 0.f;
  controller->errors[2] = 0.f;
  controller->error_index = 0;
  controller->u_k_1 = 0.f; 
  controller->timer_clock = 84000000;
  controller->max_arr = 0xFFFF;
}

void set_motor_target_position(MotorPIDController* controller, float target_position) {
  if (fabsf(target_position - controller->target_position) > 1e-8) {
    float current_position = get_motor_position(controller);
    float error = target_position - current_position;
    controller->errors[0] = error;
    controller->errors[1] = error;
    controller->errors[2] = error;
    controller->error_index = 0;
//    printf("update target position: %.6f -> %.6f\n", controller->target_position, target_position);
    controller->target_position = target_position;
  }
}

float get_motor_speed(MotorPIDController* controller) {
  float motor_position = get_motor_position(controller);
  float error = controller->target_position - motor_position;
  controller->errors[controller->error_index] = error;
  float e_k = controller->errors[controller->error_index];
  float e_k_1 = controller->errors[(controller->error_index + 2) % 3];
  float e_k_2 = controller->errors[(controller->error_index + 1) % 3];
  controller->error_index = (controller->error_index + 1) % 3;
  float p_v = e_k - e_k_1;
  float i_v = e_k;
  float d_v = e_k - 2 * e_k_1 + e_k_2;
  float delta_u = controller->kp * p_v + controller->ki * i_v + controller->kd * d_v;
  float u_k = controller->u_k_1 + delta_u;
  u_k = fminf(controller->max_speed, fmaxf(-controller->max_speed, u_k));
  float accel = (u_k - controller->u_k_1) / controller->dt;
  accel = fminf(controller->max_accel, fmaxf(-controller->max_accel, accel));
  u_k = controller->u_k_1 + accel * controller->dt;
  u_k = low_pass_filter(u_k, controller->u_k_1, controller->alpha);
  controller->u_k_1 = u_k;
  return u_k;
}

float get_motor_position(MotorPIDController* controller) {
  return get_encoder_count(&controller->encoder) * 1.0 / controller->steps_per_unit;
}

void update_pwm_freq(MotorPIDController* controller) {
  float speed = get_motor_speed(controller);
//  printf("speed: %.6f, target_position: %.6f\n", speed, controller->target_position);
  uint32_t pwm_freq = (uint32_t)(fabsf(speed) * controller->steps_per_unit);
  set_encoder_direction(&controller->encoder, speed > 0 ? 1 : -1);
  // printf("pwm_freq %d\n", pwm_freq);
  if (pwm_freq == 0) {
  	__HAL_TIM_SET_COMPARE(controller->timer, TIM_CHANNEL_2, 0);
    return;
  }
  uint32_t arr_value = controller->timer_clock / pwm_freq;
  if (arr_value < 2) {
    arr_value = 2;
  }
  if (arr_value > controller->max_arr) {
    arr_value = controller->max_arr;
  }
//  printf("arr_value %d\n", arr_value);
  __HAL_TIM_SET_AUTORELOAD(controller->timer, arr_value - 1);
  __HAL_TIM_SET_COMPARE(controller->timer, TIM_CHANNEL_2, arr_value / 2);
}

float low_pass_filter(float new_value, float old_value, float alpha) {
  return alpha * new_value + (1 - alpha) * old_value;
}