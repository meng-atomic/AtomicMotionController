/*
 * motion_controller.h
 *
 *  Created on: Sep 20, 2025
 *      Author: atomic
 */

#ifndef INC_MOTION_CONTROLLER_H_
#define INC_MOTION_CONTROLLER_H_

#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <time.h>
#include <stdatomic.h>

#include "stm32f4xx_hal.h"

#include "comm_def.h"
#include "motor_encoder.h"

typedef struct _MotorPIDController {
  uint32_t motor_id;
  uint32_t seq_id;
  bool enable;
  float max_speed;
  float max_accel;
  float alpha;
  float kp;
  float ki;
  float kd;
  float dt;
  uint64_t steps_per_unit;

  float target_position;
  float errors[3];
  int error_index;
  float u_k_1; 
  MotorEncoder encoder;
  TIM_HandleTypeDef* timer;
  uint32_t pwm_channel;
  uint32_t timer_clock;
  uint32_t max_arr;
  GPIO_TypeDef* home_sw_min_port;
  uint16_t home_sw_min_pin;
  GPIO_TypeDef* home_sw_max_port;
  uint16_t home_sw_max_pin;
  GPIO_TypeDef* direction_port;
  uint16_t direction_pin;
  float direction_flag;
  bool enable_hard_limit;
} MotorPIDController;

void init_motor_pid_controller(MotorPIDController* controller);
void set_motor_target_position(MotorPIDController* controller, float target_position);
float get_motor_speed(MotorPIDController* controller);
float planning_stop(MotorPIDController* controller);
float get_motor_position(MotorPIDController* controller);
void update_pwm_freq(MotorPIDController* controller);
float low_pass_filter(float new_value, float old_value, float alpha);
void get_psc_arr(uint32_t pwm_freq, uint32_t timer_clock, uint32_t max_arr, uint32_t* arr_val, uint32_t* prescaler);

#endif /* INC_MOTION_CONTROLLER_H_ */
