/*
 * motor_encoder.h
 *
 *  Created on: Sep 23, 2025
 *      Author: atomic
 */

#ifndef INC_MOTOR_ENCODER_H_
#define INC_MOTOR_ENCODER_H_

#include <stdint.h>

#include "stm32f4xx_hal.h"

typedef struct _MotorEncoder {
  int32_t count_cache;
  int32_t overflow;
  int8_t direction;
  TIM_HandleTypeDef* timer;
  uint32_t last_count;
  int32_t counter;
} MotorEncoder;

void init_motor_encoder(MotorEncoder* encoder, TIM_HandleTypeDef* timer);
int32_t get_encoder_count(MotorEncoder* encoder);
void set_encoder_direction(MotorEncoder* encoder, int8_t direction);
void cache_encoder_count(MotorEncoder* encoder);
void on_timer_elapse(MotorEncoder* encoder);

#endif /* INC_MOTOR_ENCODER_H_ */
