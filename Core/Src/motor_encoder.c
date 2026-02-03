/*
 * motor_encoder.c
 *
 *  Created on: Sep 23, 2025
 *      Author: atomic
 */

#include "motor_encoder.h"
#include <stdio.h>

void init_motor_encoder(MotorEncoder* encoder, TIM_HandleTypeDef* timer) {
  encoder->timer = timer;
  encoder->count_cache = 0;
  encoder->overflow = 0;
  encoder->direction = 1;
  encoder->last_count = 0;
  encoder->counter = 0;
}

int32_t get_encoder_count(MotorEncoder* encoder) {
  uint32_t count = encoder->timer == NULL ? encoder->counter : __HAL_TIM_GET_COUNTER(encoder->timer);
  if (count < encoder->last_count) {
    on_timer_elapse(encoder);
    printf("Timer overflowed! last count: %ld, count: %ld, overflow: %ld\n", encoder->last_count, count, encoder->overflow);
  }
  encoder->last_count = count;
  return encoder->count_cache + (encoder->overflow << 16) + (count * encoder->direction);
}

void set_encoder_direction(MotorEncoder* encoder, int8_t direction) {
  if (direction != encoder->direction) {
    cache_encoder_count(encoder);
    encoder->direction = direction;
  }
}

void cache_encoder_count(MotorEncoder* encoder) {
  encoder->count_cache = get_encoder_count(encoder);
  encoder->counter = 0;
  if (encoder->timer != NULL) {
    HAL_TIM_Base_Stop_IT(encoder->timer);
  }
  encoder->overflow = 0;
  encoder->last_count = 0;
  if (encoder->timer != NULL) {
    __HAL_TIM_SET_COUNTER(encoder->timer, 0);
    HAL_TIM_Base_Start_IT(encoder->timer);
  }
}

void on_timer_elapse(MotorEncoder* encoder) {
  if (encoder->direction > 0) {
    ++encoder->overflow;
  } else {
    --encoder->overflow;
  }
  printf("overflow: %ld\n", encoder->overflow);
}
