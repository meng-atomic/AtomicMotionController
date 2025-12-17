/*
 * stm32_protocol.h
 *
 *  Created on: Sep 20, 2025
 *      Author: atomic
 */

#ifndef INC_STM32_PROTOCOL_H_
#define INC_STM32_PROTOCOL_H_

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <errno.h>

#include "comm_def.h"

typedef struct {
  uint32_t seq_id;
  float motor_pos_cmd[MAX_MOTOR];
  int8_t digit_out[MAX_DIGIT];
} STM32Request;

typedef struct {
  uint32_t seq_id;
  float motor_pos_cmd[MAX_MOTOR];
  float motor_pos_fb[MAX_MOTOR];
  float motor_vel_fb[MAX_MOTOR];
  int8_t digit_in[MAX_DIGIT];
} STM32Response;

typedef enum {
  STM32_DI_X_HOME_MAX = 0,
  STM32_DI_X_HOME_MIN = 1,
  STM32_DI_Y_HOME_MAX = 2,
  STM32_DI_Y_HOME_MIN = 3,
  STM32_DI_Z_HOME_MAX = 4,
  STM32_DI_Z_HOME_MIN = 5,
} STM32DI;

typedef enum {
  STM32_DO_X_HOMING = 0,
  STM32_DO_Y_HOMING = 1,
  STM32_DO_Z_HOMING = 2,
} STM32DO;

#endif /* INC_STM32_PROTOCOL_H_ */
