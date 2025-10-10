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

#endif /* INC_STM32_PROTOCOL_H_ */
