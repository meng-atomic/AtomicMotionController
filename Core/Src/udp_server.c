/*
 * udp_server.c
 *
 *  Created on: Sep 14, 2025
 *      Author: atomic
 */

#include <string.h>

#include "udp_server.h"
#include "motion_controller.h"
#include "stm32_protocol.h"

void udp_server_init(struct udp_pcb **upcb, const ip_addr_t *addr, u16_t port) {
  err_t err;
  *upcb = udp_new();
  if (*upcb == NULL) return;

  err = udp_bind(*upcb, addr, port);
  if (err != ERR_OK) return;
  printf("UDP Server started on port %d\n", port);
}

void register_udp_receive_callback(void *arg, struct udp_pcb *pcb) {
  udp_recv(pcb, udp_receive_callback, arg);
}

void udp_receive_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p,
  const ip_addr_t *addr, u16_t port) {
  if (p == NULL) {
	  printf("error, p is null\n");
	  return;
  }
  MotorPIDController* mc = (MotorPIDController*)arg;
  STM32Request* request = (STM32Request*)p->payload;
  float target_position = request->motor_pos_cmd[0];
  mc->seq_id = request->seq_id;
  set_motor_target_position(mc, target_position);

  // struct pbuf *tx_buf = pbuf_alloc(PBUF_TRANSPORT, sizeof(STM32Response), PBUF_POOL);
  // STM32Response* response = (STM32Response*)tx_buf->payload;
  // response->seq_id = request->seq_id;
  // udp_sendto(pcb, tx_buf, addr, port);
  // pbuf_free(tx_buf);
  pbuf_free(p);
}
