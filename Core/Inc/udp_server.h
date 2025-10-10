/*
 * udp_server.h
 *
 *  Created on: Sep 14, 2025
 *      Author: atomic
 */

#ifndef INC_UDP_SERVER_H_
#define INC_UDP_SERVER_H_

#include "lwip/udp.h"
#include "lwip/ip_addr.h"
#include "lwip.h"

void udp_server_init(struct udp_pcb **upcb, const ip_addr_t *addr, u16_t port);
void register_udp_receive_callback(void *arg, struct udp_pcb *pcb);
void udp_receive_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p,
  const ip_addr_t *addr, u16_t port);

#endif /* INC_UDP_SERVER_H_ */
