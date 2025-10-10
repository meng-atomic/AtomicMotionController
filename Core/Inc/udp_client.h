/*
 * udp_client.h
 *
 *  Created on: Sep 21, 2025
 *      Author: atomic
 */

#ifndef INC_UDP_CLIENT_H_
#define INC_UDP_CLIENT_H_

#include "lwip/udp.h"
#include "lwip/netif.h"

typedef struct {
	ip_addr_t server_addr;
	int server_port;
	struct udp_pcb *upcb;
} UDPClient;

void udp_client_init(UDPClient* client, char* server_ip, int server_port);
void udp_client_send(UDPClient* client, const void* payload, uint16_t length);

#endif /* INC_UDP_CLIENT_H_ */
