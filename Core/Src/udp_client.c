/*
 * udp_client.c
 *
 *  Created on: Sep 21, 2025
 *      Author: atomic
 */

#include "udp_client.h"

void udp_client_init(UDPClient* client, char* server_ip, int server_port) {
  // 创建新的UDP控制块
  client->upcb = udp_new();
  client->server_port = server_port;
  if (client->upcb == NULL) {
    printf("Failed to create UDP PCB!\n");
    return;
  }
  
  // 解析服务器IP地址字符串为ip_addr_t类型
  if (ipaddr_aton(server_ip, &client->server_addr) == 0) {
    printf("Invalid server IP address!\n");
    udp_remove(client->upcb);
    return;
  }
  printf("UDP Client initialized. Server: %s\n", server_ip);
}

void udp_client_send(UDPClient* client, const void* payload, uint16_t length) {
  err_t err = ERR_OK;
  struct pbuf *p_tx;
  
  p_tx = pbuf_alloc(PBUF_TRANSPORT, 0, PBUF_REF);
  if (p_tx == NULL) {
    printf("Failed to allocate pbuf for send!\n");
    return;
  }
  p_tx->payload = (void*)payload;    // 直接指向现有数据
  p_tx->len = p_tx->tot_len = length;
  
  // 发送数据到指定的服务器IP和端口
  err = udp_sendto(client->upcb, p_tx, &client->server_addr, client->server_port);
  
  pbuf_free(p_tx);
  
  if (err != ERR_OK) {
    printf("Failed to send UDP packet! Error: %d\n", err);
  }
}
