#ifndef LWIP_APP_UDP_CONN_H
#define LWIP_APP_UDP_CONN_H

#include "lwip/opt.h"
#include "lwip/api.h"
#include "lwip/udp.h"
#include <stdbool.h>

typedef enum {
    unicast,
    boardcast,
} udp_sendmode_t;

extern struct udp_pcb *udp_pcb;
extern bool udp_rx_flag;

// 侦听默认端口
#define UDP_DEFAULT_PORT (10011U)

void udp_conn_init(void);
void udp_send_data(struct udp_pcb *pcb, udp_sendmode_t mode, uint8_t *data, uint16_t len);

/* 升级会话对端过滤：首个有效 0x05 时锁定，完成后解锁。
 * 锁定期内非会话对端的 0x5A 帧由软件过滤丢弃（0x04 例外，允许换端重开会话）。 */
void udp_session_lock_last_source(void);
void udp_session_unlock(void);

#endif // !LWIP_APP_UDP_CONN_H
