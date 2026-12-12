#include "udp_conn.h"

#include "lwip/err.h"
#include "protocol.h"
#include "lwip/pbuf.h"
#include "RingBuff.h"
#include <string.h>
#include <stdbool.h>

// 声明一个UDP控制块指针
struct udp_pcb *udp_pcb;
bool udp_rx_flag = false;

/* 当前应答目标：仅由 IAP 帧（首字节 0x5A）更新。单播应答发往这里；
 * 广播应答沿用此端口。首次记录前 valid=false，单播直接丢弃。 */
static ip_addr_t reply_addr;
static uint16_t reply_port = UDP_DEFAULT_PORT;
static bool reply_valid    = false;

/**
 * @brief UDP接收回调函数
 * @param arg 用户自定义参数（在udp_recv时传入）
 * @param pcb 当前的UDP控制块
 * @param p 接收到的数据包指针，注意用完必须释放
 * @param addr 发送方的IP地址
 * @param port 发送方的端口号
 */
static void udp_receive_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port)
{
    if (p != NULL) {
        uint16_t recv_len = p->tot_len;
        static uint8_t rx_buf[FRAME_MAX_LEN * 4];
        uint8_t first = 0;

        /* 10011 端口与 LDI 发现报文共用：只受理 IAP 帧（首字节 0x5A），
         * 其余数据报直接丢弃，不入环形缓冲。 */
        if (pbuf_copy_partial(p, &first, 1, 0) != 1 || first != 0x5A) {
            pbuf_free(p);
            return;
        }

        /* 记录本帧源端为当前应答目标：每一帧的应答都发回它自己的源地址/端口，
         * 不会被后到的其它报文（LDI 发现、站点轮询）劫持。 */
        ip_addr_copy(reply_addr, *addr);
        reply_port  = port;
        reply_valid = true;

        /* Whole-datagram copy: PBUF_POOL defaults to ~590B, but the max IAP frame is
         * 1044B, so big frames arrive as a pbuf chain. Copying only p->len (first
         * segment) truncates them -> CRC check fails -> frame silently dropped.
         * Must use p->tot_len with pbuf_copy_partial. */
        if (recv_len > 0 && recv_len <= sizeof(rx_buf) &&
            BSP_RB_GetFreeSpace(&ringbuf) >= recv_len) {
            pbuf_copy_partial(p, rx_buf, recv_len, 0);
            BSP_RB_PutByte_Bulk(&ringbuf, rx_buf, recv_len);
            udp_rx_flag = true;
            /* 在回调内立即解析：应答目标只在本次回调期间对应这一帧的源端。
             * 主循环里的 handle_protocol() 保留，作为兜底。 */
            handle_protocol();
        }

        // Free pbuf, otherwise memory leaks
        pbuf_free(p);
    }
}


/**
 * @brief 初始化UDP连接
 */
void udp_conn_init(void)
{
    err_t err;

    // 创建一个新的UDP PCB
    udp_pcb = udp_new();
    if (udp_pcb == NULL) { // 创建失败
        return;
    }

    // 绑定到本地端口
    err = udp_bind(udp_pcb, IP_ADDR_ANY, UDP_DEFAULT_PORT);
    if (err != ERR_OK) { // 绑定失败
        udp_remove(udp_pcb);
        return;
    }

    // 开启广播支持
    ip_set_option(udp_pcb, SOF_BROADCAST);

    // 设置接收回调函数
    udp_recv(udp_pcb, udp_receive_callback, NULL);
}

/**
 * @brief udp发送数据
 *
 * @param pcb udp协议控制块
 * @param mode 广播或单播
 * @param data 待发送的数据
 * @param len 发送数据的长度
 */
void udp_send_data(struct udp_pcb *pcb, udp_sendmode_t mode, uint8_t *data, uint16_t len)
{
    // 分配pbuf，PBUF_TRANSPORT 表示预留传输层(UDP)头部空间，LwIP会自动处理
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
    if (p == NULL) { // 内存分配失败
        return;
    }

    // 将数据装在到pbuf中
    memcpy(p->payload, data, len);

    // 发送数据
    if (mode == unicast) { // 单播发送：发往当前应答目标；从未记录过则丢弃
        if (reply_valid)
            udp_sendto(pcb, p, &reply_addr, reply_port);

    } else if (mode == boardcast) { // 广播发送：端口沿用当前应答目标端口
        udp_sendto(pcb, p, IP_ADDR_BROADCAST, reply_port);
    }

    // 释放发送用的pbuf
    pbuf_free(p);
}
