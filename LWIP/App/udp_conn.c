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

/* 最近一帧 IAP 帧（首字节 0x5A）的源端。普通应答按它单播回复，
 * 不会被并存的 LDI 发现报文（非 0x5A）或其它源端改写。 */
static ip_addr_t s_last_addr;
static uint16_t s_last_port = UDP_DEFAULT_PORT;
static bool s_last_valid    = false;

/* 当前升级会话对端：首个有效 0x05 时锁定，完成后解锁。
 * 锁定期内其它源端的 0x5A 帧由软件过滤丢弃（0x04 例外，允许重新开启会话）。 */
static ip_addr_t s_session_addr;
static uint16_t s_session_port = UDP_DEFAULT_PORT;
static bool s_session_valid    = false;

/**
 * @brief UDP接收回调函数
 * @param arg 用户自定义参数（udp_recv时传入）
 * @param pcb 当前UDP控制块
 * @param p 接收到的数据包指针（注意生命周期）
 * @param addr 发送方IP地址
 * @param port 发送方端口号
 */
static void udp_receive_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port)
{
    (void)arg;
    (void)pcb;

    if (p != NULL) {
        uint16_t recv_len = p->tot_len;
        static uint8_t rx_buf[FRAME_MAX_LEN * 4];
        uint8_t hdr[12] = {0};
        uint16_t hdr_len = (uint16_t)sizeof(hdr);

        /* 只让 0x5A IAP 帧参与源端记录与会话过滤；其余数据（LDI 发现等）
         * 仍入环形缓冲，由协议层按伪帧跳过。 */
        if (p->tot_len >= hdr_len &&
            pbuf_copy_partial(p, hdr, hdr_len, 0) == hdr_len &&
            hdr[0] == 0x5A) {
            uint8_t cmd = hdr[8];

            /* 非当前会话对端的 IAP 帧：软件过滤。0x04 例外，允许换端重开会话。 */
            if (s_session_valid && cmd != 0x04 &&
                (!ip_addr_cmp(addr, &s_session_addr) || port != s_session_port)) {
                pbuf_free(p);
                return;
            }

            /* 记录本帧源端：应答发回这一帧的源 IP/端口，不做连接级源锁定。 */
            ip_addr_copy(s_last_addr, *addr);
            s_last_port  = port;
            s_last_valid = true;
        }

        /* 整包拷贝：PBUF_POOL 默认约 590B，升级帧 1044B 会跨 pbuf 链，
         * 只拷首段会截断导致 CRC 失败、整帧静默丢弃。 */
        if (recv_len > 0 && recv_len <= (uint16_t)sizeof(rx_buf) &&
            BSP_RB_GetFreeSpace(&ringbuf) >= recv_len) {
            pbuf_copy_partial(p, rx_buf, recv_len, 0);
            BSP_RB_PutByte_Bulk(&ringbuf, rx_buf, recv_len);
            udp_rx_flag = true;
        }

        /* 释放 pbuf，否则内存泄漏 */
        pbuf_free(p);
    }
}

/**
 * @brief 初始化UDP连接
 */
void udp_conn_init(void)
{
    err_t err;

    /* 创建一个新的UDP PCB */
    udp_pcb = udp_new();
    if (udp_pcb == NULL) {
        return;
    }

    /* 绑定到本地端口 */
    err = udp_bind(udp_pcb, IP_ADDR_ANY, UDP_DEFAULT_PORT);
    if (err != ERR_OK) {
        udp_remove(udp_pcb);
        return;
    }

    /* 允许广播 */
    ip_set_option(udp_pcb, SOF_BROADCAST);

    /* 注册接收回调 */
    udp_recv(udp_pcb, udp_receive_callback, NULL);
}

/**
 * @brief 锁定/解锁升级会话对端
 *
 * 首个有效 0x05 到达时用最近一帧 IAP 的源端锁定；升级完成或新 0x04 开启
 * 新会话时解锁。锁定期内其它源端的 0x5A 帧在接收回调里被软件过滤。
 */
void udp_session_lock_last_source(void)
{
    if (!s_last_valid)
        return;
    ip_addr_copy(s_session_addr, s_last_addr);
    s_session_port  = s_last_port;
    s_session_valid = true;
}

void udp_session_unlock(void)
{
    s_session_valid = false;
}

/**
 * @brief udp发送数据
 *
 * @param pcb udp协议控制块
 * @param mode 广播或单播
 * @param data 待发送的数据
 * @param len 数据长度
 */
void udp_send_data(struct udp_pcb *pcb, udp_sendmode_t mode, uint8_t *data, uint16_t len)
{
    /* 申请pbuf：PBUF_TRANSPORT 预留传输层(UDP)头空间，LwIP会自动填充 */
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
    if (p == NULL) { // 内存申请失败
        return;
    }

    /* 数据封装在pbuf中 */
    memcpy(p->payload, data, len);

    /* 发送数据 */
    if (mode == unicast) { // 单播：按最近一帧 IAP 的源端回复
        if (s_last_valid)
            udp_sendto(pcb, p, &s_last_addr, s_last_port);

    } else if (mode == boardcast) { // 广播：端口沿用最近一帧 IAP 的源端口
        udp_sendto(pcb, p, IP_ADDR_BROADCAST, s_last_port);
    }

    /* 释放发送用的pbuf */
    pbuf_free(p);
}
