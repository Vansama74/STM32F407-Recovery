/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : LWIP.c
 * Description        : This file provides initialization code for LWIP
 *                      middleWare.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "lwip.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#if defined(__CC_ARM) /* MDK ARM Compiler */
#include "lwip/sio.h"
#endif /* MDK ARM Compiler */
#include "ethernetif.h"

/* USER CODE BEGIN 0 */
#include "config_info.h"

/* Sector1 记录应用前的合法性：IP 非 0、掩码连续；非法则在下方回退出厂常量。 */
static bool net_cfg_usable(const NetConfig_t *n)
{
    if ((n->ip[0] | n->ip[1] | n->ip[2] | n->ip[3]) == 0U)
        return false;

    uint32_t m = ((uint32_t)n->mask[0] << 24) | ((uint32_t)n->mask[1] << 16) |
                 ((uint32_t)n->mask[2] << 8) | (uint32_t)n->mask[3];
    uint32_t inv = ~m;
    if ((inv & (inv + 1U)) != 0U)
        return false;

    return true;
}

/* USER CODE END 0 */
/* Private function prototypes -----------------------------------------------*/
static void ethernet_link_status_updated(struct netif *netif);
static void Ethernet_Link_Periodic_Handle(struct netif *netif);
/* ETH Variables initialization ----------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN 1 */
extern uint8_t net_process;
/* USER CODE END 1 */
uint32_t EthernetLinkTimer;

/* Variables Initialization */
struct netif gnetif;
ip4_addr_t ipaddr;
ip4_addr_t netmask;
ip4_addr_t gw;
uint8_t IP_ADDRESS[4];
uint8_t NETMASK_ADDRESS[4];
uint8_t GATEWAY_ADDRESS[4];

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */

/**
 * LwIP initialization function
 */
void MX_LWIP_Init(void)
{
    /* IP addresses initialization */
    IP_ADDRESS[0]      = 192;
    IP_ADDRESS[1]      = 168;
    IP_ADDRESS[2]      = 1;   /* 现场分支：重庆常规费显网段 */
    IP_ADDRESS[3]      = 5;
    NETMASK_ADDRESS[0] = 255;
    NETMASK_ADDRESS[1] = 255;
    NETMASK_ADDRESS[2] = 255;
    NETMASK_ADDRESS[3] = 0;
    GATEWAY_ADDRESS[0] = 192;
    GATEWAY_ADDRESS[1] = 168;
    GATEWAY_ADDRESS[2] = 1;
    GATEWAY_ADDRESS[3] = 1;

    /* USER CODE BEGIN IP_ADDRESSES */
    /* 板级网络配置（Sector1）优先：magic + CRC 校验通过且内容合法
     *（IP 非 0、掩码连续）才用 net_cfg 配置 netif，否则回退上方出厂默认常量。
     * 时序：MX_LWIP_Init 早于 main 中 config 判空/初始化代码，故在此自行直读 Sector1；
     * Is_Config_Integrity 仅用 HAL CRC，无 RTOS 依赖，可于 main 早期调用。 */
    const SysInfo_t *p_cfg = (const SysInfo_t *)ADDR_CONFIG_SECTOR;
    if (Is_Config_Integrity(p_cfg) && net_cfg_usable(&p_cfg->net_cfg)) {
        IP_ADDRESS[0]      = p_cfg->net_cfg.ip[0];
        IP_ADDRESS[1]      = p_cfg->net_cfg.ip[1];
        IP_ADDRESS[2]      = p_cfg->net_cfg.ip[2];
        IP_ADDRESS[3]      = p_cfg->net_cfg.ip[3];
        NETMASK_ADDRESS[0] = p_cfg->net_cfg.mask[0];
        NETMASK_ADDRESS[1] = p_cfg->net_cfg.mask[1];
        NETMASK_ADDRESS[2] = p_cfg->net_cfg.mask[2];
        NETMASK_ADDRESS[3] = p_cfg->net_cfg.mask[3];
        GATEWAY_ADDRESS[0] = p_cfg->net_cfg.gw[0];
        GATEWAY_ADDRESS[1] = p_cfg->net_cfg.gw[1];
        GATEWAY_ADDRESS[2] = p_cfg->net_cfg.gw[2];
        GATEWAY_ADDRESS[3] = p_cfg->net_cfg.gw[3];
    }
    /* USER CODE END IP_ADDRESSES */

    /* Initialize the LwIP stack without RTOS */
    lwip_init();

    /* IP addresses initialization without DHCP (IPv4) */
    IP4_ADDR(&ipaddr, IP_ADDRESS[0], IP_ADDRESS[1], IP_ADDRESS[2], IP_ADDRESS[3]);
    IP4_ADDR(&netmask, NETMASK_ADDRESS[0], NETMASK_ADDRESS[1], NETMASK_ADDRESS[2], NETMASK_ADDRESS[3]);
    IP4_ADDR(&gw, GATEWAY_ADDRESS[0], GATEWAY_ADDRESS[1], GATEWAY_ADDRESS[2], GATEWAY_ADDRESS[3]);

    /* add the network interface (IPv4/IPv6) without RTOS */
    netif_add(&gnetif, &ipaddr, &netmask, &gw, NULL, &ethernetif_init, &ethernet_input);

    /* Registers the default network interface */
    netif_set_default(&gnetif);

    /* We must always bring the network interface up connection or not... */
    netif_set_up(&gnetif);

    /* Set the link callback function, this function is called on change of link status*/
    netif_set_link_callback(&gnetif, ethernet_link_status_updated);

    /* USER CODE BEGIN 3 */

    /* USER CODE END 3 */
}

#ifdef USE_OBSOLETE_USER_CODE_SECTION_4
/* Kept to help code migration. (See new 4_1, 4_2... sections) */
/* Avoid to use this user section which will become obsolete. */
/* USER CODE BEGIN 4 */
/* USER CODE END 4 */
#endif

/**
 * @brief  Ethernet Link periodic check
 * @param  netif
 * @retval None
 */
static void Ethernet_Link_Periodic_Handle(struct netif *netif)
{
    /* USER CODE BEGIN 4_4_1 */
    /* USER CODE END 4_4_1 */

    /* Ethernet Link every 100ms */
    if (HAL_GetTick() - EthernetLinkTimer >= 100) {
        EthernetLinkTimer = HAL_GetTick();
        ethernet_link_check_state(netif);
    }
    /* USER CODE BEGIN 4_4 */
    /* USER CODE END 4_4 */
}

/**
 * ----------------------------------------------------------------------
 * Function given to help user to continue LwIP Initialization
 * Up to user to complete or change this function ...
 * Up to user to call this function in main.c in while (1) of main(void)
 *-----------------------------------------------------------------------
 * Read a received packet from the Ethernet buffers
 * Send it to the lwIP stack for handling
 * Handle timeouts if LWIP_TIMERS is set and without RTOS
 * Handle the llink status if LWIP_NETIF_LINK_CALLBACK is set and without RTOS
 */
void MX_LWIP_Process(void)
{
    /* USER CODE BEGIN 4_1 */
    if (!net_process)
        return;
    /* USER CODE END 4_1 */
    ethernetif_input(&gnetif);

    /* USER CODE BEGIN 4_2 */
    /* USER CODE END 4_2 */
    /* Handle timeouts */
    sys_check_timeouts();

    Ethernet_Link_Periodic_Handle(&gnetif);

    /* USER CODE BEGIN 4_3 */
    /* USER CODE END 4_3 */
}

/**
 * @brief  Notify the User about the network interface config status
 * @param  netif: the network interface
 * @retval None
 */
static void ethernet_link_status_updated(struct netif *netif)
{
    if (netif_is_up(netif)) {
        /* USER CODE BEGIN 5 */
        netif = netif;
        /* USER CODE END 5 */

    } else { /* netif is down */
        /* USER CODE BEGIN 6 */
        netif = netif;
        /* USER CODE END 6 */
    }
}

#if defined(__CC_ARM) /* MDK ARM Compiler */
/**
 * Opens a serial device for communication.
 *
 * @param devnum device number
 * @return handle to serial device if successful, NULL otherwise
 */
sio_fd_t sio_open(u8_t devnum)
{
    sio_fd_t sd;

    /* USER CODE BEGIN 7 */
    sd = 0; // dummy code
            /* USER CODE END 7 */

    return sd;
}

/**
 * Sends a single character to the serial device.
 *
 * @param c character to send
 * @param fd serial device handle
 *
 * @note This function will block until the character can be sent.
 */
void sio_send(u8_t c, sio_fd_t fd)
{
    /* USER CODE BEGIN 8 */
    /* USER CODE END 8 */
}

/**
 * Reads from the serial device.
 *
 * @param fd serial device handle
 * @param data pointer to data buffer for receiving
 * @param len maximum length (in bytes) of data to receive
 * @return number of bytes actually received - may be 0 if aborted by sio_read_abort
 *
 * @note This function will block until data can be received. The blocking
 * can be cancelled by calling sio_read_abort().
 */
u32_t sio_read(sio_fd_t fd, u8_t *data, u32_t len)
{
    u32_t recved_bytes;

    /* USER CODE BEGIN 9 */
    recved_bytes = 0; // dummy code
                      /* USER CODE END 9 */
    return recved_bytes;
}

/**
 * Tries to read from the serial device. Same as sio_read but returns
 * immediately if no data is available and never blocks.
 *
 * @param fd serial device handle
 * @param data pointer to data buffer for receiving
 * @param len maximum length (in bytes) of data to receive
 * @return number of bytes actually received
 */
u32_t sio_tryread(sio_fd_t fd, u8_t *data, u32_t len)
{
    u32_t recved_bytes;

    /* USER CODE BEGIN 10 */
    recved_bytes = 0; // dummy code
                      /* USER CODE END 10 */
    return recved_bytes;
}
#endif /* MDK ARM Compiler */
