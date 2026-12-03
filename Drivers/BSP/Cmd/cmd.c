#include "cmd.h"
#include "protocol.h"
#include "udp_conn.h"
#include "lwip.h"
#include "config_info.h"
#include "rtc.h"
#include "crc.h"
#include "iwdg.h"

#define U8_LEN(x)  ((x) * sizeof(uint32_t))
#define U32_LEN(y) ((y) / sizeof(uint32_t))

static void cmd_Test_00(IAP_Frame_t *IAP_Data);
static void cmd_ReportIp_01(IAP_Frame_t *IAP_Data);
static void cmd_ForceModifyIP_02(IAP_Frame_t *IAP_Data);
static void cmd_ReportFirmwareStatus_03(IAP_Frame_t *IAP_Data);
static void cmd_PrepareUpgrade_04(IAP_Frame_t *IAP_Data);

static void cmd_SendUpgradePackage_05(IAP_Frame_t *IAP_Data);
static void cmd_EnterRecoveryMode_06(IAP_Frame_t *IAP_Data);
static void cmd_Restart_07(IAP_Frame_t *IAP_Data);
static HAL_StatusTypeDef write_fw(uint32_t addr_offset, uint32_t *data, uint16_t word_len);

const pfcmd_Functions cmd_Functions[] = {
    cmd_Test_00,
    cmd_ReportIp_01,
    cmd_ForceModifyIP_02,
    cmd_ReportFirmwareStatus_03,
    cmd_PrepareUpgrade_04,
    cmd_SendUpgradePackage_05,
    cmd_EnterRecoveryMode_06,
    cmd_Restart_07,
};

/** IAP 0x02 非法网络配置被拒次数（J-Link 可读；不回错误帧以兼容旧 IAP 工具） */
volatile uint32_t g_recovery_cfg_reject;

/** 网络配置合法性：IP 非 0、端口 1~65535、掩码连续且非 0、网关非 0。
 *  与主固件 app_board_net_cfg_net_valid 同口径，非法 IAP 帧不落盘。 */
static bool recovery_net_cfg_valid(const NetConfig_t *n)
{
    if ((n->ip[0] | n->ip[1] | n->ip[2] | n->ip[3]) == 0U)
        return false;
    if (n->port == 0U || n->port > 65535U)
        return false;

    uint32_t m = ((uint32_t)n->mask[0] << 24) | ((uint32_t)n->mask[1] << 16) |
                 ((uint32_t)n->mask[2] << 8) | (uint32_t)n->mask[3];
    if (m == 0U)
        return false;
    uint32_t inv = ~m;
    if ((inv & (inv + 1U)) != 0U)
        return false;

    return (n->gw[0] | n->gw[1] | n->gw[2] | n->gw[3]) != 0U;
}

/**
 * @brief  内部函数，构造返回数据包并发送
 *
 * @param  ReSeq: 帧序号
 * @param  ReCmd: 返回命令
 * @param  ReLen: 数据长度(单位: uint32_t)
 * @param  ReData: 数据
 */
static void cmd_SendReData(uint32_t ReSeq, uint32_t ReCmd, uint32_t ReLen, uint32_t *ReData)
{
    uint32_t ReBuff[FRAME_MAX_LEN] = {0};

    IAP_Frame_t *pIAP_ReTmp = (IAP_Frame_t *)&(ReBuff);
    pIAP_ReTmp->head        = 0x5A5A5A5A;
    pIAP_ReTmp->seq         = ReSeq;
    pIAP_ReTmp->cmd         = ReCmd;
    pIAP_ReTmp->len         = ReLen;

    if (ReLen != 0) // 数据载荷
        memcpy(pIAP_ReTmp->data_crc, ReData, U8_LEN(ReLen));

    // crc校验值
    pIAP_ReTmp->data_crc[ReLen] = HAL_CRC_Calculate(&hcrc, (uint32_t *)pIAP_ReTmp, U32_LEN((sizeof(IAP_Frame_t) + U8_LEN(ReLen))));

    if (ReCmd == rtn_cmd01 || ReCmd == rtn_cmd02)
        udp_send_data(udp_pcb, boardcast, (uint8_t *)pIAP_ReTmp, sizeof(IAP_Frame_t) + U8_LEN(ReLen) + sizeof(uint32_t));
    else
        udp_send_data(udp_pcb, unicast, (uint8_t *)pIAP_ReTmp, sizeof(IAP_Frame_t) + U8_LEN(ReLen) + sizeof(uint32_t));
}

/* Finish check: scan the bitmap for missing frames; when complete, compute the
 * whole-image CRC and set update_sta=updated (only from the updating state, so a
 * repeat finish does not re-erase Sector1). report_missing=true: always report
 * (the initial burst uses the report as the retransmit request); false: report
 * only when complete, so retransmit rounds that send just the missing frames
 * (frame_cnt can never reach max_len again) still get their completion report.
 * updated state re-reports the empty list (resend-all fallback), so a lost reply
 * still converges. */
static void upgrade_finish_check(bool report_missing)
{
    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    uint32_t max_len = (pConfig->app_info.size / 4 + 255) / 256;

    uint32_t miss_frame[FIRMWARE_MAX_FRAME_NUM] = {0};
    uint16_t miss_cnt                           = 0;
    /* max_len may not be a multiple of 8: round the byte scan up so the tail
     * frames are covered, and stop at max_len inside the last byte (bits beyond
     * max_len do not belong to this package). */
    for (uint16_t byte_cnt = 0; byte_cnt < (max_len + 7) / 8; byte_cnt++) {
        for (uint8_t bit_cnt = 0; bit_cnt < 8; bit_cnt++) {
            if (byte_cnt * 8 + bit_cnt >= max_len)
                break;
            if (!BITBAND_SRAM(&bitmap[byte_cnt], bit_cnt)) {
                miss_frame[miss_cnt] = byte_cnt * 8 + bit_cnt;
                miss_cnt++;
            }
        }
    }

    if (miss_cnt == 0 && pConfig->update_sta == updating) {
        SysInfo_t config_info = {0};
        memcpy(&config_info, pConfig, sizeof(SysInfo_t));

        config_info.app_info.crc32 = HAL_CRC_Calculate(&hcrc, (uint32_t *)ADDR_MAIN_APP, (pConfig->app_info.size + 3) / 4);
        config_info.update_sta     = updated;
        Edit_Config_Info(&config_info);
    }

    if (report_missing || miss_cnt == 0)
        cmd_SendReData(0, rtn_cmd05, miss_cnt, miss_frame);
}

/**
 * @brief  测试
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_Test_00(IAP_Frame_t *IAP_Data)
{
}

/**
 * @brief  报告IP地址
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_ReportIp_01(IAP_Frame_t *IAP_Data)
{
    SysInfo_t *pConfig    = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    SysInfo_t config_info = {0};
    memcpy(&config_info, pConfig, sizeof(SysInfo_t));

    uint32_t ReData[4] = {0};
    ReData[0]          = config_info.net_cfg.ip[0] << 24 | config_info.net_cfg.ip[1] << 16 | config_info.net_cfg.ip[2] << 8 | config_info.net_cfg.ip[3];
    ReData[1]          = config_info.net_cfg.mask[0] << 24 | config_info.net_cfg.mask[1] << 16 | config_info.net_cfg.mask[2] << 8 | config_info.net_cfg.mask[3];
    ReData[2]          = config_info.net_cfg.gw[0] << 24 | config_info.net_cfg.gw[1] << 16 | config_info.net_cfg.gw[2] << 8 | config_info.net_cfg.gw[3];
    ReData[3]          = config_info.net_cfg.port;

    cmd_SendReData(IAP_Data->seq, rtn_cmd01, U32_LEN(sizeof(ReData)), ReData);
}

/**
 * @brief  强制修改IP地址
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_ForceModifyIP_02(IAP_Frame_t *IAP_Data)
{
    SysInfo_t *pConfig    = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    SysInfo_t config_info = {0};
    memcpy(&config_info, pConfig, sizeof(SysInfo_t));

    /* len<4 frame carries no payload: data_crc reads stale buffer residue.
     * Rejected like an invalid config (silent empty reply keeps old-tool compat). */
    if (IAP_Data->len < 4) {
        g_recovery_cfg_reject++;
        cmd_SendReData(IAP_Data->seq, rtn_cmd02, 0, NULL);
        return;
    }

    uint32_t TmpData[4] = {0};
    memcpy(TmpData, IAP_Data->data_crc, sizeof(TmpData));

    NetConfig_t net_info = {0};
    net_info.ip[0]       = (uint8_t)(TmpData[0] >> 24);
    net_info.ip[1]       = (uint8_t)(TmpData[0] >> 16);
    net_info.ip[2]       = (uint8_t)(TmpData[0] >> 8);
    net_info.ip[3]       = (uint8_t)(TmpData[0]);
    net_info.mask[0]     = (uint8_t)(TmpData[1] >> 24);
    net_info.mask[1]     = (uint8_t)(TmpData[1] >> 16);
    net_info.mask[2]     = (uint8_t)(TmpData[1] >> 8);
    net_info.mask[3]     = (uint8_t)(TmpData[1]);
    net_info.gw[0]       = (uint8_t)(TmpData[2] >> 24);
    net_info.gw[1]       = (uint8_t)(TmpData[2] >> 16);
    net_info.gw[2]       = (uint8_t)(TmpData[2] >> 8);
    net_info.gw[3]       = (uint8_t)(TmpData[2]);
    net_info.port        = TmpData[3];

    /* 统一防线：非法 IP/端口/掩码/网关不落盘（旧工具错位帧、空字段）。
     * 不改变 0x02 应答格式（旧 IAP 工具兼容），拒绝次数留 J-Link 诊断。 */
    if (!recovery_net_cfg_valid(&net_info)) {
        g_recovery_cfg_reject++;
        cmd_SendReData(IAP_Data->seq, rtn_cmd02, 0, NULL);
        return;
    }

    /* 方案 B（2026-08-21）：0x02 只写 TCP 业务口（ip/mask/gw/port），
     * udp_port（CQ UDP 业务口）保留现值——整结构赋值会把 udp_port 清 0。 */
    memcpy(config_info.net_cfg.ip, net_info.ip, sizeof(config_info.net_cfg.ip));
    memcpy(config_info.net_cfg.mask, net_info.mask, sizeof(config_info.net_cfg.mask));
    memcpy(config_info.net_cfg.gw, net_info.gw, sizeof(config_info.net_cfg.gw));
    config_info.net_cfg.port = net_info.port;

    // 写入配置信息
    Edit_Config_Info(&config_info);

    cmd_SendReData(IAP_Data->seq, rtn_cmd02, 0, NULL);
}

/**
 * @brief 报告固件状态
 *
 * @param IAP_Data IAP数据包
 */
static void cmd_ReportFirmwareStatus_03(IAP_Frame_t *IAP_Data)
{
    SysInfo_t *pConfig    = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    SysInfo_t config_info = {0};
    memcpy(&config_info, pConfig, sizeof(SysInfo_t));

    uint32_t ReData[11] = {0};
    ReData[0]           = config_info.app_info.size;                                        // 固件大小
    ReData[1]           = config_info.app_info.crc32;                                       // 固件CRC32
    /* 版本为 ASCII 字符串：按上位机 word 显示约定（大端字节序）逐 word 构造，
       与 0x01 的 IP 构造同构；不能 memcpy（否则上位机按 4 字节一组反转显示） */
    const char *ver = config_info.app_info.version;
    for (uint32_t i = 0; i < sizeof(config_info.app_info.version) / sizeof(uint32_t); i++) {
        ReData[2 + i] = (uint32_t)(uint8_t)ver[4 * i] << 24 |
                        (uint32_t)(uint8_t)ver[4 * i + 1] << 16 |
                        (uint32_t)(uint8_t)ver[4 * i + 2] << 8 |
                        (uint32_t)(uint8_t)ver[4 * i + 3];
    }
    ReData[10] = config_info.update_sta;

    cmd_SendReData(IAP_Data->seq, rtn_cmd03, U32_LEN(sizeof(ReData)), ReData);
}

/**
 * @brief 准备升级
 *
 * @param IAP_Data IAP数据包
 */
static void cmd_PrepareUpgrade_04(IAP_Frame_t *IAP_Data)
{
    /* len<1 frame carries no payload: data_crc[0] would read stale buffer
     * residue, possibly triggering a bogus erase. Rejected silently (same as
     * the oversize case below). */
    if (IAP_Data->len < 1)
        return;

    uint32_t fw_size = IAP_Data->data_crc[0];
    /* fw_size 单位为 word；超上限即拒绝（不回复、不擦写），保证擦除只落在 Sector 6~10 */
    if (fw_size > FIRMWARE_MAXLEN)
        return;

    // 解锁 Flash 控制寄存器
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    // 开始擦除
    uint32_t erase_sta                     = 0;
    FLASH_EraseInitTypeDef eraseInitStruct = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Sector       = 6,
        .NbSectors    = (fw_size * 4 + FLASH_SECTOR_SIZE - 1) / FLASH_SECTOR_SIZE,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };

    do {
        uint32_t SectorError = 0;
        if (HAL_FLASHEx_Erase(&eraseInitStruct, &SectorError) != HAL_OK) {
            HAL_FLASH_Lock();
            erase_sta = 1;
            break;
        }

        const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
        SysInfo_t config_info    = {0};
        memcpy(&config_info, pConfig, sizeof(SysInfo_t));
        config_info.app_info.size = fw_size * 4;
        config_info.update_sta    = updating;
        Edit_Config_Info(&config_info);
    } while (false);

    HAL_FLASH_Lock(); // 锁定 Flash 控制寄存器

    cmd_SendReData(IAP_Data->seq, rtn_cmd04, U32_LEN(sizeof(uint32_t)), &erase_sta);
}

bool timeout_flag           = false;
uint8_t timeout_cnt         = 0;
uint8_t bitmap[BITMAP_SIZE] = {0};
uint16_t frame_cnt          = 0;
/**
 * @brief  发送升级包
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_SendUpgradePackage_05(IAP_Frame_t *IAP_Data)
{
    uint16_t frame_seq       = IAP_Data->seq - 1;
    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    if (pConfig->app_info.size == 0) // config_info中的app信息大小不能为0
        return;

    uint32_t max_len = (pConfig->app_info.size / 4 + 255) / 256;
    if (frame_seq >= max_len) // 包序号不能超过这个app的最大包序号
        return;

    if (write_fw(frame_seq * 1024, IAP_Data->data_crc, IAP_Data->len))
        return; // 这一帧写入出错

    // 写入完成，在bitmap中标记
    BITBAND_SRAM(&bitmap[frame_seq / 8], frame_seq % 8) = 1;
    frame_cnt++;
    timeout_flag = true; // 开启超时计时
    timeout_cnt  = 0;

    if (frame_cnt >= max_len) { // first pass complete: stop the timeout and finish
        frame_cnt    = 0;
        timeout_flag = false;
        upgrade_finish_check(true);
    } else {
        /* Retransmit-round finish: after the first report frame_cnt was reset,
         * so a host that retransmits only the missing frames can never reach
         * max_len again. Re-check the bitmap silently per frame; during the
         * initial pass the bitmap cannot be complete (each frame sets only its
         * own bit and duplicates add no bits), so no extra reports are sent. */
        upgrade_finish_check(false);
    }
}

/**
 * @brief  进入恢复模式
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_EnterRecoveryMode_06(IAP_Frame_t *IAP_Data)
{
    // 已经在恢复模式，不需要再进入
    // HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, FLAG_FORCE_UPDATE);

    cmd_SendReData(IAP_Data->seq, rtn_cmd06, 0, NULL);
}

/**
 * @brief  重新启动
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_Restart_07(IAP_Frame_t *IAP_Data)
{
    cmd_SendReData(IAP_Data->seq, rtn_cmd07, 0, NULL);
    HAL_IWDG_Refresh(&hiwdg);

    NVIC_SystemReset();
}

/**
 * @brief 写入固件到flash(单帧)
 *
 * @param addr_offset 通过包序号计算的flash地址偏移
 * @param word_len 写入数据的长度
 * @return HAL_StatusTypeDef
 */
static HAL_StatusTypeDef write_fw(uint32_t addr_offset, uint32_t *data, uint16_t word_len)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    // 按word写入
    for (uint32_t i = 0; i < word_len; i++) {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, ADDR_MAIN_APP + addr_offset + i * 4, data[i]);

        if (status != HAL_OK) {
            break; // 写入出错，退出
        }
    }

    HAL_FLASH_Lock();
    return status;
}
