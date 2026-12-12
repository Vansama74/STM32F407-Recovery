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

/* IAP 升级会话状态：0x04 擦除成功进入 ACTIVE，整包 CRC 校验通过转 DONE，
 * 超时或 CRC 不符回 IDLE。收尾由会话状态控制，不再看 update_sta 是否 updating。 */
typedef enum {
    iap_sess_idle = 0,
    iap_sess_active,
    iap_sess_done,
} iap_session_t;

static iap_session_t s_session       = iap_sess_idle;
static uint32_t s_expect_crc         = 0; /* 0x04 下发的整包 CRC32 */
static uint32_t s_last_activity_tick = 0; /* 0x04 应答或最后一个有效 0x05 的时刻 */
/* 已报批次的最后一个缺帧序号；UINT32_MAX = 没有未完的截断批次 */
static uint32_t s_batch_last = UINT32_MAX;

static uint8_t bitmap[BITMAP_SIZE] = {0};
static uint16_t frame_cnt          = 0;

/** IAP 0x02 非法网络配置被拒次数（J-Link 可读） */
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
    /* 载荷上限 FRAME_MAX_LEN-5 个 word（4 word 帧头 + 1 word 帧尾 CRC） */
    if (ReLen > FRAME_MAX_LEN - 5U)
        ReLen = FRAME_MAX_LEN - 5U;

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

/* Finish check: scan the bitmap for missing frames. When complete, verify the
 * whole-image CRC against the expected value from 0x04 (ACTIVE session only):
 * match -> write crc32/updated, state DONE, empty reply; mismatch -> failed,
 * clear bitmap, state IDLE, reply 0xFFFFFFFF.
 * Missing frames are reported in batches of at most 256 (one reply payload).
 * If the batch is truncated, s_batch_last records its last reported frame and
 * retransmit rounds stay silent until every frame up to that marker is present;
 * the next batch is then reported from the report_missing=false path. A batch
 * that fits entirely sets s_batch_last=UINT32_MAX (no pending truncation).
 * report_missing=true always reports the first batch (the initial burst uses it
 * as the retransmit request). The DONE re-report (lost final reply) is handled
 * in cmd_SendUpgradePackage_05. */
static void upgrade_finish_check(bool report_missing)
{
    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    uint32_t max_len = (pConfig->app_info.size / 4 + 255) / 256;
    const uint16_t report_max = FRAME_MAX_LEN - 5U; /* 256: 单帧应答载荷上限 */

    /* 缺帧列表 static：该函数会在 UDP 接收回调里执行，2.5KB 数组不能放栈。
     * 列表只存前 256 个，miss_cnt 仍计全部缺帧（最多 640，uint16_t 不溢出），
     * 用于判断本批是否被截断。 */
    static uint32_t miss_frame[FRAME_MAX_LEN - 5];
    uint16_t miss_cnt   = 0;
    uint32_t first_miss = 0;
    /* max_len may not be a multiple of 8: round the byte scan up so the tail
     * frames are covered, and stop at max_len inside the last byte (bits beyond
     * max_len do not belong to this package). */
    for (uint16_t byte_cnt = 0; byte_cnt < (max_len + 7) / 8; byte_cnt++) {
        for (uint8_t bit_cnt = 0; bit_cnt < 8; bit_cnt++) {
            if (byte_cnt * 8 + bit_cnt >= max_len)
                break;
            if (!BITBAND_SRAM(&bitmap[byte_cnt], bit_cnt)) {
                if (miss_cnt == 0)
                    first_miss = byte_cnt * 8 + bit_cnt;
                if (miss_cnt < report_max)
                    miss_frame[miss_cnt] = byte_cnt * 8 + bit_cnt;
                miss_cnt++;
            }
        }
    }

    if (miss_cnt == 0) {
        if (s_session == iap_sess_active) {
            SysInfo_t config_info = {0};
            memcpy(&config_info, pConfig, sizeof(SysInfo_t));

            uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t *)ADDR_MAIN_APP, (pConfig->app_info.size + 3) / 4);
            if (crc == s_expect_crc) {
                config_info.app_info.crc32 = crc;
                config_info.update_sta     = updated;
                Edit_Config_Info(&config_info);
                s_session = iap_sess_done;
                cmd_SendReData(0, rtn_cmd05, 0, NULL);
            } else {
                config_info.update_sta = failed;
                Edit_Config_Info(&config_info);
                memset(bitmap, 0, sizeof(bitmap));
                frame_cnt     = 0;
                s_batch_last  = UINT32_MAX;
                s_session     = iap_sess_idle;

                uint32_t crc_err = 0xFFFFFFFFU; /* CRC 不一致标记 */
                cmd_SendReData(0, rtn_cmd05, 1, &crc_err);
            }
        }
        return;
    }

    /* 补传轮：上一批（截断批次）全部补齐前保持静默，补齐后报下一批 */
    bool report = report_missing;
    if (!report && s_batch_last != UINT32_MAX && first_miss > s_batch_last)
        report = true;
    if (!report)
        return;

    uint16_t report_cnt = (miss_cnt > report_max) ? report_max : miss_cnt;
    s_batch_last        = (miss_cnt > report_max) ? miss_frame[report_cnt - 1] : UINT32_MAX;
    cmd_SendReData(0, rtn_cmd05, report_cnt, miss_frame);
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
     * Rejected with error code 1 (payload too short). */
    if (IAP_Data->len < 4) {
        g_recovery_cfg_reject++;
        uint32_t err = 1; /* 载荷不足 */
        cmd_SendReData(IAP_Data->seq, rtn_cmd02, 1, &err);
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
     * 拒绝时回 len=1，data[0]=2 表示网络配置非法；拒绝次数留 J-Link 诊断。 */
    if (!recovery_net_cfg_valid(&net_info)) {
        g_recovery_cfg_reject++;
        uint32_t err = 2; /* 网络配置非法 */
        cmd_SendReData(IAP_Data->seq, rtn_cmd02, 1, &err);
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
    /* 载荷 2 word：data[0]=fw_size（单位 word），data[1]=整包 CRC32
     * （与 HAL_CRC_Calculate 对 fw_size 个 word 的计算口径一致）。
     * len<2、fw_size==0 或超上限：静默拒绝，不擦写、不改会话状态。 */
    if (IAP_Data->len < 2)
        return;

    uint32_t fw_size    = IAP_Data->data_crc[0];
    uint32_t expect_crc = IAP_Data->data_crc[1];
    /* fw_size 单位为 word；超上限即拒绝（不回复、不擦写），保证擦除只落在 Sector 6~10 */
    if (fw_size == 0 || fw_size > FIRMWARE_MAXLEN)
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

    if (erase_sta == 0U) {
        /* 擦除成功：开启新会话，清掉上一轮残留位图，保存期望 CRC 与起点时刻 */
        memset(bitmap, 0, sizeof(bitmap));
        frame_cnt            = 0;
        s_expect_crc         = expect_crc;
        s_last_activity_tick = HAL_GetTick();
        s_batch_last         = UINT32_MAX;
        s_session            = iap_sess_active;
    } else {
        /* 擦除失败：会话回到 IDLE，后续 0x05 丢弃 */
        s_session = iap_sess_idle;
    }

    cmd_SendReData(IAP_Data->seq, rtn_cmd04, U32_LEN(sizeof(uint32_t)), &erase_sta);
}

/**
 * @brief  发送升级包
 *
 * @param  IAP_Data: IAP数据包
 */
static void cmd_SendUpgradePackage_05(IAP_Frame_t *IAP_Data)
{
    /* DONE: 不写 Flash，只重发完成报告；最后一个应答丢失后上位机重发可收敛 */
    if (s_session == iap_sess_done) {
        cmd_SendReData(0, rtn_cmd05, 0, NULL);
        return;
    }

    /* IDLE: 没有 0x04 开启的会话，直接丢弃，不写 Flash、不应答 */
    if (s_session != iap_sess_active)
        return;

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
    s_last_activity_tick = HAL_GetTick(); // 刷新会话空闲计时

    if (frame_cnt >= max_len) { // first pass complete: report missing frames
        frame_cnt = 0;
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

/**
 * @brief 升级会话超时轮询（main 主循环调用）
 *
 * 从 0x04 应答或最后一个有效 0x05 起算，会话空闲超过 IAP_SESSION_TIMEOUT_MS
 * 即判失败：写 update_sta=failed、清空位图、回 IDLE。Flash 擦写放在主循环，
 * 不在 TIM2 中断里做。
 */
void cmd_session_poll(void)
{
    if (s_session != iap_sess_active)
        return;
    if ((HAL_GetTick() - s_last_activity_tick) < IAP_SESSION_TIMEOUT_MS)
        return;

    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    SysInfo_t config_info    = {0};
    memcpy(&config_info, pConfig, sizeof(SysInfo_t));
    config_info.update_sta = failed;
    Edit_Config_Info(&config_info);

    memset(bitmap, 0, sizeof(bitmap));
    frame_cnt    = 0;
    s_batch_last = UINT32_MAX;
    s_session    = iap_sess_idle;
}
