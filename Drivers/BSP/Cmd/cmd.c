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

/** IAP 0x02 非法网络配置被拒次数（J-Link 可读；拒绝时回空应答以兼容旧 IAP 工具） */
volatile uint32_t g_recovery_cfg_reject;

/* 升级接收状态。bitmap/frame_cnt/timeout_* 保留导出供 J-Link 观察。
 * HEAD 的 TIM2 超时分支原本不可达（每个 0x05 都清 timeout_cnt，ISR 首次进入即清
 * timeout_flag，cnt 最多到 1），且到了也只置 failed、不回缺帧表。这里 TIM2 只做节拍，
 * 不参与超时，也不在中断里擦写 Flash；缺帧表只在 frame_cnt 达到 max_len 时上报，与 HEAD 一致。 */
bool timeout_flag           = false;
uint8_t timeout_cnt         = 0;
uint8_t bitmap[BITMAP_SIZE] = {0};
uint16_t frame_cnt          = 0;

/* s_rx_started：本会话是否已收到过帧（首帧锁定会话对端）。
 * 缺帧超过 256 项（HEAD 此处越界写 ReBuff，唯一允许与 HEAD 不同的情况）时分批上报：
 * s_miss_cursor 为下一批起点，s_batch_target 为本批项数，补传轮 frame_cnt 达到它即报下一批；
 * 0 表示未启用，缺帧不超过 256 项时始终为 0。 */
static bool s_rx_started       = false;
static uint32_t s_miss_cursor  = 0;
static uint16_t s_batch_target = 0;

/** 网络配置合法性：拦 IP 为 0、掩码为 0 或不连续（与 HEAD 同）、端口非法（1~65535）。
 *  网关允许 0.0.0.0（无网关/点对点场景）；非法 IAP 帧不落盘。 */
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

    return true;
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
    /* 载荷上限 FRAME_MAX_LEN-5 个 word（4 word 帧头 + 1 word 帧尾 CRC），
     * 防止缺帧表等调用写越 ReBuff[FRAME_MAX_LEN]。 */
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

/* Finish check: scan the bitmap for missing frames. When complete, compute the
 * whole-image CRC, set update_sta=updated (only from the updating state, so a
 * repeat finish does not re-erase Sector1) and reply the empty list.
 * report_missing=true: reply the missing-frame list (called when frame_cnt
 * reaches max_len, exactly like HEAD, or the >256 batch target); false: reply
 * only when complete, so retransmit rounds stay silent until done (as HEAD).
 * Up to 256 entries are reported in ascending order, byte-identical to HEAD.
 * HEAD overflows ReBuff[261] when more than 256 are missing; here the list is
 * reported in batches of 256 via s_miss_cursor / s_batch_target. All bitmap and
 * miss_frame indexes are bounded by FIRMWARE_MAX_FRAME_NUM. */
static void upgrade_finish_check(bool report_missing)
{
    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;
    uint32_t max_len = (pConfig->app_info.size / 4 + 255) / 256;
    if (max_len > FIRMWARE_MAX_FRAME_NUM)
        max_len = FIRMWARE_MAX_FRAME_NUM;

    const uint16_t report_max = FRAME_MAX_LEN - 5U; /* 256: 单帧应答载荷上限 */
    /* static：缺帧表最多 1KB，不放在主循环栈上；单线程调用，无重入。 */
    static uint32_t miss_frame[FRAME_MAX_LEN - 5];
    uint16_t total_miss    = 0;
    uint16_t report_cnt    = 0;
    uint32_t last_reported = 0;

    /* 统计全部缺帧；max_len 已夹到 FIRMWARE_MAX_FRAME_NUM，位图下标不越界。 */
    for (uint32_t byte_cnt = 0; byte_cnt < (max_len + 7) / 8; byte_cnt++) {
        for (uint8_t bit_cnt = 0; bit_cnt < 8; bit_cnt++) {
            if (byte_cnt * 8 + bit_cnt >= max_len)
                break;
            if (!BITBAND_SRAM(&bitmap[byte_cnt], bit_cnt))
                total_miss++;
        }
    }

    /* 收齐：校验整包 CRC，写 app_info.crc32 / update_sta=updated，回空表。 */
    if (total_miss == 0U) {
        if (pConfig->update_sta == updating) {
            SysInfo_t config_info = {0};
            memcpy(&config_info, pConfig, sizeof(SysInfo_t));

            config_info.app_info.crc32 = HAL_CRC_Calculate(&hcrc, (uint32_t *)ADDR_MAIN_APP, (pConfig->app_info.size + 3) / 4);
            config_info.update_sta     = updated;
            Edit_Config_Info(&config_info);
        }
        s_rx_started   = false;
        s_miss_cursor  = 0;
        s_batch_target = 0;
        timeout_flag   = false;
        timeout_cnt    = 0;
        udp_session_unlock();
        cmd_SendReData(0, rtn_cmd05, 0, NULL);
        return;
    }

    /* 补传轮（report_missing=false）未收齐时不回包，与 HEAD 一致。 */
    if (!report_missing)
        return;

    /* 缺帧总数不超过一帧应答载荷（256）时一次全部报出：从 0 升序，
     * 报文与 HEAD 完全一致。超过 256 时从游标处报 256 项，记下本批项数，
     * 补传轮 frame_cnt 达到它时再报下一批。 */
    uint32_t start = (s_miss_cursor < max_len) ? s_miss_cursor : 0U;
    if (total_miss <= report_max) {
        for (uint32_t idx = 0; idx < max_len; idx++) {
            if (!BITBAND_SRAM(&bitmap[idx / 8], idx % 8))
                miss_frame[report_cnt++] = idx;
        }
        s_miss_cursor  = 0;
        s_batch_target = 0;
    } else {
        for (uint32_t pass = 0; pass < 2 && report_cnt < report_max; pass++) {
            uint32_t idx_start = (pass == 0) ? start : 0U;
            uint32_t idx_end   = (pass == 0) ? max_len : start;
            for (uint32_t idx = idx_start; idx < idx_end && report_cnt < report_max; idx++) {
                if (!BITBAND_SRAM(&bitmap[idx / 8], idx % 8)) {
                    miss_frame[report_cnt] = idx;
                    last_reported          = idx;
                    report_cnt++;
                }
            }
            if (report_cnt > 0U)
                break;
        }
        s_miss_cursor  = (last_reported + 1U < max_len) ? (last_reported + 1U) : 0U;
        s_batch_target = report_cnt;
    }

    if (report_cnt == 0U)
        return;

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

    /* len<4：无载荷，data_crc 读到的是缓冲残值。拒绝时按 HEAD 回空应答
     *（兼容旧 IAP 工具）；拒绝次数留 J-Link 诊断。 */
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

    /* 非法 IP/掩码/端口不落盘（旧工具错位帧、空字段）；网关允许 0.0.0.0。
     * 拒绝时按 HEAD 回空应答，不改变 0x02 应答格式（旧 IAP 工具兼容）；
     * 拒绝次数留 J-Link 诊断。 */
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
    /* len<1：无载荷，data_crc[0] 读到的是缓冲残值；静默丢弃、不擦写（与 HEAD 一致）。 */
    if (IAP_Data->len < 1)
        return;

    uint32_t fw_size = IAP_Data->data_crc[0];
    /* fw_size 单位为 word；为 0 或超上限即静默拒绝（不回复、不擦写，与 HEAD 同），
     * 保证擦除只落在 Sector 6~10 */
    if (fw_size == 0U || fw_size > FIRMWARE_MAXLEN)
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
        /* 擦除成功：清空上一轮残留的接收状态与会话静态状态，开启新会话。
         * 首个有效 0x05 到达时再把其源端锁定为会话对端。 */
        memset(bitmap, 0, sizeof(bitmap));
        frame_cnt      = 0;
        timeout_flag   = false;
        timeout_cnt    = 0;
        s_rx_started   = false;
        s_miss_cursor  = 0;
        s_batch_target = 0;
        udp_session_unlock();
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
    const SysInfo_t *pConfig = (SysInfo_t *)ADDR_CONFIG_SECTOR;

    /* 只接受 0x04 已开启的升级会话（updating）；已完成（updated）的处理见下方，
     * 其它状态丢弃、不写 Flash。 */
    if (pConfig->update_sta != updating && pConfig->update_sta != updated)
        return;

    uint32_t max_len = (pConfig->app_info.size / 4 + 255) / 256;
    /* 包数必须落在位图/擦除范围硬上限内，越界丢弃、不写 Flash。 */
    if (max_len == 0U || max_len > FIRMWARE_MAX_FRAME_NUM)
        return;

    /* 协议允许 1~256 word；0 word 帧不能标记为已收到，超长帧由协议层拦截。 */
    if (IAP_Data->len == 0U || IAP_Data->len > (FRAME_MAX_LEN - 5U))
        return;

    uint32_t frame_seq = IAP_Data->seq - 1;
    if (frame_seq >= max_len || frame_seq >= FIRMWARE_MAX_FRAME_NUM)
        return;

    bool already = BITBAND_SRAM(&bitmap[frame_seq / 8], frame_seq % 8);

    /* 已完成（updated）：HEAD 会重写该帧并回空缺帧表，完成应答丢失时上位机重发即可收敛。
     * 这里不再写 Flash，只对本会话已收到的帧回同样的空表，对上位机透明；
     * 重启后位图为空，不回包也不写 Flash。 */
    if (pConfig->update_sta == updated) {
        if (already)
            cmd_SendReData(0, rtn_cmd05, 0, NULL);
        return;
    }

    /* 重复帧：不重写 Flash，但和 HEAD 一样计入 frame_cnt，
     * 保证缺帧表的上报时机与 HEAD 相同。 */
    if (!already) {
        if (write_fw(frame_seq * 1024, IAP_Data->data_crc, IAP_Data->len))
            return; // 这一帧写入出错

        BITBAND_SRAM(&bitmap[frame_seq / 8], frame_seq % 8) = 1;

        if (!s_rx_started) {
            s_rx_started = true;
            /* 本会话第一个有效 0x05 的源端成为会话对端，其它源端的 IAP 帧被过滤。 */
            udp_session_lock_last_source();
        }
    }

    frame_cnt++;
    timeout_flag = true; // 仅供 J-Link 观察，TIM2 不参与超时
    timeout_cnt  = 0;

    if (frame_cnt >= max_len || (s_batch_target != 0U && frame_cnt >= s_batch_target)) {
        /* 与 HEAD 相同：凑满 max_len 帧（含重复帧）即上报缺帧表或完成；
         * 缺帧超过 256 项时，凑满本批项数也上报下一批。 */
        frame_cnt    = 0;
        timeout_flag = false;
        upgrade_finish_check(true);
    } else {
        /* 补传轮每帧静默复查：仅在位图完整时回完成，与 HEAD 一致。 */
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
