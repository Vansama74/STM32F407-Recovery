#ifndef DRIVERS_BSP_CMD_H
#define DRIVERS_BSP_CMD_H

#include "protocol.h"
#include "udp_conn.h"
#include "lwip.h"
#include "config_info.h"

#define FLAG_FORCE_UPDATE      (uint32_t)(0x0000DEADU)
/* 升级包上限 640 帧 × 1KB = 640KB，对应擦除范围 Sector 6~10（0x08040000~0x080DFFFF）。
 * 上界不能放到 768 帧：0x04 的擦除扇区数按包长向上取整，768KB 会多擦 Sector 11。 */
#define FIRMWARE_MAX_FRAME_NUM (640U)
#define FLASH_SECTOR_SIZE      (0x20000U)

#define FIRMWARE_MAXLEN        (FIRMWARE_MAX_FRAME_NUM * 256U)
#define BITMAP_SIZE            (FIRMWARE_MAX_FRAME_NUM / 8)

/* 契约：升级包上限装进 Sector 6~10（5 × 128KB），越限即擦到 Sector 11
 * （0x080E0000 起 128KB，主应用的 LDI 配置日志区）；不变量见 Project-STD
 * doc/07_LDI与IAP配置解耦/02_decoupling_solutions.md §17.1 */

typedef enum {
    rtn_cmd01 = (uint32_t)0x0000b401U,
    rtn_cmd02 = (uint32_t)0x0000b402U,
    rtn_cmd03 = (uint32_t)0x0000b403U,
    rtn_cmd04 = (uint32_t)0x0000b404U,
    rtn_cmd05 = (uint32_t)0x0000b405U,
    rtn_cmd06 = (uint32_t)0x0000b406U,
    rtn_cmd07 = (uint32_t)0x0000b407U,
} rtn_cmd_t;

/* 升级会话空闲上限（ms）：从 0x04 应答或最后一个有效 0x05 起算，
 * 超过即由 cmd_session_poll() 判失败（主循环执行，不在 ISR 里擦写 Flash）。 */
#define IAP_SESSION_TIMEOUT_MS (10000U)

typedef void (*pfcmd_Functions)(IAP_Frame_t *);
#define IAP_CMD_COUNT (8U) /* 命令表条目数（cmd 0x00~0x07），与 cmd.c 中 cmd_Functions[] 定义保持同步 */
extern const pfcmd_Functions cmd_Functions[IAP_CMD_COUNT];

void cmd_session_poll(void);

#endif // !DRIVERS_BSP_CMD_H