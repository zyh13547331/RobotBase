#ifndef __OTA_META_H
#define __OTA_META_H

#include <stdint.h>

// ============================================================
//  GD32F407VET6 (512KB Flash) Bootloader / A-B 双分区布局
//
//  扇区布局（按 512KB 器件）：
//    Sector 0..3 : 16KB x 4   -> Bootloader 64KB
//    Sector 4    : 64KB       -> Metadata A（64KB，仅用开头 64 字节）
//    Sector 5    : 128KB      -> App Slot A
//    Sector 6    : 128KB      -> App Slot B
//    Sector 7    : 128KB      -> Metadata B（备份元数据）
//
//  两套 Metadata 交替写入，任意一次擦写掉电都能从另一套恢复；
//  Metadata 内保存每个 App 槽的版本/长度/CRC32/有效位，以及
//  active/pending/试启动计数，用于“升级失败自动回滚”。
//
//  注意：App 镜像必须按槽位分别链接：
//    Slot A 链接地址 0x08020000，Slot B 链接地址 0x08040000
// ============================================================

#define OTA_META_MAGIC            0x43455242u   /* 'CERB' */
#define OTA_META_FORMAT           1u
#define OTA_META_SIZE             64u
#define OTA_META_CRC_OFFSET       60u

#define OTA_BOOT_ADDR             0x08000000u
#define OTA_BOOT_SIZE             0x00010000u   /* 64 KB */

#define OTA_META_A_ADDR           0x08010000u   /* Sector 4 */
#define OTA_APP_A_ADDR            0x08020000u   /* Sector 5 */
#define OTA_APP_B_ADDR            0x08040000u   /* Sector 6 */
#define OTA_META_B_ADDR           0x08060000u   /* Sector 7 */

#define OTA_APP_SLOT_SIZE         0x00020000u   /* 128 KB */
#define OTA_SLOT_A                0u
#define OTA_SLOT_B                1u

// App 编译时通过 Keil 宏传入（默认 Slot A）
#ifndef APP_IMAGE_SLOT
#define APP_IMAGE_SLOT            OTA_SLOT_A
#endif

// RTC 后备寄存器（FaultLog 使用 DR0..DR7，OTA 用 DR8/DR9，互不冲突）
#define OTA_RTC_REQ_REG           RTC_BKP_DR8
#define OTA_RTC_CONFIRM_REG       RTC_BKP_DR9
#define OTA_RTC_REQ_MAGIC         0x4F544152u   /* 'OTAR' */
#define OTA_RTC_CONFIRM_MAGIC     0x4F54414Du   /* 'OTAM' */

typedef struct {
    uint32_t version;       /* 固件版本号（由 X5 下发） */
    uint32_t image_size;    /* 实际镜像字节数 */
    uint32_t image_crc32;   /* 镜像 CRC32 */
    uint32_t valid;         /* 1 = 该槽镜像有效 */
} OtaSlotMeta_t;

typedef struct {
    uint32_t magic;         /* OTA_META_MAGIC */
    uint32_t format;        /* OTA_META_FORMAT */
    uint32_t seq;           /* 每次保存递增，选最大者 */
    uint32_t flags;         /* 预留 */
    uint32_t active_slot;   /* 当前有效/优先启动槽 */
    uint32_t pending_slot;  /* 待试启动槽；== active_slot 表示无待确认 */
    uint32_t boot_attempts; /* 待试槽已尝试启动次数（首次=1） */
    OtaSlotMeta_t slot[2];  /* slot[0]=A, slot[1]=B */
    uint32_t crc32;         /* 覆盖前 60 字节 */
} OtaMeta_t;

/* 必须严格 64 字节，否则 Bootloader / App 结构不一致 */
typedef char ota_meta_size_check[(sizeof(OtaMeta_t) == OTA_META_SIZE) ? 1 : -1];

// ---- CRC32 (IEEE 802.3, poly 0xEDB88320, init/xorout 0xFFFFFFFF) ----
uint32_t Ota_Crc32(const uint8_t *data, uint32_t len);
uint32_t Ota_Crc32Flash(uint32_t addr, uint32_t len);

// ---- 元数据（只读：Bootloader 与 App 共用）----
// 返回 1 表示找到合法元数据；0 表示两套都无效，out 已填充默认值。
uint8_t  OtaMeta_Load(OtaMeta_t *out);
void     OtaMeta_InitDefaults(OtaMeta_t *m);
uint8_t  OtaMeta_IsValidRecord(const OtaMeta_t *m);
uint8_t  OtaMeta_Checksum(const OtaMeta_t *m, uint32_t *crc_out);

// ---- 槽位信息 ----
uint8_t  OtaSlot_GetAddr(uint32_t slot, uint32_t *addr, uint32_t *size);
uint8_t  OtaSlot_IsImageValid(const OtaMeta_t *meta, uint32_t slot);
uint8_t  OtaSlot_VerifyFlash(const OtaMeta_t *meta, uint32_t slot);
uint8_t  OtaSlot_ProbeRaw(uint32_t slot, OtaSlotMeta_t *out);
uint8_t  OtaMeta_ValidateVector(uint32_t base, uint32_t size);
uint32_t OtaMeta_SlotVersion(const OtaMeta_t *meta, uint32_t slot);

// ---- RTC 后备寄存器握手（App -> Bootloader）----
void     OtaRtc_Init(void);
void     OtaRtc_RequestBoot(void);
uint8_t  OtaRtc_TakeBootRequest(void);
void     OtaRtc_SetConfirmed(void);
uint8_t  OtaRtc_TakeConfirmed(void);
void     OtaRtc_ClearHandshake(void);

#endif /* __OTA_META_H */
