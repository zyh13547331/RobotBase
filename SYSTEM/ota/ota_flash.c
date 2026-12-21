#include "ota_flash.h"

#include <string.h>
#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"

// ============================================================
//  OTA Flash 擦写实现（Bootloader 专用）
//
//  注意：
//   * GD32F407VE 512KB 的 App 槽分别占 Sector 5 / Sector 6，
//     Metadata A/B 占 Sector 4 / Sector 7。
//   * 写入以 32bit 为单位；调用方负责把字节流按小端拼成字。
// ============================================================

static void flash_clear_all_flags(void)
{
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR |
                    FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                    FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

void OtaFlash_Unlock(void)
{
    FLASH_Unlock();
    flash_clear_all_flags();
}

void OtaFlash_Lock(void)
{
    FLASH_Lock();
}

int OtaFlash_EraseSector(uint32_t sector)
{
    FLASH_Status st;

    flash_clear_all_flags();
    st = FLASH_EraseSector((uint16_t)sector, VoltageRange_3);
    if (st != FLASH_COMPLETE) {
        return -1;
    }
    flash_clear_all_flags();
    return 0;
}

int OtaFlash_WriteWord(uint32_t addr, uint32_t word)
{
    FLASH_Status st;

    flash_clear_all_flags();
    st = FLASH_ProgramWord(addr, word);
    if (st != FLASH_COMPLETE) {
        return -1;
    }
    return 0;
}

int OtaMeta_Save(OtaMeta_t *meta)
{
    OtaMeta_t a;
    OtaMeta_t b;
    uint8_t   va;
    uint8_t   vb;
    uint32_t  target_addr;
    uint32_t  target_sector;
    uint32_t  max_seq = 0u;
    uint32_t  i;
    uint32_t  word;
    uint8_t   verify[OTA_META_SIZE];

    if (meta == 0) {
        return -1;
    }

    memcpy(&a, (const void *)OTA_META_A_ADDR, sizeof(a));
    memcpy(&b, (const void *)OTA_META_B_ADDR, sizeof(b));
    va = OtaMeta_IsValidRecord(&a);
    vb = OtaMeta_IsValidRecord(&b);

    if (!va) {
        target_addr   = OTA_META_A_ADDR;
        target_sector = FLASH_Sector_4;
    } else if (!vb) {
        target_addr   = OTA_META_B_ADDR;
        target_sector = FLASH_Sector_7;
    } else if (a.seq <= b.seq) {
        target_addr   = OTA_META_A_ADDR;
        target_sector = FLASH_Sector_4;
    } else {
        target_addr   = OTA_META_B_ADDR;
        target_sector = FLASH_Sector_7;
    }

    if (va && a.seq > max_seq) max_seq = a.seq;
    if (vb && b.seq > max_seq) max_seq = b.seq;

    meta->magic  = OTA_META_MAGIC;
    meta->format = OTA_META_FORMAT;
    meta->seq    = max_seq + 1u;
    meta->crc32  = Ota_Crc32((const uint8_t *)meta, OTA_META_CRC_OFFSET);

    OtaFlash_Unlock();
    if (OtaFlash_EraseSector(target_sector) != 0) {
        OtaFlash_Lock();
        return -1;
    }

    // 64 字节 = 16 个字，按结构体内存小端写入
    for (i = 0u; i < OTA_META_SIZE; i += 4u) {
        word = (uint32_t)((uint8_t *)meta)[i]
             | ((uint32_t)((uint8_t *)meta)[i + 1u] << 8)
             | ((uint32_t)((uint8_t *)meta)[i + 2u] << 16)
             | ((uint32_t)((uint8_t *)meta)[i + 3u] << 24);
        if (OtaFlash_WriteWord(target_addr + i, word) != 0) {
            OtaFlash_Lock();
            return -2;
        }
    }
    OtaFlash_Lock();

    memcpy(verify, (const void *)target_addr, OTA_META_SIZE);
    if (memcmp(verify, meta, OTA_META_SIZE) != 0) {
        return -3;
    }
    return 0;
}
