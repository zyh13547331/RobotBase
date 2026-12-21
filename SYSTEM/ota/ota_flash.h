#ifndef __OTA_FLASH_H
#define __OTA_FLASH_H

#include <stdint.h>
#include "ota_meta.h"

// ============================================================
//  OTA Flash 擦写（仅 Bootloader 链接）
// ============================================================

void OtaFlash_Unlock(void);
void OtaFlash_Lock(void);
int  OtaFlash_EraseSector(uint32_t sector);
int  OtaFlash_WriteWord(uint32_t addr, uint32_t word);

// 保存元数据到较旧的一套 Metadata 扇区（交替 A/B），自动 seq+1，
// 写入后回读校验。返回 0 成功，负值失败。
int  OtaMeta_Save(OtaMeta_t *meta);

#endif /* __OTA_FLASH_H */
