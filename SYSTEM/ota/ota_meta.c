#include "ota_meta.h"

#include <string.h>
#include "stm32f4xx.h"
#include "stm32f4xx_pwr.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_rtc.h"

// ============================================================
//  OTA 元数据读取、CRC32、镜像校验、RTC 握手
//  该文件不执行任何 Flash 擦写，Bootloader 和 App 都可以链接。
// ============================================================

uint32_t Ota_Crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t i;
    uint8_t  b;

    if (data == 0) {
        return 0u;
    }

    for (i = 0u; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (b = 0u; b < 8u; b++) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

uint32_t Ota_Crc32Flash(uint32_t addr, uint32_t len)
{
    return Ota_Crc32((const uint8_t *)addr, len);
}

void OtaMeta_InitDefaults(OtaMeta_t *m)
{
    if (m == 0) {
        return;
    }
    memset(m, 0, sizeof(*m));
    m->magic   = OTA_META_MAGIC;
    m->format  = OTA_META_FORMAT;
    m->seq     = 0u;
    m->flags   = 0u;
    m->active_slot   = OTA_SLOT_A;
    m->pending_slot  = OTA_SLOT_A;
    m->boot_attempts = 0u;
    m->slot[0].valid = 0u;
    m->slot[1].valid = 0u;
    m->crc32 = Ota_Crc32((const uint8_t *)m, OTA_META_CRC_OFFSET);
}

uint8_t OtaMeta_Checksum(const OtaMeta_t *m, uint32_t *crc_out)
{
    if (m == 0 || crc_out == 0) {
        return 0u;
    }
    *crc_out = Ota_Crc32((const uint8_t *)m, OTA_META_CRC_OFFSET);
    return 1u;
}

uint8_t OtaMeta_IsValidRecord(const OtaMeta_t *m)
{
    if (m == 0) {
        return 0u;
    }
    if (m->magic != OTA_META_MAGIC) {
        return 0u;
    }
    if (m->format != OTA_META_FORMAT) {
        return 0u;
    }
    if (m->active_slot > OTA_SLOT_B || m->pending_slot > OTA_SLOT_B) {
        return 0u;
    }
    if (m->crc32 != Ota_Crc32((const uint8_t *)m, OTA_META_CRC_OFFSET)) {
        return 0u;
    }
    return 1u;
}

uint8_t OtaMeta_Load(OtaMeta_t *out)
{
    OtaMeta_t a;
    OtaMeta_t b;
    uint8_t   va;
    uint8_t   vb;

    if (out == 0) {
        return 0u;
    }
    memcpy(&a, (const void *)OTA_META_A_ADDR, sizeof(a));
    memcpy(&b, (const void *)OTA_META_B_ADDR, sizeof(b));
    va = OtaMeta_IsValidRecord(&a);
    vb = OtaMeta_IsValidRecord(&b);

    if (va && vb) {
        if (b.seq > a.seq) {
            *out = b;
        } else {
            *out = a;
        }
        return 1u;
    }
    if (va) {
        *out = a;
        return 1u;
    }
    if (vb) {
        *out = b;
        return 1u;
    }
    OtaMeta_InitDefaults(out);
    return 0u;
}

uint8_t OtaSlot_GetAddr(uint32_t slot, uint32_t *addr, uint32_t *size)
{
    if (slot == OTA_SLOT_A) {
        if (addr != 0) *addr = OTA_APP_A_ADDR;
        if (size != 0) *size = OTA_APP_SLOT_SIZE;
        return 1u;
    }
    if (slot == OTA_SLOT_B) {
        if (addr != 0) *addr = OTA_APP_B_ADDR;
        if (size != 0) *size = OTA_APP_SLOT_SIZE;
        return 1u;
    }
    return 0u;
}

uint8_t OtaMeta_ValidateVector(uint32_t base, uint32_t size)
{
    uint32_t sp;
    uint32_t pc;
    uint32_t entry;

    if (size < 8u) {
        return 0u;
    }
    if ((base & 0x3u) != 0u) {
        return 0u;
    }
    sp = *(const volatile uint32_t *)base;
    pc = *(const volatile uint32_t *)(base + 4u);

    // Initial MSP 必须落在内部 SRAM (0x20000000, 128KB)
    if (sp < 0x20000000u || sp > 0x20020000u) {
        return 0u;
    }
    // Thumb 复位向量必须为奇数，且落在本槽范围内
    if ((pc & 1u) == 0u) {
        return 0u;
    }
    entry = pc & ~1u;
    if (entry < (base + 8u) || entry >= (base + size)) {
        return 0u;
    }
    return 1u;
}

uint8_t OtaSlot_IsImageValid(const OtaMeta_t *meta, uint32_t slot)
{
    uint32_t addr;
    uint32_t max_size;

    if (meta == 0 || !OtaSlot_GetAddr(slot, &addr, &max_size)) {
        return 0u;
    }
    if (meta->slot[slot].valid != 1u) {
        return 0u;
    }
    if (meta->slot[slot].image_size <= 8u ||
        meta->slot[slot].image_size > max_size) {
        return 0u;
    }
    return 1u;
}

uint8_t OtaSlot_VerifyFlash(const OtaMeta_t *meta, uint32_t slot)
{
    uint32_t addr;
    uint32_t max_size;
    uint32_t crc;

    if (!OtaSlot_IsImageValid(meta, slot)) {
        return 0u;
    }
    if (!OtaSlot_GetAddr(slot, &addr, &max_size)) {
        return 0u;
    }
    if (!OtaMeta_ValidateVector(addr, meta->slot[slot].image_size)) {
        return 0u;
    }
    crc = Ota_Crc32Flash(addr, meta->slot[slot].image_size);
    return (crc == meta->slot[slot].image_crc32) ? 1u : 0u;
}

uint8_t OtaSlot_ProbeRaw(uint32_t slot, OtaSlotMeta_t *out)
{
    uint32_t addr;
    uint32_t size;

    if (out == 0 || !OtaSlot_GetAddr(slot, &addr, &size)) {
        return 0u;
    }
    if (!OtaMeta_ValidateVector(addr, size)) {
        return 0u;
    }
    out->version    = 0u;
    out->image_size = size;
    out->image_crc32 = Ota_Crc32Flash(addr, size);
    out->valid      = 1u;
    return 1u;
}

uint32_t OtaMeta_SlotVersion(const OtaMeta_t *meta, uint32_t slot)
{
    if (meta == 0 || slot > OTA_SLOT_B) {
        return 0u;
    }
    if (meta->slot[slot].valid != 1u) {
        return 0u;
    }
    return meta->slot[slot].version;
}

// ============================================================
//  RTC 后备寄存器握手
//  App 在收到 ENTER 后置 REQ；Bootloader 上电读取并清除。
//  App 稳定运行后置 CONFIRM；Bootloader 在下一次复位时读取并
//  正式把 pending 槽提升为 active，不需要 App 写 Flash。
// ============================================================

void OtaRtc_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
}

void OtaRtc_RequestBoot(void)
{
    OtaRtc_Init();
    RTC_WriteBackupRegister(OTA_RTC_REQ_REG, OTA_RTC_REQ_MAGIC);
}

uint8_t OtaRtc_TakeBootRequest(void)
{
    uint32_t v;

    OtaRtc_Init();
    v = RTC_ReadBackupRegister(OTA_RTC_REQ_REG);
    if (v == OTA_RTC_REQ_MAGIC) {
        RTC_WriteBackupRegister(OTA_RTC_REQ_REG, 0u);
        return 1u;
    }
    return 0u;
}

void OtaRtc_SetConfirmed(void)
{
    OtaRtc_Init();
    RTC_WriteBackupRegister(OTA_RTC_CONFIRM_REG, OTA_RTC_CONFIRM_MAGIC);
}

uint8_t OtaRtc_TakeConfirmed(void)
{
    uint32_t v;

    OtaRtc_Init();
    v = RTC_ReadBackupRegister(OTA_RTC_CONFIRM_REG);
    if (v == OTA_RTC_CONFIRM_MAGIC) {
        RTC_WriteBackupRegister(OTA_RTC_CONFIRM_REG, 0u);
        return 1u;
    }
    return 0u;
}

void OtaRtc_ClearHandshake(void)
{
    OtaRtc_Init();
    RTC_WriteBackupRegister(OTA_RTC_REQ_REG, 0u);
    RTC_WriteBackupRegister(OTA_RTC_CONFIRM_REG, 0u);
}
