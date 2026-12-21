#include "boot_ota.h"

#include <string.h>
#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"
#include "boot_uart.h"
#include "ota_meta.h"
#include "ota_flash.h"
#include "ota_protocol.h"

// ============================================================
//  Bootloader 固件升级协议会话
//
//  流程：
//    QUERY  -> 返回当前 active 槽/版本
//    BEGIN  -> 擦除 inactive 槽，建立会话
//    DATA*  -> 顺序写入（128B/块，带 ACK/重发）
//    END    -> 校验 CRC32 + 向量表，写 Metadata(pending)
//    ACTIVATE -> 复位；下次启动尝试新槽，App 稳定 5s 后置 RTC 确认，
//                若复位前崩溃/看门狗复位则 Bootloader 自动回滚旧槽
// ============================================================

#define OTA_SESSION_TIMEOUT_MS   15000u
#define OTA_IDLE_TIMEOUT_MS      30000u

typedef struct {
    uint8_t  active;
    uint8_t  target_slot;
    uint8_t  pending_written;
    uint8_t  word_fill;
    uint8_t  word_buf[4];
    uint32_t version;
    uint32_t size;
    uint32_t crc_expected;
    uint32_t received;
    uint32_t base_addr;
} BootOtaSession_t;

static BootOtaSession_t s_sess;
static OtaRx_t          s_rx;

static void reply(uint8_t op, uint8_t status, uint32_t offset, uint32_t value)
{
    uint8_t frame[24];
    uint16_t len = Ota_BuildUp(op, status, offset, value,
                               frame, (uint16_t)sizeof(frame));
    if (len > 0u) {
        BootUart_Write(frame, len);
    }
}

static uint32_t slot_addr(uint32_t slot)
{
    return (slot == OTA_SLOT_B) ? OTA_APP_B_ADDR : OTA_APP_A_ADDR;
}

static uint32_t slot_sector(uint32_t slot)
{
    return (slot == OTA_SLOT_B) ? FLASH_Sector_6 : FLASH_Sector_5;
}

static uint32_t active_version(const OtaMeta_t *m)
{
    return OtaMeta_SlotVersion(m, m->active_slot);
}

static void session_clear_flash(void)
{
    if (s_sess.active) {
        OtaFlash_Lock();
    }
    s_sess.active = 0u;
    s_sess.word_fill = 0u;
    s_sess.received = 0u;
}

static int flush_partial_word(void)
{
    uint32_t word;
    uint32_t addr;
    uint8_t  i;

    if (s_sess.word_fill == 0u) {
        return 0;
    }
    for (i = s_sess.word_fill; i < 4u; i++) {
        s_sess.word_buf[i] = 0xFFu;
    }
    word = (uint32_t)s_sess.word_buf[0]
         | ((uint32_t)s_sess.word_buf[1] << 8)
         | ((uint32_t)s_sess.word_buf[2] << 16)
         | ((uint32_t)s_sess.word_buf[3] << 24);
    addr = s_sess.base_addr + (s_sess.received - (uint32_t)s_sess.word_fill);
    s_sess.word_fill = 0u;
    return OtaFlash_WriteWord(addr, word);
}

static void handle_begin(const OtaCtrl_t *c, OtaMeta_t *meta)
{
    uint32_t max_size;
    uint32_t dummy_addr;

    if (s_sess.active) {
        reply(OTA_OP_BEGIN, OTA_STATUS_BUSY, 0u, 0u);
        return;
    }
    if (c->target_slot > OTA_SLOT_B) {
        reply(OTA_OP_BEGIN, OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }
    // 不允许覆盖当前有效 active 槽，保证旧版本可回滚
    if (meta->slot[meta->active_slot].valid == 1u &&
        c->target_slot == meta->active_slot) {
        reply(OTA_OP_BEGIN, OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }
    if (!OtaSlot_GetAddr(c->target_slot, &dummy_addr, &max_size)) {
        reply(OTA_OP_BEGIN, OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }
    if (c->size <= 8u || c->size > max_size) {
        reply(OTA_OP_BEGIN, OTA_STATUS_TOO_LARGE, 0u, 0u);
        return;
    }
    if (c->crc32 == 0u) {
        reply(OTA_OP_BEGIN, OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }

    OtaFlash_Unlock();
    BootWdg_Refresh();
    if (OtaFlash_EraseSector(slot_sector(c->target_slot)) != 0) {
        OtaFlash_Lock();
        reply(OTA_OP_BEGIN, OTA_STATUS_FLASH_ERR, 0u, 0u);
        return;
    }
    BootWdg_Refresh();

    memset(&s_sess, 0, sizeof(s_sess));
    s_sess.active       = 1u;
    s_sess.target_slot  = c->target_slot;
    s_sess.version      = c->version;
    s_sess.size         = c->size;
    s_sess.crc_expected = c->crc32;
    s_sess.received     = 0u;
    s_sess.word_fill    = 0u;
    s_sess.base_addr    = slot_addr(c->target_slot);

    reply(OTA_OP_BEGIN, OTA_STATUS_OK, 0u, c->target_slot);
}

static void handle_data(const OtaCtrl_t *c)
{
    uint32_t i;
    uint32_t word;

    if (!s_sess.active) {
        reply(OTA_OP_DATA, OTA_STATUS_NO_SESSION, 0u, 0u);
        return;
    }
    if (c->data_len == 0u) {
        reply(OTA_OP_DATA, OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }
    if (c->offset != s_sess.received ||
        (c->offset + (uint32_t)c->data_len) > s_sess.size) {
        reply(OTA_OP_DATA, OTA_STATUS_BAD_OFFSET, s_sess.received, 0u);
        return;
    }
    for (i = 0u; i < (uint32_t)c->data_len; i++) {
        s_sess.word_buf[s_sess.word_fill++] = c->data[i];
        s_sess.received++;
        if (s_sess.word_fill == 4u) {
            word = (uint32_t)s_sess.word_buf[0]
                 | ((uint32_t)s_sess.word_buf[1] << 8)
                 | ((uint32_t)s_sess.word_buf[2] << 16)
                 | ((uint32_t)s_sess.word_buf[3] << 24);
            if (OtaFlash_WriteWord(s_sess.base_addr + (s_sess.received - 4u),
                                   word) != 0) {
                session_clear_flash();
                reply(OTA_OP_DATA, OTA_STATUS_FLASH_ERR, 0u, 0u);
                return;
            }
            s_sess.word_fill = 0u;
        }
    }
    reply(OTA_OP_DATA, OTA_STATUS_OK, s_sess.received, 0u);
}

static void handle_end(uint8_t *exit_to_app)
{
    OtaMeta_t meta;

    if (!s_sess.active) {
        reply(OTA_OP_END, OTA_STATUS_NO_SESSION, 0u, 0u);
        return;
    }
    if (flush_partial_word() != 0) {
        session_clear_flash();
        reply(OTA_OP_END, OTA_STATUS_FLASH_ERR, 0u, 0u);
        return;
    }
    OtaFlash_Lock();
    s_sess.active = 0u;

    BootWdg_Refresh();
    if (!OtaMeta_ValidateVector(s_sess.base_addr, s_sess.size) ||
        Ota_Crc32Flash(s_sess.base_addr, s_sess.size) != s_sess.crc_expected) {
        s_sess.word_fill = 0u;
        reply(OTA_OP_END, OTA_STATUS_CRC_ERR, 0u, 0u);
        return;
    }
    BootWdg_Refresh();

    OtaMeta_Load(&meta);
    meta.slot[s_sess.target_slot].valid      = 1u;
    meta.slot[s_sess.target_slot].version    = s_sess.version;
    meta.slot[s_sess.target_slot].image_size = s_sess.size;
    meta.slot[s_sess.target_slot].image_crc32 = s_sess.crc_expected;
    meta.pending_slot  = s_sess.target_slot;
    meta.boot_attempts = 0u;
    if (OtaMeta_Save(&meta) != 0) {
        reply(OTA_OP_END, OTA_STATUS_FLASH_ERR, 0u, 0u);
        return;
    }
    s_sess.pending_written = 1u;
    reply(OTA_OP_END, OTA_STATUS_OK, s_sess.size, s_sess.target_slot);
    (void)exit_to_app;
}

static void handle_abort(uint8_t has_valid_app, uint8_t *exit_to_app)
{
    OtaMeta_t meta;

    if (s_sess.active) {
        session_clear_flash();
    }
    if (s_sess.pending_written) {
        if (OtaMeta_Load(&meta)) {
            meta.pending_slot = meta.active_slot;
            meta.boot_attempts = 0u;
            if (meta.slot[s_sess.target_slot].valid == 1u) {
                meta.slot[s_sess.target_slot].valid = 0u;
            }
            (void)OtaMeta_Save(&meta);
        }
        s_sess.pending_written = 0u;
    }
    reply(OTA_OP_ABORT, OTA_STATUS_OK, 0u, 0u);
    if (has_valid_app) {
        *exit_to_app = 1u;
    }
}

static void handle_activate(void)
{
    OtaMeta_t meta;

    OtaMeta_Load(&meta);
    if (meta.pending_slot != meta.active_slot &&
        meta.slot[meta.pending_slot].valid == 1u) {
        reply(OTA_OP_ACTIVATE, OTA_STATUS_OK, meta.active_slot,
              meta.pending_slot);
        Boot_DelayMs(50);
        NVIC_SystemReset();
        for (;;) { __NOP(); }
    }
    reply(OTA_OP_ACTIVATE, OTA_STATUS_NO_SESSION, meta.active_slot,
          meta.pending_slot);
}

static void handle_frame(const OtaRx_t *rx, uint8_t has_valid_app,
                         uint8_t *exit_to_app)
{
    OtaCtrl_t ctrl;
    uint8_t   payload_len;
    OtaMeta_t meta;

    if (rx->len < 8u) return;
    payload_len = (uint8_t)(rx->len - 7u);
    if (!Ota_ParseCtrl(&rx->buf[4], payload_len, &ctrl)) {
        reply((payload_len > 0u) ? rx->buf[4] : 0u,
              OTA_STATUS_BAD_ARG, 0u, 0u);
        return;
    }

    if (ctrl.op == OTA_OP_QUERY || ctrl.op == OTA_OP_ENTER) {
        OtaMeta_Load(&meta);
        reply(ctrl.op, OTA_STATUS_OK, meta.active_slot, active_version(&meta));
        return;
    }
    if (ctrl.op == OTA_OP_BEGIN) {
        OtaMeta_Load(&meta);
        handle_begin(&ctrl, &meta);
        return;
    }
    if (ctrl.op == OTA_OP_DATA) {
        handle_data(&ctrl);
        return;
    }
    if (ctrl.op == OTA_OP_END) {
        handle_end(exit_to_app);
        return;
    }
    if (ctrl.op == OTA_OP_ACTIVATE) {
        handle_activate();
        return;
    }
    if (ctrl.op == OTA_OP_ABORT) {
        handle_abort(has_valid_app, exit_to_app);
        return;
    }
    reply(ctrl.op, OTA_STATUS_BAD_CMD, 0u, 0u);
}

uint8_t BootOta_Run(uint8_t has_valid_app)
{
    uint8_t  b;
    uint8_t  exit_to_app = 0u;
    uint32_t last_activity;

    memset(&s_sess, 0, sizeof(s_sess));
    OtaRx_Init(&s_rx);
    // 清理上一轮残留的握手标志（尤其是 App 正常运行时置的 CONFIRM）
    OtaRtc_ClearHandshake();
    last_activity = Boot_Millis();

    BootDbg_Puts("\r\n[BOOT] OTA session ready\r\n");

    for (;;) {
        BootWdg_Refresh();
        if (BootUart_ReadByte(&b)) {
            if (OtaRx_Push(&s_rx, b)) {
                last_activity = Boot_Millis();
                exit_to_app = 0u;
                handle_frame(&s_rx, has_valid_app, &exit_to_app);
                if (exit_to_app) {
                    return 1u;
                }
            }
        } else {
            uint32_t now = Boot_Millis();
            if (s_sess.active &&
                (uint32_t)(now - last_activity) > OTA_SESSION_TIMEOUT_MS) {
                BootDbg_Puts("[BOOT] OTA session timeout, abort\r\n");
                session_clear_flash();
                OtaRx_Init(&s_rx);
                if (has_valid_app) {
                    return 1u;
                }
                last_activity = now;
            } else if (!s_sess.active && has_valid_app &&
                       (uint32_t)(now - last_activity) > OTA_IDLE_TIMEOUT_MS) {
                BootDbg_Puts("[BOOT] OTA idle timeout, boot existing app\r\n");
                return 1u;
            }
            Boot_DelayMs(1u);
        }
    }
}
