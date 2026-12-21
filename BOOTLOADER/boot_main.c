#include <stdint.h>
#include <string.h>
#include "stm32f4xx.h"
#include "stm32f4xx_usart.h"
#include "timer_config.h"      // 复用电机 PWM/DIR 引脚宏，保证 Bootloader 阶段也安全停车
#include "boot_uart.h"
#include "boot_ota.h"
#include "ota_meta.h"
#include "ota_flash.h"

// ============================================================
//  RobotBase OTA Bootloader
//
//   0x08000000  Bootloader (本工程，64KB)
//   0x08010000  Metadata A (64KB)
//   0x08020000  App Slot A (128KB)
//   0x08040000  App Slot B (128KB)
//   0x08060000  Metadata B (128KB)
//
//  启动逻辑：
//   1) 若 App 通过 RTC 请求进入 OTA，则先停在 Bootloader 收发升级帧；
//   2) 若有 pending 新槽：首次尝试置 attempts=1 并启动；
//      下一步复位若发现 App 已置 RTC CONFIRM，则正式切换 active；
//      否则视为试启动失败，自动回滚旧 active 槽。
//   3) 无 metadata 时尝试探测 Slot A/B（首次烧录 Bootloader+App 后的
//      自动建档），都无效则停在 OTA 等待升级。
// ============================================================

static void Boot_SafeGpio(void)
{
    GPIO_InitTypeDef g;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA |
                           RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOE, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_DOWN;

    g.GPIO_Pin = PWM_LEFT_CH1_PIN;
    GPIO_Init(PWM_LEFT_PORT, &g);
    GPIO_ResetBits(PWM_LEFT_PORT, PWM_LEFT_CH1_PIN);

    g.GPIO_Pin = PWM_RIGHT_CH2_PIN;
    GPIO_Init(PWM_RIGHT_CH2_PORT, &g);
    GPIO_ResetBits(PWM_RIGHT_CH2_PORT, PWM_RIGHT_CH2_PIN);

    g.GPIO_Pin = LEFT_DIR1_PIN;
    GPIO_Init(LEFT_DIR1_PORT, &g);
    GPIO_ResetBits(LEFT_DIR1_PORT, LEFT_DIR1_PIN);

    g.GPIO_Pin = LEFT_DIR2_PIN;
    GPIO_Init(LEFT_DIR2_PORT, &g);
    GPIO_ResetBits(LEFT_DIR2_PORT, LEFT_DIR2_PIN);

    g.GPIO_Pin = RIGHT_DIR1_PIN;
    GPIO_Init(RIGHT_DIR1_PORT, &g);
    GPIO_ResetBits(RIGHT_DIR1_PORT, RIGHT_DIR1_PIN);

    g.GPIO_Pin = RIGHT_DIR2_PIN;
    GPIO_Init(RIGHT_DIR2_PORT, &g);
    GPIO_ResetBits(RIGHT_DIR2_PORT, RIGHT_DIR2_PIN);
}

static void Boot_JumpToSlot(uint32_t slot)
{
    uint32_t addr;
    uint32_t size;
    uint32_t sp;
    uint32_t pc;
    uint32_t i;

    if (!OtaSlot_GetAddr(slot, &addr, &size)) {
        return;
    }
    if (!OtaMeta_ValidateVector(addr, size)) {
        BootDbg_Puts("[BOOT] invalid vector, refuse jump\r\n");
        return;
    }
    BootWdg_Refresh();

    sp = *(const volatile uint32_t *)addr;
    pc = *(const volatile uint32_t *)(addr + 4u);

    BootDbg_Puts("[BOOT] jump slot ");
    BootDbg_PutU32(slot);
    BootDbg_Puts(" @ ");
    BootDbg_PutHex32(addr);
    BootDbg_Puts("\r\n");
    Boot_DelayMs(10u);

    __disable_irq();
    // 清掉 Bootloader 配置的 USART2 接收中断使能，避免 App 复用 USART2
    // 做 DMA 接收时残留 RXNEIE 导致每字节进入中断却不清 RXNE。
    USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
    USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
    USART_ITConfig(USART2, USART_IT_IDLE, DISABLE);
    USART_Cmd(USART2, DISABLE);
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL  = 0u;
    for (i = 0u; i < 8u; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SCB->VTOR = addr;
    __DSB();
    __ISB();
    __set_MSP(sp);
    // 复位时 PRIMASK=0；Bootloader 前面禁用中断后必须恢复，否则 App 的
    // TIM6/USART 中断永远不会响应。
    __enable_irq();
    ((void (*)(void))pc)();
    for (;;) { __NOP(); }
}

static void Boot_PrintMeta(const OtaMeta_t *m)
{
    BootDbg_Puts("[BOOT] meta seq=");
    BootDbg_PutU32(m->seq);
    BootDbg_Puts(" active=");
    BootDbg_PutU32(m->active_slot);
    BootDbg_Puts(" pending=");
    BootDbg_PutU32(m->pending_slot);
    BootDbg_Puts(" attempts=");
    BootDbg_PutU32(m->boot_attempts);
    BootDbg_Puts(" verA=");
    BootDbg_PutU32(m->slot[0].version);
    BootDbg_Puts(" verB=");
    BootDbg_PutU32(m->slot[1].version);
    BootDbg_Puts("\r\n");
}

// 处理上一轮“试启动”的新槽：有 CONFIRM 且镜像有效则提升为 active，
// 否则视为试启动失败并回滚到旧 active。只在 boot_attempts > 0 时生效。
static void Boot_ResolveTrial(OtaMeta_t *m)
{
    uint32_t ps;

    if (m == 0 || m->pending_slot == m->active_slot || m->boot_attempts == 0u) {
        return;
    }
    ps = m->pending_slot;

    if (OtaRtc_TakeConfirmed() && OtaSlot_VerifyFlash(m, ps)) {
        OtaMeta_t next = *m;
        next.active_slot   = ps;
        next.pending_slot  = ps;
        next.boot_attempts = 0u;
        if (OtaMeta_Save(&next) == 0) {
            *m = next;
            BootDbg_Puts("[BOOT] new slot confirmed: ");
            BootDbg_PutU32(ps);
            BootDbg_Puts("\r\n");
            return;
        }
        BootDbg_Puts("[BOOT] promote save failed\r\n");
    }

    BootDbg_Puts("[BOOT] trial failed, rollback pending=");
    BootDbg_PutU32(ps);
    BootDbg_Puts("\r\n");
    if (ps <= OTA_SLOT_B) {
        m->slot[ps].valid = 0u;
    }
    m->pending_slot  = m->active_slot;
    m->boot_attempts = 0u;
    (void)OtaMeta_Save(m);
}

// 返回 1 表示没有任何有效 App，需要进入 OTA 等待；正常会直接跳转不返回
static uint8_t Boot_TryBootNormal(void)
{
    OtaMeta_t m;
    uint8_t   have;
    uint8_t   va;
    uint8_t   vb;

    have = OtaMeta_Load(&m);
    if (!have) {
        // 第一次烧录 Bootloader + App A/B 后没有 metadata：根据有效向量表自动建档
        OtaMeta_InitDefaults(&m);
        if (OtaSlot_ProbeRaw(OTA_SLOT_A, &m.slot[0])) {
            m.active_slot = OTA_SLOT_A;
            m.pending_slot = OTA_SLOT_A;
            m.boot_attempts = 0u;
            BootDbg_Puts("[BOOT] auto-provision slot A\r\n");
            if (OtaMeta_Save(&m) == 0) {
                have = 1u;
            }
        } else if (OtaSlot_ProbeRaw(OTA_SLOT_B, &m.slot[1])) {
            m.active_slot = OTA_SLOT_B;
            m.pending_slot = OTA_SLOT_B;
            m.boot_attempts = 0u;
            BootDbg_Puts("[BOOT] auto-provision slot B\r\n");
            if (OtaMeta_Save(&m) == 0) {
                have = 1u;
            }
        }
        if (!have) {
            BootDbg_Puts("[BOOT] no valid app image\r\n");
            return 1u;
        }
    }
    Boot_PrintMeta(&m);

    // 处理待确认的新槽（pending != active）
    if (m.pending_slot != m.active_slot) {
        uint32_t ps = m.pending_slot;
        if (m.boot_attempts == 0u) {
            // 首次尝试：验证镜像后记录 attempts=1 并启动
            if (OtaSlot_VerifyFlash(&m, ps)) {
                m.boot_attempts = 1u;
                OtaRtc_ClearHandshake();
                if (OtaMeta_Save(&m) == 0) {
                    BootDbg_Puts("[BOOT] trial new slot ");
                    BootDbg_PutU32(ps);
                    BootDbg_Puts("\r\n");
                    Boot_JumpToSlot(ps);
                }
            }
            // 镜像校验失败或 metadata 保存失败：放弃 pending，继续旧 active
            m.pending_slot = m.active_slot;
            m.boot_attempts = 0u;
            (void)OtaMeta_Save(&m);
        } else {
            // 上一轮试启动已运行过；有 CONFIRM 则提升，否则回滚旧 active
            Boot_ResolveTrial(&m);
        }
    }

    // 启动 active；若 active 损坏则尝试另一槽
    va = OtaSlot_VerifyFlash(&m, m.active_slot);
    if (va) {
        Boot_JumpToSlot(m.active_slot);
    }

    vb = (m.active_slot == OTA_SLOT_A)
       ? OtaSlot_VerifyFlash(&m, OTA_SLOT_B)
       : OtaSlot_VerifyFlash(&m, OTA_SLOT_A);
    if (vb) {
        uint32_t other = (m.active_slot == OTA_SLOT_A) ? OTA_SLOT_B : OTA_SLOT_A;
        m.active_slot = other;
        m.pending_slot = other;
        m.boot_attempts = 0u;
        (void)OtaMeta_Save(&m);
        BootDbg_Puts("[BOOT] active corrupt, switch to other slot\r\n");
        Boot_JumpToSlot(other);
    }

    BootDbg_Puts("[BOOT] both slots invalid\r\n");
    return 1u;
}

int main(void)
{
    uint8_t enter_requested;
    OtaMeta_t m;
    uint8_t have_app;

    BootWdg_Extend();
    Boot_SafeGpio();
    BootTime_Init();
    BootDbg_Init(115200u);
    BootUart_Init(115200u);
    OtaRtc_Init();

    BootDbg_Puts("\r\n===== RobotBase Bootloader v1 =====\r\n");

    enter_requested = OtaRtc_TakeBootRequest();
    have_app = OtaMeta_Load(&m);
    if (have_app) {
        // 若当前 App 正处在“新槽试启动”阶段且已稳定运行（RTC CONFIRM），
        // 必须在进入 OTA 会话前先提升 active；否则 Bootloader 会把正在
        // 运行的 pending 槽误当成空闲槽覆盖。
        Boot_ResolveTrial(&m);
        Boot_PrintMeta(&m);
    } else {
        BootDbg_Puts("[BOOT] no metadata yet\r\n");
    }

    if (enter_requested) {
        BootDbg_Puts("[BOOT] OTA requested by app\r\n");
        if (BootOta_Run(have_app)) {
            // 超时/ABORT 后回到正常启动流程
        }
    }

    for (;;) {
        if (Boot_TryBootNormal()) {
            BootDbg_Puts("[BOOT] waiting for firmware OTA...\r\n");
            BootOta_Run(0u);
        }
        // 正常情况下 Boot_TryBootNormal 会跳转，不会走到这里
        Boot_DelayMs(100u);
    }
}
