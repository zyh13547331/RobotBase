#ifndef __BOOT_OTA_H
#define __BOOT_OTA_H

#include <stdint.h>

// 进入 Bootloader OTA 会话循环。
// 返回 1 = 应该退出 Bootloader 去启动当前有效 App（超时/ABORT）；
// 正常 ACTIVATE 会直接复位不返回；无有效 App 时会一直等待。
uint8_t BootOta_Run(uint8_t has_valid_app);

#endif /* __BOOT_OTA_H */
