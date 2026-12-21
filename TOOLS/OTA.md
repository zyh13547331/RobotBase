# GD32 固件 OTA / Bootloader / A-B 双分区

> 复用现有 USART2（PA2/PA3，115200 8N1），不额外增加串口。
> Bootloader/协议源码：`BOOTLOADER/`、`SYSTEM/ota/`；X5 侧工具：`TOOLS/gd32_ota.py`。

## 1. Flash 布局（GD32F407VET6 512KB）

| 区域 | 地址 | 大小 | 扇区 | 说明 |
|---|---:|---:|---|---|
| Bootloader | `0x08000000` | 64KB | S0..S3 | 本次新增的引导/升级程序 |
| Metadata A | `0x08010000` | 64KB | S4 | 元数据槽 A（只用开头 64B） |
| App Slot A | `0x08020000` | 128KB | S5 | App A 镜像（独立链接地址） |
| App Slot B | `0x08040000` | 128KB | S6 | App B 镜像（独立链接地址） |
| Metadata B | `0x08060000` | 128KB | S7 | 元数据备份槽（只用开头 64B） |

`OtaMeta_t` 固定 64 字节，记录：`seq`、`active_slot`、`pending_slot`、
`boot_attempts`、两个槽各自的 `version/image_size/image_crc32/valid`，末尾
带 CRC32。Metadata A/B 交替写入，任何一次擦除/写入掉电都能从另一套恢复。

## 2. 工程与镜像

| Keil 工程 | 链接地址 | 输出 |
|---|---|---|
| `USER/Bootloader.uvprojx` | `0x08000000` | `OBJ_BOOT/Bootloader.hex`（约 19KB） |
| `USER/Template.uvprojx` | `0x08020000` | `OBJ_A/Template.hex`（App A） |
| `USER/App_B.uvprojx` | `0x08040000` | `OBJ_B/Template_B.hex`（App B） |

App A/B 源码相同，只是链接地址与 `APP_IMAGE_SLOT` / `VECT_TAB_OFFSET_OVERRIDE`
宏不同；`system_stm32f4xx.c` 会据此设置 `SCB->VTOR`。

命令行构建（WSL 可调用 Windows Keil）：

```bash
"/mnt/d/Keil5/UV4/UV4.exe" -r USER/Bootloader.uvprojx -j0 -o build_boot.log
"/mnt/d/Keil5/UV4/UV4.exe" -r USER/Template.uvprojx   -j0 -o build_a.log
"/mnt/d/Keil5/UV4/UV4.exe" -r USER/App_B.uvprojx      -j0 -o build_b.log
```

首次从旧版单镜像迁移必须重新烧录 Bootloader + App A：

1. 烧 `OBJ_BOOT/Bootloader.hex` 到 `0x08000000`（必须先烧，会擦掉旧 App）；
2. 烧 `OBJ_A/Template.hex` 到 `0x08020000`（App A）；
3. 上电 Bootloader 检测到没有 Metadata，会自动把 Slot A 探测建档并启动；
4. 后续现场升级只需要 X5 通过串口发新镜像，不再需要 ST-Link/Keil。

### Keil 一键下载（LOAD）步骤

Bootloader 和 App 是两个独立工程，**一键下载只会烧当前打开的工程**：

1. 打开 `USER/Bootloader.uvprojx`，直接点 Keil 的 **LOAD / 按 F8**
   → 烧录 `Bootloader.hex` 到 `0x08000000`；
2. 再打开 `USER/Template.uvprojx`，同样点 **LOAD / 按 F8**
   → 烧录 `Template.hex`（App A）到 `0x08020000`；
3. 复位/重新上电，USART1 应看到 `===== RobotBase Bootloader v1 =====`。

`USER/Bootloader.uvoptx` / `USER/App_B.uvoptx` 已复用 `Template.uvoptx`
的 ST-Link 配置。若 Keil 提示找不到仿真器，检查：
`魔术棒 → Debug` 选 “ST-Link Debugger” → Settings 能识别；
`Utilities → Settings → Flash Download` 选中 `GD32F4xx_512KB` 且擦除方式选
**Erase Sectors**（不要选 Erase Full Chip，否则刷 App A 会把 Bootloader 擦掉）。

## 3. 升级流程（X5 侧）

运行前必须在 X5 上停掉 ROS 整机栈（释放 `/dev/ttyS1`）：

```bash
# 板上（或接串口的测试机）
python3 TOOLS/gd32_ota.py --port /dev/ttyS1 --query
python3 TOOLS/gd32_ota.py --port /dev/ttyS1 \
    --image OBJ_A/Template.hex --version 20261221
```

脚本会：
1. 向当前 App 发 `ENTER`，App 先锁存急停并安全停车，再回 ACK 并复位；
2. 等 Bootloader 就绪，`QUERY` 当前 `active_slot/version`；
3. 自动选另一个槽为目标，校验镜像链接地址是否与目标槽匹配；
4. `BEGIN` 擦除目标槽 → `DATA` 128B/块带 ACK/重试 → `END` 校验 CRC32
   并写 Metadata `pending`；
5. `ACTIVATE` 复位；Bootloader 首次尝试新槽（`boot_attempts=1`）；
6. App 启动并稳定运行 5 秒后在 RTC 后备寄存器置 `CONFIRM`；下次复位时
   Bootloader 正式把 `pending` 提升为 `active`（若 App 带 `CONFIRM` 再次
   请求 OTA，Bootloader 会先完成提升再进入升级会话）；
7. 如果新 App 在 5 秒内崩溃/看门狗复位（没有 CONFIRM），Bootloader 自动
   把 `pending` 槽标为失效并回滚旧 `active` 槽；
8. 主机工具在首次看到新 App 后还会等待 6 秒再次 `QUERY`，确认没有崩溃
   回滚才报告成功；任何中途失败都会发 `ABORT` 释放 Bootloader 会话。

> 看门狗：App 启用的是 1s IWDG，软件复位后可能仍在运行；Bootloader 启动
> 时会把 IWDG 超时拉长到约 26s，并在擦写/会话循环中持续喂狗，进入 App 后
> `Watchdog_Init()` 会恢复 1s 配置。

> App A/B 镜像必须匹配目标槽：A 镜像只能写 A，B 镜像只能写 B。脚本会通过
> 镜像起始地址/复位向量自动识别并拒绝不匹配的镜像。

## 4. 协议

复用 `AA 55 | len | type | payload | crc16(LE) | BB` 帧包络：

| type | 方向 | 说明 |
|---|---|---|
| `0x10` OTA_CTRL | X5 -> GD32 | `ENTER/QUERY/BEGIN/DATA/END/ACTIVATE/ABORT` |
| `0x12` OTA_UP | GD32 -> X5 | `op/status/offset/value`，固定 17 字节 |

- `BEGIN` payload：`op(1) + version(4) + size(4) + crc32(4) + target_slot(1)`
- `DATA` payload：`op(1) + offset(4) + data(1..128)`
- `OTA_UP` payload：`op(1) + status(1) + offset(4) + value(4)`

状态码：`0 OK / 1 BAD_CMD / 2 BAD_ARG / 3 FLASH_ERR / 4 CRC_ERR /
5 NO_SESSION / 6 BAD_OFFSET / 7 TOO_LARGE / 8 BUSY`。

App 侧只处理 `ENTER`（停车 + 置 RTC 请求 + 复位）和 `QUERY`（返回当前槽/
版本）；真正的擦写全部在 Bootloader 中进行，App 不写 Flash。

## 5. 离线测试

```bash
python3 TOOLS/test_rdk_x5_protocol.py -q   # 原有底盘协议 34 项
python3 TOOLS/test_gd32_ota.py             # OTA 帧/解析器/HEX 镜像解析
```
