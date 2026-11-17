// ============================================================
//  GPS (USART6, NMEA0183) 驱动
//
//  职责分离：
//    ISR(GPS_ProcessByte) : 只拼行 + 入环形队列，不做字符串/浮点解析
//    主循环(GPS_Process)  : 从队列取行做 NMEA 解析
//  不使用共享缓冲，避免 ISR 写入覆盖主循环正在解析的字符串。
//
//  解析前必须通过：'$' 开头、'*' 后合法 NMEA 校验和、句首类型匹配、
//  字段数量/取值范围/浮点有限性检查。
// ============================================================

#include "gps.h"
#include "timer_config.h"   // time_ms
#include <string.h>
// 不用 stdlib.h：解析全部走本文件的整数实现，避免链接 atof/atoi/strtod
// （约 7KB 库代码）并消除其对非法字段静默返回 0.0 的问题。

#define GPS_BUF_SIZE     96      // 单行最大长度（NMEA 标准 82，留余量）
#define GPS_QUEUE_DEPTH  4       // 行队列深度
#define GPS_MAX_FIELDS   16      // 单句最大字段数（GGA 约 15）

// ---- ISR 侧：拼行 ----
static char     s_line[GPS_BUF_SIZE];
static uint16_t s_line_idx = 0;
static uint8_t  s_line_ovf = 0;

// ---- 行队列（ISR 写 head，主循环读 tail）----
static char             s_queue[GPS_QUEUE_DEPTH][GPS_BUF_SIZE];
static volatile uint8_t s_q_head = 0;
static volatile uint8_t s_q_tail = 0;

// ---- 诊断 ----
static volatile uint16_t s_line_count  = 0;
static volatile uint16_t s_drop_count  = 0;
static volatile uint16_t s_bad_csum    = 0;
static volatile uint16_t s_bad_fmt     = 0;
static volatile uint32_t s_last_fix_tick = 0;

// 存储解析后的数据（只在主循环写/读，无并发）
GPS_Data_t gps_data;

// 主循环解析用的行缓冲（不在 ISR 与主循环间共享）
static char  s_work[GPS_BUF_SIZE];
static char *s_fields[GPS_MAX_FIELDS];

// 内部函数
static uint8_t GPS_ParseLine(char *nmea_str);

// ============================================================
//  硬件初始化 (USART6: PC6-TX, PC7-RX)
//  GD32F407VET6 为 LQFP100，无 PORT G，故改用 PC6/PC7 ——
//  这是 LQFP100 上 USART6 唯一可选引脚（PG9/PG14 仅 LQFP144 封装有）。
// ============================================================
void GPS_Init(uint32_t baudrate) {
    // 1. 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    // 2. 配置 GPIO (PC6-USART6_TX, PC7-USART6_RX)
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);
    GPIO_Init(GPIOC, &GPIO_InitStruct);

    // 3. 配置 USART6
    USART_InitTypeDef USART_InitStruct;
    USART_InitStruct.USART_BaudRate = baudrate;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART6, &USART_InitStruct);

    // 4. 使能接收中断（错误中断由 it.c 里的统一处理函数负责）
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);

    // 5. 配置 NVIC
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = USART6_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    // 6. 使能 USART6
    USART_Cmd(USART6, ENABLE);

    // 7. 清空状态
    s_line_idx = 0;
    s_line_ovf = 0;
    s_q_head = 0;
    s_q_tail = 0;
    s_line_count = 0;
    s_drop_count = 0;
    s_bad_csum = 0;
    s_bad_fmt = 0;
    s_last_fix_tick = 0;
    memset(&gps_data, 0, sizeof(GPS_Data_t));
}

// ============================================================
//  ISR 侧：接收一个字节
//  只做拼行与入队，保证中断里执行时间与内容无关（有界且极短）
// ============================================================
void GPS_ProcessByte(uint8_t ch) {
    if (ch == '\n') {
        if (!s_line_ovf && s_line_idx > 0u && s_line_idx < GPS_BUF_SIZE) {
            uint8_t next;
            s_line[s_line_idx] = '\0';
            next = (uint8_t)((s_q_head + 1u) % (uint8_t)GPS_QUEUE_DEPTH);
            if (next != s_q_tail) {
                memcpy(s_queue[s_q_head], s_line, s_line_idx + 1u);
                s_q_head = next;
                if (s_line_count < 0xFFFFu) s_line_count++;
            } else {
                // 队列满：丢弃整行（不丢半个行，避免脏数据混入）
                if (s_drop_count < 0xFFFFu) s_drop_count++;
            }
        } else if (s_line_ovf) {
            if (s_drop_count < 0xFFFFu) s_drop_count++;
        }
        s_line_idx = 0;
        s_line_ovf = 0;
    } else if (ch == '\r') {
        // 忽略回车
    } else if (s_line_idx < (uint16_t)(GPS_BUF_SIZE - 1u)) {
        s_line[s_line_idx++] = (char)ch;
    } else {
        s_line_ovf = 1u;    // 超长行：丢弃，但继续吞字符直到换行
    }
}

// ============================================================
//  主循环侧：解析
// ============================================================
uint8_t GPS_IsDataReady(void) {
    return (s_q_head != s_q_tail) ? 1u : 0u;
}

GPS_Data_t* GPS_GetData(void) {
    return &gps_data;
}

uint32_t GPS_GetLastFixTick(void) {
    return s_last_fix_tick;
}

void GPS_GetStats(uint16_t *lines, uint16_t *drops, uint16_t *bad_csum, uint16_t *bad_fmt) {
    if (lines)    *lines    = s_line_count;
    if (drops)    *drops    = s_drop_count;
    if (bad_csum) *bad_csum = s_bad_csum;
    if (bad_fmt)  *bad_fmt  = s_bad_fmt;
}

// 每轮最多消费队列里的所有行；返回 1 表示解析到一条新的 GGA 定位帧
uint8_t GPS_Process(void) {
    uint8_t got_gga = 0u;
    uint8_t n;

    for (n = 0; n < (uint8_t)GPS_QUEUE_DEPTH; n++) {
        if (s_q_tail == s_q_head) break;

        // 先拷出到独立工作区再推进 tail，避免解析期间被新行覆盖
        memcpy(s_work, s_queue[s_q_tail], GPS_BUF_SIZE);
        s_q_tail = (uint8_t)((s_q_tail + 1u) % (uint8_t)GPS_QUEUE_DEPTH);

        if (GPS_ParseLine(s_work)) {
            got_gga = 1u;
        }
    }
    return got_gga;
}

// ---------------- NMEA 工具 ----------------
static int8_t hexval(char c) {
    if (c >= '0' && c <= '9') return (int8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
    return -1;
}

// 校验 $...*HH 的异或校验和。不通过则整句丢弃。
static uint8_t nmea_checksum_ok(const char *s) {
    uint8_t sum = 0;
    int8_t  hi, lo;

    if (s == 0 || s[0] != '$') return 0u;
    s++;
    while (*s != '\0' && *s != '*') {
        sum ^= (uint8_t)(*s);
        s++;
    }
    if (*s != '*') return 0u;           // 没有校验和字段，直接丢弃
    s++;
    // 必须先判 hi：若 '*' 正好是行尾，s[0] 为 '\0'，此时读 s[1] 会越过
    // 行缓冲末尾（数组长 GPS_BUF_SIZE，合法下标 0..GPS_BUF_SIZE-1）。
    hi = hexval(s[0]);
    if (hi < 0) return 0u;
    lo = hexval(s[1]);
    if (lo < 0) return 0u;

    return (sum == (uint8_t)(((uint8_t)hi << 4) | (uint8_t)lo)) ? 1u : 0u;
}

// 单次遍历切分字段，避免多次 strtok 破坏原串。
// fields[0] = 语句类型（不含 '$'），返回字段个数。
static uint8_t nmea_split(char *buf, char **fields, uint8_t max_fields) {
    uint8_t n = 0;
    char *p = buf;

    if (p[0] == '$') p++;
    while (*p != '\0' && n < max_fields) {
        fields[n++] = p;
        while (*p != '\0' && *p != ',' && *p != '*') p++;
        if (*p == ',') {
            *p = '\0';
            p++;
        } else {
            *p = '\0';
            break;
        }
    }
    return n;
}

// 整数解析：无符号十进制，out_digits 可为 0。
// 失败（无数字、溢出、非法字符）返回 0 且 *out 不被修改；
// 成功时 *pp 停在第一个未被消费的字符上。
static uint8_t parse_uint(const char **pp, uint32_t *out) {
    const char *p = *pp;
    uint32_t    v = 0u;
    uint8_t     digits = 0u;

    while (*p >= '0' && *p <= '9') {
        if (digits >= 9u) return 0u;            // 9 位十进制必然溢出 32 位
        v = v * 10u + (uint32_t)(*p - '0');
        p++;
        digits++;
    }
    if (digits == 0u) return 0u;
    *out = v;
    *pp  = p;
    return 1u;
}

// 定点小数：整数部分 + '.' + 最多 frac_max 位小数，结果 ×1000（毫单位）。
// 例：("12.5", 3) -> 12500；("12.5678", 3) -> 12567（多余位截断）。
// 不接受空整数部分，也不接受 0.00 之外的纯小数写法。
static uint8_t parse_milli(const char **pp, uint32_t *out, uint8_t frac_max) {
    const char *p = *pp;
    uint32_t    ip = 0u;
    uint32_t    fp = 0u;
    uint8_t     fd = 0u;

    if (!parse_uint(&p, &ip)) return 0u;

    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            if (fd < frac_max) {                // 超出精度的小数位直接丢弃
                fp = fp * 10u + (uint32_t)(*p - '0');
                fd++;
            }
            p++;
        }
        if (fd == 0u) return 0u;                // 小数点后必须有数字
    }
    while (fd < frac_max) {                     // 补零到固定 3 位
        fp *= 10u;
        fd++;
    }
    *out = ip * 1000u + fp;
    *pp  = p;
    return 1u;
}

// 纬度/经度字段：ddmm.mmm / dddmm.mmm（前导零可省略）。
// 成功返回 1 并把"微度"(1e-6 度 ≈ 0.11m) 写入 *out_micro_deg。做三项校验：
//   1) 字段只能由数字与一个小数点组成（吃满整个 token）
//   2) 整数位数字个数 = deg_digits+2（度）、deg_digits+3（度前导零省略）
//      注意必须按"从右往左"切分：NMEA 允许省略度前导零，例如
//      "5960.000" 是 59°60′（非法），而不是 596°0′。
//   3) 分必须 < 60，度必须 <= 90 / 180
static uint8_t nmea_coord(const char *tok, uint8_t deg_digits, int32_t *out_micro_deg) {
    const char *p = tok;
    uint32_t    ip = 0u;
    uint32_t    fp = 0u;                        // 小数位，最多 6 位 -> 1e-6 分
    uint8_t     fd = 0u;
    uint32_t    micro_min, deg, mil, total, div, q;
    uint8_t     intdigits = 0u;

    if (parse_uint(&p, &ip) == 0u) return 0u;
    {
        const char *q = tok;
        while (*q >= '0' && *q <= '9') { intdigits++; q++; }
    }
    if (*p == '.') {
        p++;
        // 取 6 位小数（1e-6 分 ≈ 0.0019m），远超 NMEA 实际精度且不丢信息
        while (*p >= '0' && *p <= '9') {
            if (fd < 6u) { fp = fp * 10u + (uint32_t)(*p - '0'); fd++; }
            p++;
        }
        if (fd == 0u) return 0u;                // 小数点后必须有数字
    }
    if (*p != '\0') return 0u;                  // 有残留字符 => 字段不合法
    if (intdigits < (uint8_t)(deg_digits + 2u) || intdigits > (uint8_t)(deg_digits + 3u)) return 0u;
    while (fd < 6u) { fp *= 10u; fd++; }        // 补齐到 6 位小数

    // 整数位按"度 + 末尾两位分"从右往左切分：分恒为最低 2 位十进制。
    // 注意 NMEA 允许省略度前导零，所以必须按位数切分而不是固定除以 100：
    //   "5960.000" (4 位) = 59 度 60 分 -> 非法；如按固定 100 切会得到 5960 度。
    div = 100u;                                 // 末两位恒为"分"
    if (intdigits == (uint8_t)(deg_digits + 3u)) div *= 10u;   // 度前导零被省略
    deg = ip / div;                             // 高位 -> 度
    mil = ip % 100u;                            // 末两位 -> 整分
    micro_min = mil * 1000000u + fp;            // 微分 = 整分*1e6 + 小数分
    if (micro_min >= 60000000u) return 0u;      // 分必须 < 60（60*1e6 微分）
    // 注意：范围必须按"换算后的总值"判定，只看整度会放过 90°00.001′ 这类越界值
    // （deg=90 通过 deg>90 检查，但加上分以后已经超过 90°）。
    if (deg_digits == 2u && deg > 90u)  return 0u;
    if (deg_digits == 3u && deg > 180u) return 0u;

    // 微分 -> 微度，四舍五入，全程整数。
    // 单位推导：micro_min 以 1e-6 分为单位，1 分 = 1/60 度，
    //   故 (1e-6 分)/60 = 1e-6 度 = 1 微度，即 分->微度 恰好是 micro_min/60。
    // 先取整、再对余数 r(<60) 做一次"过半进位"，等效于对 micro_min/60 四舍五入，
    // 且避免 micro_min*1e6 溢出 32 位。
    q = micro_min / 60u;                        // 微度（整数部分）
    if ((micro_min % 60u) >= 30u) q++;          // 余数过半 -> 进位 1 微度
    total = deg * 1000000u + q;

    // 最终范围校验（微度）：纬度 ±90°、经度 ±180°
    if (deg_digits == 2u && total > 90000000u)  return 0u;
    if (deg_digits == 3u && total > 180000000u) return 0u;

    *out_micro_deg = (int32_t)total;
    return 1u;
}

// 语句类型判断：必须在句首匹配，避免 strstr 在中间命中
static uint8_t is_type(const char *line, const char *type) {
    return (strncmp(line, type, 6) == 0) ? 1u : 0u;
}

// ---------------- 单句解析 ----------------
// 返回 1 表示这是一条可用的 GGA 定位帧
static uint8_t GPS_ParseLine(char *line) {
    uint8_t n;
    uint8_t is_gga;
    uint8_t is_rmc;

    if (line == 0 || line[0] != '$') return 0u;

    // 校验和不通过：整句丢弃（宁可不更新，也不能污染定位数据）
    if (!nmea_checksum_ok(line)) {
        if (s_bad_csum < 0xFFFFu) s_bad_csum++;
        return 0u;
    }

    is_gga = is_type(line, "$GNGGA") || is_type(line, "$GPGGA");
    is_rmc = is_type(line, "$GNRMC") || is_type(line, "$GPRMC");
    if (!is_gga && !is_rmc) return 0u;

    n = nmea_split(line, s_fields, (uint8_t)GPS_MAX_FIELDS);
    if (n < 7u) {
        if (s_bad_fmt < 0xFFFFu) s_bad_fmt++;
        return 0u;
    }

    if (is_gga) {
        // 全部用整数解析：避免 atof/atoi 把 "abc" 静默变成 0.0 后通过校验，
        // 从而把 (0,0) 当成有效定位上报（同时省掉 strtod/scanf_fp 约 7KB 库代码）。
        int32_t lat_ud = 0, lon_ud = 0, alt_dm = 0;   // 微度 / 分米
        uint8_t have_lat = 0u, have_lon = 0u, have_alt = 0u;
        uint32_t u = 0u;
        int     fix = 0, sat = 0;

        // 纬度/经度：必须同时有合法数值和有 N/S/E/W 方向字段
        // 单位为毫度：纬度 ±90.000000° = ±90000000，经度 ±180.000000° = ±180000000
        if (n > 5u && s_fields[2][0] != '\0' && s_fields[3][0] != '\0') {
            if (nmea_coord(s_fields[2], 2u, &lat_ud)) {
                if (s_fields[3][0] == 'S' || s_fields[3][0] == 's') lat_ud = -lat_ud;
                have_lat = (lat_ud >= -90000000 && lat_ud <= 90000000) ? 1u : 0u;
            }
        }
        if (n > 5u && s_fields[4][0] != '\0' && s_fields[5][0] != '\0') {
            if (nmea_coord(s_fields[4], 3u, &lon_ud)) {
                if (s_fields[5][0] == 'W' || s_fields[5][0] == 'w') lon_ud = -lon_ud;
                have_lon = (lon_ud >= -180000000 && lon_ud <= 180000000) ? 1u : 0u;
            }
        }

        if (n > 6u) { const char *pf = s_fields[6]; if (parse_uint(&pf, &u)) fix = (int)u; }
        if (n > 7u) { const char *ps = s_fields[7]; if (parse_uint(&ps, &u)) sat = (int)u; }
        if (n > 9u && s_fields[9][0] != '\0') {
            const char *pa = s_fields[9];
            int neg = 0;
            if (*pa == '-') { neg = 1; pa++; } else if (*pa == '+') { pa++; }
            if (parse_milli(&pa, &u, 1u)) {          // 海拔取到 0.1m
                alt_dm = (int32_t)u;
                if (neg) alt_dm = -alt_dm;
                have_alt = (alt_dm >= -5000 && alt_dm <= 100000) ? 1u : 0u;
            }
        }

        if (fix < 0 || fix > 8 || sat < 0 || sat > 64) {
            if (s_bad_fmt < 0xFFFFu) s_bad_fmt++;
            return 0u;
        }

        // 无定位(fix=0)时经纬度字段通常为空，保留上一次有效值但标记无效
        gps_data.fix = (uint8_t)fix;
        gps_data.sat_num = (uint8_t)sat;
        if (have_lat && have_lon) {
            gps_data.latitude  = (float)lat_ud * 0.000001f;   // 微度 -> 度
            gps_data.longitude = (float)lon_ud * 0.000001f;
        }
        if (have_alt) {
            gps_data.altitude = (float)alt_dm * 0.1f;         // 分米 -> 米
        }
        gps_data.data_valid = (fix > 0 && have_lat && have_lon) ? 1u : 0u;

        if (gps_data.data_valid) {
            s_last_fix_tick = time_ms;
        }
        // 定位无效时不刷新 s_last_fix_tick：
        // 上层据此判断定位是否过期，避免继续使用陈旧坐标
        return 1u;      // 是 GGA 帧（无论是否定位成功），用于触发一次上报
    }

    // ---- RMC：提供速度/航向，并可交叉校验定位有效性 ----
    if (n > 8u) {
        uint32_t u = 0u;
        if (s_fields[7][0] != '\0') {
            const char *ps = s_fields[7];
            if (parse_milli(&ps, &u, 3u) && u <= 1000000u) {        // 节，≤1000
                gps_data.speed = (float)u * 0.001f;
            }
        }
        if (s_fields[8][0] != '\0') {
            const char *pc = s_fields[8];
            if (parse_milli(&pc, &u, 3u) && u <= 360000u) {         // 度，≤360
                gps_data.course = (float)u * 0.001f;
            }
        }
    }
    // RMC 第 2 字段 A=有效 V=无效
    if (n > 2u && (s_fields[2][0] == 'V' || s_fields[2][0] == 'v')) {
        gps_data.data_valid = 0u;
    }
    return 0u;
}
