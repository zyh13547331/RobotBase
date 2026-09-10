// ============================================================
//  GPS (USART6, NMEA0183) 驱动
//
//  职责分离（不能混）：
//    ISR(GPS_ProcessByte)  : 只拼行 + 入环形队列，不做字符串/浮点解析
//    主循环(GPS_Process)   : 从队列取行做 NMEA 解析
//  旧实现 ISR 与主循环共用一个 gps_rx_buf，主循环 strtok/atof 时
//  下一行会直接覆盖正在解析的字符串 —— 现已改为队列交接。
//
//  解析前必须通过的校验：
//    1. '$' 开头
//    2. '*' 后有合法 NMEA 异或校验和（否则整句丢弃）
//    3. 语句类型必须在句首匹配（不再用 strstr，避免中间命中）
//    4. 字段数量/字段值范围/浮点有限性
// ============================================================

#include "gps.h"
#include "timer_config.h"   // time_ms
#include <string.h>
#include <stdlib.h>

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
//  硬件初始化 (USART6: PG9-RX, PG14-TX)
// ============================================================
void GPS_Init(uint32_t baudrate) {
    // 1. 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

    // 2. 配置 GPIO (PG9-RX, PG14-TX)
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(GPIOG, GPIO_PinSource9, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOG, GPIO_PinSource14, GPIO_AF_USART6);
    GPIO_Init(GPIOG, &GPIO_InitStruct);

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
    hi = hexval(s[0]);
    lo = hexval(s[1]);
    if (hi < 0 || lo < 0) return 0u;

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

// 浮点有限性与范围检查：拒绝 NaN/Inf/离谱值
static uint8_t float_ok(float v, float lo, float hi) {
    if (v != v) return 0u;              // NaN
    if (v < lo || v > hi) return 0u;
    return 1u;
}

// NMEA ddmm.mmmm -> 十进制度
static float nmea_to_deg(const char *tok) {
    float v = (float)atof(tok);
    int   d = (int)(v / 100.0f);
    return (float)d + (v - (float)d * 100.0f) / 60.0f;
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
        float lat = 0.0f, lon = 0.0f, alt = 0.0f;
        uint8_t have_lat = 0u, have_lon = 0u;
        int   fix = 0, sat = 0;

        // 纬度/经度：必须同时有数值和有 N/S/E/W 方向字段
        if (n > 5u && s_fields[2][0] != '\0' && s_fields[3][0] != '\0') {
            lat = nmea_to_deg(s_fields[2]);
            if (s_fields[3][0] == 'S' || s_fields[3][0] == 's') lat = -lat;
            have_lat = float_ok(lat, -90.0f, 90.0f);
        }
        if (n > 5u && s_fields[4][0] != '\0' && s_fields[5][0] != '\0') {
            lon = nmea_to_deg(s_fields[4]);
            if (s_fields[5][0] == 'W' || s_fields[5][0] == 'w') lon = -lon;
            have_lon = float_ok(lon, -180.0f, 180.0f);
        }

        if (n > 6u && s_fields[6][0] != '\0') fix = atoi(s_fields[6]);
        if (n > 7u && s_fields[7][0] != '\0') sat = atoi(s_fields[7]);
        if (n > 9u && s_fields[9][0] != '\0') alt = (float)atof(s_fields[9]);

        if (fix < 0 || fix > 8 || sat < 0 || sat > 64) {
            if (s_bad_fmt < 0xFFFFu) s_bad_fmt++;
            return 0u;
        }

        // 无定位(fix=0)时经纬度字段通常为空，保留上一次有效值但标记无效
        gps_data.fix = (uint8_t)fix;
        gps_data.sat_num = (uint8_t)sat;
        if (have_lat && have_lon) {
            gps_data.latitude = lat;
            gps_data.longitude = lon;
        }
        if (float_ok(alt, -500.0f, 10000.0f)) {
            gps_data.altitude = alt;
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
        if (s_fields[7][0] != '\0') {
            float spd = (float)atof(s_fields[7]);
            if (float_ok(spd, 0.0f, 1000.0f)) gps_data.speed = spd;
        }
        if (s_fields[8][0] != '\0') {
            float crs = (float)atof(s_fields[8]);
            if (float_ok(crs, 0.0f, 360.0f)) gps_data.course = crs;
        }
    }
    // RMC 第 2 字段 A=有效 V=无效
    if (n > 2u && (s_fields[2][0] == 'V' || s_fields[2][0] == 'v')) {
        gps_data.data_valid = 0u;
    }
    return 0u;
}
