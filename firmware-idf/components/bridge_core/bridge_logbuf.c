/*
 * bridge_logbuf.c —— 常驻 RAM 日志环实现，见头文件注释。
 */
#include "bridge_logbuf.h"

#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define RING_BYTES  (4 * 1024)
#define LOGBUF_LINE_MAX  160

/* 单生产者（任意任务，锁串行化）/ 单读者（HTTP handler） */
static char     s_ring[RING_BYTES];
static uint32_t s_head;      /* 最老字节 */
static uint32_t s_used;

/* 行缓冲放静态区：钩子可能跑在 2KB 栈的小任务里 */
static char s_line[LOGBUF_LINE_MAX + 1];

static SemaphoreHandle_t s_lock;
static vprintf_like_t    s_prev;

static void ring_put(const char *buf, uint32_t n)
{
    if (n > RING_BYTES) {           /* 单行超环容量：只留尾部 */
        buf += n - RING_BYTES;
        n = RING_BYTES;
    }
    uint32_t space = RING_BYTES - s_used;
    if (n > space) {                /* 丢最老的 n-space 字节 */
        uint32_t drop = n - space;
        s_head = (s_head + drop) % RING_BYTES;
        s_used -= drop;
    }
    uint32_t tail = (s_head + s_used) % RING_BYTES;
    uint32_t first = RING_BYTES - tail;
    if (first > n) first = n;
    memcpy(&s_ring[tail], buf, first);
    if (n > first) memcpy(&s_ring[0], buf + first, n - first);
    s_used += n;
}

/* 包住原 vprintf：console 行为完全不变，额外留一份到 RAM 环 */
static int logbuf_vprintf(const char *fmt, va_list ap)
{
    int ret = 0;

    if (s_prev) {
        va_list cp;
        va_copy(cp, ap);
        ret = s_prev(fmt, cp);
        va_end(cp);
    }

    if (!s_lock) return ret;
    /* 取不到锁直接丢弃：不能因为诊断缓冲拖住主路径 */
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) return ret;

    int n = vsnprintf(s_line, sizeof(s_line), fmt, ap);
    if (n > 0) {
        if (n > LOGBUF_LINE_MAX) n = LOGBUF_LINE_MAX;
        ring_put(s_line, (uint32_t)n);
    }

    xSemaphoreGive(s_lock);
    return ret;
}

void bridge_logbuf_init(void)
{
    if (s_lock) return;

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return;

    s_head = 0;
    s_used = 0;
    s_prev = esp_log_set_vprintf(logbuf_vprintf);
}

size_t bridge_logbuf_snapshot(char *out, size_t cap)
{
    if (!out || cap == 0) return 0;
    out[0] = '\0';
    if (!s_lock) return 0;

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) return 0;

    uint32_t n = (s_used < cap - 1) ? s_used : (uint32_t)(cap - 1);
    uint32_t skip = s_used - n;    /* 只取最近的 n 字节 */
    uint32_t start = (s_head + skip) % RING_BYTES;
    uint32_t first = RING_BYTES - start;
    if (first > n) first = n;
    memcpy(out, &s_ring[start], first);
    if (n > first) memcpy(out + first, &s_ring[0], n - first);
    out[n] = '\0';

    xSemaphoreGive(s_lock);
    return n;
}
