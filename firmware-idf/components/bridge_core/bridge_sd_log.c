/*
 * bridge_sd_log.c —— SD 黑匣子实现
 *
 * 设计取舍：
 *   - 日志调用点只做格式化 + 入环形缓冲，绝不做文件 I/O：
 *     ESP_LOG 会被任意任务调用，而 fwrite/fsync 的 FATFS+SDSPI 调用链
 *     需要 1~2KB 栈，像 ser_stats（2KB 栈）这种小任务会被直接打爆。
 *   - 落盘交给独立任务（prio 3）：启动期日志密集时能及时排空缓冲，
 *     又不会抢占串口桥任务（串口桥优先级最高）；空闲时休眠不轮询。
 *   - 每行 fflush + fsync：FATFS 只有 f_sync 才更新目录项大小，
 *     少了 fsync 崩溃后文件在 PC 上显示 0 字节。
 *   - 缓冲满即丢：绝不因为写盘阻塞串口桥。
 *   - 失败一律静默：黑匣子是附加能力，不能影响主功能。
 */
#include "bridge_sd_log.h"
#include "app_version.h"

#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>

#define TAG "sdlog"

#define LOG_MAX_BYTES   (1024 * 1024)
#define PATH_LEN        64
#define SDLOG_LINE_MAX   255

#define RING_BYTES      (4 * 1024)      /* 启动期约 80 行日志，4KB 够用 */
#define CHUNK_BYTES     512             /* 写盘任务一次搬运的字节数 */
#define WRITER_PRIO     3
#define WRITER_STACK    3584

static FILE             *s_fp;
static SemaphoreHandle_t s_lock;         /* 保护格式化缓冲 + 环形缓冲 */
static TaskHandle_t      s_task;
static vprintf_like_t    s_prev_vprintf;
static char              s_path[PATH_LEN];
static volatile bool     s_active;
static volatile bool     s_stop;
static uint32_t          s_bytes;
static uint32_t          s_dropped;

/* 环形缓冲：单生产者（任意任务，经 s_lock 串行化）/ 单消费者（写盘任务） */
static char     s_ring[RING_BYTES];
static uint32_t s_head;
static uint32_t s_tail;
static uint32_t s_used;

/* 行缓冲放静态区而不是调用者栈上：钩子可能跑在 2KB 栈的小任务里 */
static char s_line[SDLOG_LINE_MAX + 1];
static char s_chunk[CHUNK_BYTES];        /* 写盘任务专用 */

/* 以下 ring_* 均要求调用者持有 s_lock */
static void ring_put(const char *buf, uint32_t n)
{
    uint32_t first = RING_BYTES - s_head;
    if (first > n) first = n;
    memcpy(&s_ring[s_head], buf, first);
    if (n > first) memcpy(&s_ring[0], buf + first, n - first);
    s_head = (s_head + n) % RING_BYTES;
    s_used += n;
}

static uint32_t ring_get(char *buf, uint32_t cap)
{
    uint32_t n = (s_used < cap) ? s_used : cap;
    uint32_t first = RING_BYTES - s_tail;
    if (first > n) first = n;
    memcpy(buf, &s_ring[s_tail], first);
    if (n > first) memcpy(buf + first, &s_ring[0], n - first);
    s_tail = (s_tail + n) % RING_BYTES;
    s_used -= n;
    return n;
}

static void rotate_files(void)
{
    char bak[PATH_LEN + 4];
    snprintf(bak, sizeof(bak), "%s.1", s_path);
    remove(bak);                    /* FATFS 的 rename 不覆盖已有文件 */
    rename(s_path, bak);
}

/* 仅写盘任务调用 */
static void rotate(void)
{
    if (s_fp) {
        fflush(s_fp);
        fclose(s_fp);
        s_fp = NULL;
    }
    rotate_files();

    s_fp = fopen(s_path, "a");
    s_bytes = 0;
    if (!s_fp) {
        s_active = false;
        return;
    }
    fprintf(s_fp, "=== rotated, previous saved as airserial.log.1 ===\n");
    fflush(s_fp);
    fsync(fileno(s_fp));
}

/* 仅写盘任务调用：真正的文件 I/O 都集中在这里 */
static void write_chunk(const char *buf, uint32_t n)
{
    if (!s_fp || !n) return;
    size_t w = fwrite(buf, 1, n, s_fp);
    s_bytes += (uint32_t)w;
    /* fflush 只把 newlib 缓冲写进 FAT 簇；目录项里的文件大小要 f_sync
     * 才更新（fflush 不会调 fsync）。不 fsync 的话崩溃后文件在 PC 上
     * 显示 0 字节、下次启动 stat 也读不到长度。 */
    fflush(s_fp);
    fsync(fileno(s_fp));
    if (s_bytes >= LOG_MAX_BYTES) rotate();
}

static void sd_writer_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* 空闲时永久阻塞，不轮询；有新行或要求停止时才被唤醒 */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        for (;;) {
            uint32_t n = 0;
            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
                n = ring_get(s_chunk, sizeof(s_chunk));
                xSemaphoreGive(s_lock);
            }
            if (!n) break;
            write_chunk(s_chunk, n);
        }

        if (s_stop) break;
    }

    if (s_fp) {
        fflush(s_fp);
        fclose(s_fp);
        s_fp = NULL;
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

/* 包住原 vprintf：console 行为完全不变，额外落一份到 SD */
static int sd_log_vprintf(const char *fmt, va_list ap)
{
    int ret = 0;

    if (s_prev_vprintf) {
        va_list cp;
        va_copy(cp, ap);
        ret = s_prev_vprintf(fmt, cp);
        va_end(cp);
    }

    if (!s_active) return ret;

    /* 取不到锁直接丢弃：优先保证串口桥不被日志拖住 */
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) {
        s_dropped++;
        return ret;
    }

    int n = vsnprintf(s_line, sizeof(s_line), fmt, ap);
    if (n > 0) {
        if (n > SDLOG_LINE_MAX) n = SDLOG_LINE_MAX;
        if (RING_BYTES - s_used >= (uint32_t)n) {
            ring_put(s_line, (uint32_t)n);
            if (s_task) xTaskNotifyGive(s_task);
        } else {
            s_dropped++;
        }
    }

    xSemaphoreGive(s_lock);
    return ret;
}

bool bridge_sd_log_start(const char *dir)
{
    if (s_active) return true;
    if (!dir || !dir[0]) return false;

    /* 先探一下目录可写，避免无 SD 的板走到 fopen 分支刷错误日志 */
    char probe[PATH_LEN];
    snprintf(probe, sizeof(probe), "%s/.sdlog_probe", dir);
    FILE *t = fopen(probe, "w");
    if (!t) return false;
    fclose(t);
    remove(probe);

    snprintf(s_path, sizeof(s_path), "%s/airserial.log", dir);

    struct stat st;
    if (stat(s_path, &st) == 0 && st.st_size >= LOG_MAX_BYTES) rotate_files();

    s_fp = fopen(s_path, "a");
    if (!s_fp) return false;

    uint32_t offset = 0;
    if (stat(s_path, &st) == 0) offset = (uint32_t)st.st_size;
    s_bytes = offset;

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        fclose(s_fp);
        s_fp = NULL;
        return false;
    }

    s_head = s_tail = s_used = 0;
    s_dropped = 0;
    s_stop = false;

    if (xTaskCreate(sd_writer_task, "sdlog", WRITER_STACK, NULL, WRITER_PRIO, &s_task) != pdPASS) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        fclose(s_fp);
        s_fp = NULL;
        return false;
    }

    /* 注意：这里刻意不调用 esp_reset_reason()——它会链接 IDF 的 strong
     * esp_reset_reason_set_hint()，与 bridge_crash.c 的 override 冲突。
     * 复位原因已由 bridge_crash 记录到 NVS + console，此处不重复。 */
    const char *boot = "\n=== boot: version=" AIRSERIAL_VERSION " ===\n";
    xSemaphoreTake(s_lock, portMAX_DELAY);
    ring_put(boot, (uint32_t)strlen(boot));
    xSemaphoreGive(s_lock);
    xTaskNotifyGive(s_task);

    s_active = true;
    s_prev_vprintf = esp_log_set_vprintf(sd_log_vprintf);
    ESP_LOGI(TAG, "black box enabled: %s (offset=%u bytes)", s_path, (unsigned)offset);
    return true;
}

bool bridge_sd_log_active(void) { return s_active; }

void bridge_sd_log_flush(void)
{
    if (!s_active) return;
    /* 写盘任务每行都 fsync，这里只要等环形缓冲排空即可 */
    for (int i = 0; i < 20; i++) {
        uint32_t used = 0;
        if (s_lock && xSemaphoreTake(s_lock, 0) == pdTRUE) {
            used = s_used;
            xSemaphoreGive(s_lock);
        }
        if (!used) return;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void bridge_sd_log_stop(void)
{
    if (!s_active) return;
    s_active = false;

    if (s_prev_vprintf) {
        esp_log_set_vprintf(s_prev_vprintf);
        s_prev_vprintf = NULL;
    }

    /* 写盘任务排空缓冲后自行关闭文件并退出 */
    s_stop = true;
    if (s_task) xTaskNotifyGive(s_task);
}
