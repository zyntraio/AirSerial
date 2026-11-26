/*
 * bridge_crash.c —— 崩溃遗言机制实现，见头文件注释。
 */
#include "bridge_crash.h"

#include "esp_attr.h"
#include "esp_system.h"                    /* esp_reset_reason_t + esp_reset_reason() */
#include "esp_private/system_internal.h"  /* esp_reset_reason_set_hint() strong override hook */
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include <string.h>
#include <stdlib.h>

#define TAG "crash"
#define MAGIC 0x43524153  /* "CRAS" */
#define NVS_NS "airsn_crash"

/* RTC_NOINIT_ATTR：放在 RTC 慢速内存，启动代码不会清零。
 * 正常 reset（esp_restart()）、panic、WDT、brownout 后保留；
 * power-on（硬掉电）和 USB 复位不保留——但那两类也没有 panic 遗言。 */
static struct {
    uint32_t magic;          /* MAGIC=有遗言，0=正常启动 */
    esp_reset_reason_t reason;  /* panic.c 传入的 hint，如 ESP_RST_PANIC */
    int64_t  uptime_us;      /* panic 当时的系统 uptime */
    char     abort_reason[64]; /* bridge_crash_abort() 写入的自定义原因 */
} s_crash_info RTC_NOINIT_ATTR;

/* ---- panic-side hook（只有异常重启才调） ----
 *
 * Strong override of the weak esp_reset_reason_set_hint() in IDF panic.c:483.
 * panic handler 打完全部日志、即将 panic_restart() 之前调用，
 * 此时内存安全、RTC 内存尚活，禁止碰 flash/网络/复杂操作。
 * 写完全部字段后 abort_reason 字段保留（可能已被 bridge_crash_abort() 预写）。
 *
 * IDF 6.0.3 兼容性（2026-10-18 实证）：
 * port/soc/<soc>/reset_reason.c 里的 set_hint 确实是 strong，但该对象只在有代码
 * 引用 esp_reset_reason() 时才被链接；当前固件无人引用 → 不进 ELF，
 * panic.c 的 weak 版 + 本 strong override 生效（nm 实测：全 ELF 唯一
 * set_hint 符号指向本函数）。已通过 !airsn crashtest 全链路验证：
 * panic → 本 hook → 重启 → try_load_past 正确读出 PANIC + abort detail。
 * 若未来某组件引入 esp_reset_reason() 引用，会触发 duplicate symbol
 * 链接错误（构建期报警，非静默失效），届时改为包装 esp_reset_reason 侧。 */
void esp_reset_reason_set_hint(esp_reset_reason_t hint)
{
    s_crash_info.magic = MAGIC;
    s_crash_info.reason = hint;
    s_crash_info.uptime_us = esp_timer_get_time();
    /* abort_reason 保留预写入值，此时不能清、不能碰 flash */
}

/* abort_reason 是 RTC_NOINIT 内存：若上次 panic 发生在 systimer 初始化前
 * （例如 mspi_init），panic handler 可能只写了 magic/reason，abort_reason
 * 还是上电残留的随机字节。只信任纯可打印 ASCII，其余一律丢弃。 */
static bool abort_reason_valid(const char *s)
{
    for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
        if (*p < 0x20 || *p > 0x7E) return false;
    }
    return true;
}

/* ---- boot-side restore（正常启动路径） ---- */
void bridge_crash_try_load_past(void)
{
    if (s_crash_info.magic != MAGIC) {
        return;   /* 正常启动，上次没有 panic */
    }

    char reason_str[64] = {0};
    if (s_crash_info.abort_reason[0] && !abort_reason_valid(s_crash_info.abort_reason)) {
        s_crash_info.abort_reason[0] = '\0';
    }
    switch (s_crash_info.reason) {
    case ESP_RST_PANIC:        strcpy(reason_str, "PANIC"); break;
    case ESP_RST_INT_WDT:      strcpy(reason_str, "INT_WDT"); break;
    case ESP_RST_TASK_WDT:     strcpy(reason_str, "TASK_WDT"); break;
    case ESP_RST_BROWNOUT:     strcpy(reason_str, "BROWNOUT"); break;
    case ESP_RST_SW:           strcpy(reason_str, "SW_RESTART"); break;
    case ESP_RST_DEEPSLEEP:    strcpy(reason_str, "DEEPSLEEP"); break;
    case ESP_RST_POWERON:      strcpy(reason_str, "POWERON"); break;
    case ESP_RST_USB:          strcpy(reason_str, "USB"); break;
    default:                   snprintf(reason_str, sizeof(reason_str), "%d", (int)s_crash_info.reason); break;
    }

    double uptime_s = s_crash_info.uptime_us / 1000000.0;
    ESP_LOGW(TAG, "========================================");
    ESP_LOGW(TAG, " LAST BOOT: PANIC (reason=%s, uptime=%.3fs)", reason_str, uptime_s);
    if (s_crash_info.abort_reason[0]) {
        ESP_LOGW(TAG, " abort detail: %s", s_crash_info.abort_reason);
    }
    ESP_LOGW(TAG, "========================================");

    /* 落 NVS 供远程读取（v0.5.4 HTTP 状态 API）——
     * 只做 set+commit，失败静默（NVS 已 init 但 namespace 可能未建） */
    nvs_handle_t h;
    esp_err_t ne = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ne == ESP_OK) {
        nvs_set_str(h, "reason", reason_str);
        nvs_set_i64(h, "uptime_us", s_crash_info.uptime_us);
        if (s_crash_info.abort_reason[0]) {
            nvs_set_str(h, "abort", s_crash_info.abort_reason);
        } else {
            nvs_erase_key(h, "abort");   /* 清掉历史上被污染的值 */
        }
        nvs_commit(h);
        nvs_close(h);
    }

    /* 清掉 magic，下次正常启动不会误报；RTC 内存里可能残留其他字段，
     * 但没有 magic 就不会被当成有效遗言 */
    s_crash_info.magic = 0;
}

/* ---- 主动 abort 路径 ---- */
void bridge_crash_abort(const char *reason)
{
    if (reason) {
        strncpy(s_crash_info.abort_reason, reason,
                sizeof(s_crash_info.abort_reason) - 1);
        s_crash_info.abort_reason[sizeof(s_crash_info.abort_reason) - 1] = '\0';
    }
    abort();
}
