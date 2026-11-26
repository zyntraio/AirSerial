/*
 * AirSerial — M5Stack StickS3 (ESP32-S3) 启动链
 *
 * main = 纯调度器：只做积木装配，不含板级细节。
 * Tier 3: 有屏无键盘 → 状态页
 *
 * 启动顺序（无依赖冲突，能早 init 就早）：
 *   1. NVS init + 崩溃遗言检查 + USB Host 开关读 flag
 *   2. board_init() — LCD + 状态页（boot_splash 抢最早屏幕输出）
 *   2.5 SHARED_PHY 且 Device 模式：PHY 强制归位 Serial-JTAG（非 POR 复位）
 *   3. bridge_core 子系统（serial/tcp/rfc2217/mdns）
 *   4. bridge_wifi init（S3 内置）
 *   5. USB Host init（默认 OFF，开发调试安全；需要时网页打开）
 *   6. portal_mgr_task（WiFi 管理 + bridge 服务启动）
 *
 * USB Host 安全默认：
 *   启动时 s_usb_host_enabled = false → 跳 USB Host init → PHY 保持 Device 模式
 *   USB-Serial-JTAG monitor 不会断，开发时随便重启都能看日志
 *   用户 POST /api/usb/host_on 写 NVS → reboot → Host 启用（monitor 会断）
 *   随时 POST /api/usb/host_off → 清 flag → reboot → 回到安全 Device 模式
 */
#include "sdkconfig.h"

#include "board.h"
#include "bridge_wifi.h"
#include "bridge_tcp.h"
#include "bridge_rfc2217.h"
#include "bridge_mdns.h"
#include "bridge_serial.h"
#include "bridge_cfg.h"
#include "bridge_crash.h"
#include "bridge_sd_log.h"
#include "bridge_logbuf.h"
#include "bridge_web.h"
#include "bridge_usb_host.h"
#include "bridge_uart.h"
#include "app_version.h"
#include "ui_view_manager.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_netif.h"
#include "esp_heap_caps.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "esp_private/usb_phy.h"
#include "esp32s3/rom/rtc.h"        /* esp_rom_get_reset_reason：避开 esp_reset_reason() 链接冲突 */
#include "usb/usb_host.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>

#define TAG "airserial"

/* — USB Host 开关（开发调试用，默认 OFF）— */
static bool s_usb_host_enabled;   /* false = Device mode (default safe), true = Host */

#define NVS_NS_DIAG      "airsn_diag"
#define NVS_KEY_USB_ON   "usb_host_on"   /* 1 = Host ON, 0/absent = Host OFF (default) */

/* — dummy transport（USB Host 未实现时用，send 直接 return OK）— */
static esp_err_t dummy_send_fn(const uint8_t *d, size_t l, void *a)
    { (void)d; (void)l; (void)a; return ESP_OK; }
static const bridge_serial_transport_t s_dummy_transport = {
    .send = dummy_send_fn, .arg = NULL
};

/* — 键盘输入 → Tier1 终端输入行；无 Tier1 的板直接透传到 TX 环 — */
static void kbd_to_serial(const uint8_t *data, int len, void *arg)
{
    (void)arg;
    if (ui_view_manager_kbd_input(data, len)) return;   /* UI 接管（行编辑） */
    bridge_serial_write(data, len, 0);
}

/* — SoftAP SSID（启动时补 MAC 后 4 位）— */
static char s_ap_ssid[33] = "AirSerial";

/* — HTTP /api/usb/host_on — 写 NVS → reboot 启用 Host — */
static esp_err_t usb_host_on_handler(httpd_req_t *req)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_DIAG, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY_USB_ON, 1);
        nvs_commit(h);
        nvs_close(h);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true,\"msg\":\"usb host ON, rebooting — monitor will disconnect\"}");
    ESP_LOGW(TAG, "USB Host ENABLED via API — rebooting in 2s (monitor will disconnect)");
    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
    return ESP_OK;
}

/* — HTTP /api/usb/host_off — 清 NVS flag → reboot 回到安全 Device 模式 — */
static esp_err_t usb_host_off_handler(httpd_req_t *req)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_DIAG, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, NVS_KEY_USB_ON);
        nvs_commit(h);
        nvs_close(h);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true,\"msg\":\"usb host OFF, rebooting — monitor will return\"}");
    ESP_LOGI(TAG, "USB Host DISABLED via API — rebooting in 2s (monitor returns)");
    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
    return ESP_OK;
}

/* — HTTP /api/usb/host_status — 查当前状态（不重启）— */
static esp_err_t usb_host_status_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    board_usb_topo_t topo = board_get_usb_topo();
    bool supported = (topo != USB_TOPO_NO_HOST);
    bool safe_init = board_usb_host_init_safe();
    char buf[384];
    snprintf(buf, sizeof(buf),
             "{"
             "\"host_supported\":%s,"
             "\"host_init_safe\":%s,"
             "\"topo\":\"%s\","
             "\"host_enabled\":%s,"
             "\"mode\":\"%s\","
             "\"uart_ready\":%s,"
             "\"cdc_open\":%s,"
             "\"tcp_port\":3333,"
             "\"rfc2217_port\":3334"
             "}",
             supported ? "true" : "false",
             safe_init ? "true" : "false",
             topo == USB_TOPO_INDEPENDENT ? "INDEPENDENT" :
             topo == USB_TOPO_SHARED_PHY  ? "SHARED_PHY" :
             topo == USB_TOPO_NO_HOST     ? "NO_HOST"    : "UNKNOWN",
             s_usb_host_enabled ? "true" : "false",
             s_usb_host_enabled ? "host" : "device",
             bridge_uart_is_ready() ? "true" : "false",
             bridge_usb_host_is_open() ? "true" : "false");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* — HTTP /api/usb/debug — 最简 debug，返回 retry 状态 — */
static int s_cdc_retry_count;
static esp_err_t s_cdc_retry_last_err;
static TaskHandle_t s_cdc_retry_task_hdl;   /* 掉线事件即时唤醒快速重开 */
static uint16_t s_vmusb_mv_cache;
static int16_t  s_vmusb_ma_cache;
static bool     s_backfeed_trip_cache;

static esp_err_t usb_debug_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    if (!s_usb_host_enabled) {
        httpd_resp_sendstr(req, "{\"error\":\"USB Host not enabled\"}");
        return ESP_OK;
    }
    board_powerhub_vmusb_get(&s_vmusb_ma_cache, &s_vmusb_mv_cache);
    s_backfeed_trip_cache = board_powerhub_backfeed_tripped();
    char buf[384];
    int ver = bridge_usb_host_ch340_version();
    char ver_str[12];
    if (ver >= 0 && ver <= 0xFF) {
        snprintf(ver_str, sizeof(ver_str), "\"%02x\"", ver);
    } else {
        snprintf(ver_str, sizeof(ver_str), "null");
    }
    snprintf(buf, sizeof(buf),
             "{\"host_enabled\":true,\"cdc_open\":%s,\"retry_count\":%d,\"last_err\":%d,\"uart_ready\":%s"
             ",\"wch\":%s,\"ch340_ver\":%s,\"ch340_clone\":%s"
             ",\"vmusb_mv\":%u,\"vmusb_ma\":%d,\"backfeed_trip\":%s}",
             bridge_usb_host_is_open() ? "true" : "false",
             s_cdc_retry_count, (int)s_cdc_retry_last_err,
             bridge_uart_is_ready() ? "true" : "false",
             bridge_usb_host_is_wch() ? "true" : "false",
             ver_str,
             bridge_usb_host_ch340_is_clone() ? "true" : "false",
             s_vmusb_mv_cache, s_vmusb_ma_cache,
             s_backfeed_trip_cache ? "true" : "false");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* —— GET /api/diag —— 一键诊断导出（v0.4.2）——
 *
 * 汇总现场状态 + 最近 4KB 日志，text/plain 附件下载。无 SD 板同样可用
 * （日志来自 bridge_logbuf 常驻 RAM 环）。放在装配层实现：需要 board /
 * UART / USB Host 等板级信息，保持 bridge_web 的零板级依赖。
 */
typedef struct {
    httpd_req_t *req;
    char         buf[512];
    size_t       used;
    bool         err;
} diag_writer_t;

static void diag_flush(diag_writer_t *w)
{
    if (w->err || w->used == 0) return;
    if (httpd_resp_send_chunk(w->req, w->buf, w->used) != ESP_OK) w->err = true;
    w->used = 0;
}

static void diag_raw(diag_writer_t *w, const char *s, size_t n)
{
    while (n > 0 && !w->err) {
        size_t space = sizeof(w->buf) - w->used;
        if (space == 0) {
            diag_flush(w);
            continue;
        }
        size_t k = (n < space) ? n : space;
        memcpy(w->buf + w->used, s, k);
        w->used += k;
        s += k;
        n -= k;
    }
}

static void diag_printf(diag_writer_t *w, const char *fmt, ...)
{
    if (w->err) return;
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if ((size_t)n > sizeof(line) - 1) n = sizeof(line) - 1;
    diag_raw(w, line, (size_t)n);
}

/* 4KB 日志尾部缓冲放静态区（httpd 任务栈 8KB，不能上栈）；
 * 互斥防止两个并发 /api/diag 请求互相踩缓冲 */
static char s_diag_log_tail[4096];
static SemaphoreHandle_t s_diag_log_lock;

static esp_err_t diag_handler(httpd_req_t *req)
{
    uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
    const board_info_t *bi = board_get_info();

    char fname[80];
    snprintf(fname, sizeof(fname), "airserial-diag-%s-%us.txt", bi->target, (unsigned)uptime_s);
    char disp[128];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", fname);

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    diag_writer_t w = { .req = req };

    diag_printf(&w, "AirSerial diagnostics\n");
    diag_printf(&w, "=====================\n");
    diag_printf(&w, "version   : %s\n", AIRSERIAL_VERSION);
    diag_printf(&w, "board     : %s (%s)\n", bi->name, bi->target);
    diag_printf(&w, "idf       : %s\n", esp_get_idf_version());
    diag_printf(&w, "uptime    : %u s\n", (unsigned)uptime_s);

    /* 上次 panic 遗言（NVS，bridge_crash 启动时写入） */
    {
        nvs_handle_t h;
        char reason[32] = "none";
        char abort_reason[80] = "";
        int64_t up_us = 0;
        if (nvs_open("airsn_crash", NVS_READONLY, &h) == ESP_OK) {
            size_t len = sizeof(reason);
            if (nvs_get_str(h, "reason", reason, &len) != ESP_OK) strcpy(reason, "none");
            len = sizeof(abort_reason);
            if (nvs_get_str(h, "abort", abort_reason, &len) != ESP_OK) abort_reason[0] = '\0';
            nvs_get_i64(h, "uptime_us", &up_us);
            nvs_close(h);
        }
        diag_printf(&w, "last panic: %s", reason);
        /* 早期 panic（systimer 未初始化）可能留下垃圾 uptime，超过 30 天视为无效 */
        if (up_us > 0 && up_us < 30LL * 24 * 3600 * 1000000) {
            diag_printf(&w, " at %lld.%03lld s",
                        (long long)(up_us / 1000000), (long long)((up_us / 1000) % 1000));
        }
        diag_printf(&w, "\n");
        /* abort 只信任纯可打印 ASCII（RTC_NOINIT 可能残留随机字节） */
        bool abort_ok = true;
        for (const unsigned char *p = (const unsigned char *)abort_reason; *p; p++) {
            if (*p < 0x20 || *p > 0x7E) {
                abort_ok = false;
                break;
            }
        }
        if (abort_reason[0] && abort_ok) diag_printf(&w, "abort     : %s\n", abort_reason);
    }

    /* 内存 */
    diag_printf(&w, "\n-- memory --\n");
    diag_printf(&w, "heap free : %u\n", (unsigned)esp_get_free_heap_size());
    diag_printf(&w, "heap min  : %u\n", (unsigned)esp_get_minimum_free_heap_size());
    diag_printf(&w, "largest   : %u (internal 8bit)\n",
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    diag_printf(&w, "psram     : %u free / %u total\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));

    /* WiFi */
    bridge_wifi_stats_t ws = {0};
    bridge_wifi_get_stats(&ws);
    diag_printf(&w, "\n-- wifi --\n");
    diag_printf(&w, "sta       : %s ip=%s\n",
                bridge_wifi_is_connected() ? "connected" : "offline",
                bridge_wifi_get_ip_str() ? bridge_wifi_get_ip_str() : "-");
    diag_printf(&w, "ap        : %s ssid=%s ip=%s\n",
                bridge_wifi_ap_is_active() ? "active" : "off",
                bridge_wifi_ap_get_ssid() ? bridge_wifi_ap_get_ssid() : "-",
                bridge_wifi_ap_get_ip() ? bridge_wifi_ap_get_ip() : "-");
    diag_printf(&w, "events    : got_ip=%u disconnected=%u last_reason=%d\n",
                (unsigned)ws.got_ip, (unsigned)ws.disconnected, ws.last_reason);

    /* 串口链路 */
    char uart_dbg[192];
    size_t u_rx = 0, u_ovf = 0, u_full = 0, u_frame = 0, u_parity = 0, u_brk = 0;
    bridge_uart_rx_debug(&u_rx, &u_ovf, &u_full, &u_frame, &u_parity, &u_brk);
    snprintf(uart_dbg, sizeof(uart_dbg),
             "uart      : ready=%d baud=%u\n"
             "uart rx   : bytes=%u fifo_ovf=%u buf_full=%u frame_err=%u parity_err=%u break=%u",
             bridge_uart_is_ready() ? 1 : 0, (unsigned)bridge_uart_get_baud(),
             (unsigned)u_rx, (unsigned)u_ovf, (unsigned)u_full,
             (unsigned)u_frame, (unsigned)u_parity, (unsigned)u_brk);
    diag_printf(&w, "\n-- serial --\n%s\n", uart_dbg);
    diag_printf(&w, "usb host  : enabled=%d open=%d ch340=%d clone=%d wch=%d\n",
                s_usb_host_enabled ? 1 : 0, bridge_usb_host_is_open() ? 1 : 0,
                bridge_usb_host_ch340_version(),
                bridge_usb_host_ch340_is_clone() ? 1 : 0,
                bridge_usb_host_is_wch() ? 1 : 0);

    size_t s_rx = 0, s_tx = 0, s_bp = 0, s_drop = 0;
    bridge_serial_stats(&s_rx, &s_tx, &s_bp, &s_drop);
    diag_printf(&w, "bridge    : rx=%u tx=%u backpressure=%u tx_drop=%u\n",
                (unsigned)s_rx, (unsigned)s_tx, (unsigned)s_bp, (unsigned)s_drop);
    {
        bridge_serial_sub_stats_t subs[BRIDGE_SERIAL_MAX_SUBSCRIBERS];
        int n = bridge_serial_sub_stats_all(subs, BRIDGE_SERIAL_MAX_SUBSCRIBERS);
        for (int i = 0; i < n; i++) {
            diag_printf(&w, "  sub     : %s active=%d drop=%u space=%u\n",
                        subs[i].name, subs[i].active ? 1 : 0,
                        (unsigned)subs[i].drop_cnt, (unsigned)subs[i].space_left);
        }
    }

    /* 网络服务 */
    bridge_tcp_stats_t ts = {0};
    bridge_tcp_get_stats(&ts);
    diag_printf(&w, "\n-- services --\n");
    diag_printf(&w, "tcp:3333  : client=%d accepts=%u kicks=%u dropped_no_client=%u\n",
                bridge_tcp_has_client() ? 1 : 0,
                (unsigned)ts.accepts, (unsigned)ts.kicks, (unsigned)ts.dropped_no_client);
    diag_printf(&w, "rfc2217   : client=%d\n", bridge_rfc2217_has_client() ? 1 : 0);
    diag_printf(&w, "portal    : %s\n", bridge_web_portal_is_running() ? "running" : "stopped");
    diag_printf(&w, "sd log    : %s\n", bridge_sd_log_active() ? "active" : "off");

    /* 最近日志（RAM 环，无 SD 也有） */
    diag_printf(&w, "\n-- last log (RAM ring) --\n");
    if (s_diag_log_lock
        && xSemaphoreTake(s_diag_log_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
        size_t n = bridge_logbuf_snapshot(s_diag_log_tail, sizeof(s_diag_log_tail));
        if (n == 0) {
            diag_printf(&w, "(empty)\n");
        } else {
            const char *logp = s_diag_log_tail;
            size_t len = n;
            /* 环满时最老一行多半被截断，从第一个换行后开始，避免半行乱码 */
            if (n == sizeof(s_diag_log_tail) - 1) {
                const char *nl = memchr(logp, '\n', len);
                if (nl) {
                    len -= (size_t)(nl + 1 - logp);
                    logp = nl + 1;
                }
            }
            diag_raw(&w, logp, len);
            if (len > 0 && logp[len - 1] != '\n') diag_printf(&w, "\n");
        }
        xSemaphoreGive(s_diag_log_lock);
    } else {
        diag_printf(&w, "(busy)\n");
    }

    diag_flush(&w);
    httpd_resp_send_chunk(req, NULL, 0);   /* 结束 chunked 响应 */

    ESP_LOGI(TAG, "[HTTP] GET /api/diag -> %s (%s)", fname, w.err ? "send error" : "ok");
    return ESP_OK;
}

static httpd_uri_t s_diag_uri = {
    .uri     = "/api/diag",
    .method  = HTTP_GET,
    .handler = diag_handler,
};

static httpd_uri_t s_host_on_uri = {
    .uri     = "/api/usb/host_on",
    .method  = HTTP_POST,
    .handler = usb_host_on_handler,
};

static httpd_uri_t s_host_off_uri = {
    .uri     = "/api/usb/host_off",
    .method  = HTTP_POST,
    .handler = usb_host_off_handler,
};

static httpd_uri_t s_host_status_uri = {
    .uri     = "/api/usb/host_status",
    .method  = HTTP_GET,
    .handler = usb_host_status_handler,
};

static httpd_uri_t s_debug_uri = {
    .uri     = "/api/usb/debug",
    .method  = HTTP_GET,
    .handler = usb_debug_handler,
};

/* portal 每次（重）启动后都要补挂这几个会话外挂 endpoint。
 * 集中一处，避免三处（boot / AP 兜底 / resume 定时器）漏挂。/api/diag 也在这里。 */
static void register_extra_uris(void)
{
    bridge_web_add_uri_handler(&s_host_on_uri);
    bridge_web_add_uri_handler(&s_host_off_uri);
    bridge_web_add_uri_handler(&s_host_status_uri);
    bridge_web_add_uri_handler(&s_debug_uri);
    bridge_web_add_uri_handler(&s_diag_uri);
}

/* —— Bridge 客户端统一协调器 ——
 *
 * bridge_tcp 和 bridge_rfc2217 各自独立，各有 client_cb。
 * 这里统一协调：维护总客户端数，STA 模式下：
 *   count > 0 → 停 portal（httpd + WebSocket forward task）省 RAM
 *   count → 0 → 延迟 10s 恢复 portal（避免 esptool 快速重连抖动）
 * AP 配网模式下 portal 永远不关（用户需要配网页面）
 *
 * ★ 关键守卫：portal 自动暂停 **只在无 PSRAM 的板子上启用**。
 *   有 PSRAM 的板子 portal 永不因 bridge client 而停——用户烧录时还能
 *   开 Web 终端看 log，体验更好。这就是内存富裕带来的体验差距。
 *
 * RAM 节省：httpd 栈 8KB + ws_fwd task 4KB + WS subscriber 2KB
 *           + lwIP 若干 socket 开销 ≈ 15-20KB，裸 N4 S3 很关键
 */
static int s_bridge_client_count;
static TimerHandle_t s_portal_resume_timer;
static bool s_portal_autopause;  /* true = 无 PSRAM → 需要省 RAM */

static void portal_resume_timer_cb(TimerHandle_t t)
{
    (void)t;
    /* 安全检查：恢复前再确认一下确实没有客户端 + portal 没被 portal_mgr 开起来 */
    if (s_bridge_client_count > 0) {
        ESP_LOGI(TAG, "portal resume: client appeared, abort");
        return;
    }
    if (bridge_web_portal_is_running()) {
        ESP_LOGI(TAG, "portal resume: already running, skip");
        return;
    }
    if (bridge_wifi_ap_is_active()) {
        ESP_LOGI(TAG, "portal resume: AP mode, let portal_mgr handle it");
        return;
    }
    ESP_LOGI(TAG, "portal resume: WiFi STA, no clients → restarting portal");
    if (bridge_web_portal_start(s_ap_ssid, bridge_wifi_get_ip_str()) == ESP_OK) {
        register_extra_uris();
        ESP_LOGI(TAG, "portal resumed ✅");
    } else {
        ESP_LOGE(TAG, "portal resume: start failed, will retry next count→0");
    }
}

/* tcp + rfc2217 共用的 client callback（arg 传模块名用于日志）*/
static void bridge_client_cb(bool connected, void *arg)
{
    const char *mod = (const char *)arg;

    if (connected) {
        s_bridge_client_count++;
        ESP_LOGI(TAG, "bridge client [%s] connected — total count=%d", mod, s_bridge_client_count);

        /* 取消待执行的 resume 定时器（避免重复 start）*/
        if (s_portal_resume_timer) xTimerStop(s_portal_resume_timer, 0);

        /* ★ 只有无 PSRAM 的板子才真的停 portal（有 PSRAM 的板子 portal 保持运行，
         * 用户还能开 Web 终端看 log，体验更好）*/
        if (s_portal_autopause
            && !bridge_wifi_ap_is_active()
            && bridge_web_portal_is_running()) {
            ESP_LOGW(TAG, "portal_stop: no-PSRAM board + STA + client → free ~20KB");
            bridge_web_portal_stop();
        }
    } else {
        if (s_bridge_client_count > 0) s_bridge_client_count--;
        ESP_LOGI(TAG, "bridge client [%s] disconnected — total count=%d", mod, s_bridge_client_count);

        /* count → 0 + 无 PSRAM + STA：10s 后恢复 portal（抗 esptool 重连抖动）*/
        if (s_portal_autopause
            && s_bridge_client_count == 0
            && !bridge_wifi_ap_is_active()) {
            if (bridge_web_portal_is_running()) {
                ESP_LOGI(TAG, "portal resume: already running, no-op");
            } else {
                ESP_LOGI(TAG, "portal resume scheduled in 10s (no-PSRAM STA idle)");
                if (s_portal_resume_timer) {
                    xTimerReset(s_portal_resume_timer, pdMS_TO_TICKS(10000));
                }
            }
        }
    }

    /* 通知 WiFi 省电切换：有客户端低时延优先（不管有没有 PSRAM）*/
    bridge_wifi_set_low_latency(s_bridge_client_count > 0);
}

/* — RFC2217 带外控制回调（SET_BAUDRATE/DTR/RTS）— */
static void rfc2217_ctrl_cb(uint32_t baud, bool dtr, bool rts, void *arg)
{
    (void)arg;
    /* 按当前 active transport 路由：USB Host CDC 在口上就转发给 USB 设备
     *（esptool 自动复位电路 RTS→EN / DTR→GPIO0 靠这个），否则走板载 UART 路径 */
    if (bridge_usb_host_is_open()) {
        if (baud > 0) bridge_usb_host_set_baud(baud);
        esp_err_t cr = bridge_usb_host_set_control(dtr, rts);  /* 含双低：esptool 复位时序末尾要释放 */
        ESP_LOGI(TAG, "RFC2217 → USB CDC: baud=%lu DTR=%d RTS=%d ret=%s",
                 (unsigned long)baud, (int)dtr, (int)rts, esp_err_to_name(cr));
        return;
    }
    /* SET_BAUDRATE: 同步到 bridge_uart（95% 场景够用，当前 active transport 就是 UART）*/
    if (baud > 0 && baud != bridge_uart_get_params()->baud_rate) {
        ESP_LOGI(TAG, "RFC2217 SET_BAUDRATE → bridge_uart: %lu", (unsigned long)baud);
        const bridge_uart_params_t *cur = bridge_uart_get_params();
        bridge_uart_params_t p = {
            .baud_rate = baud,
            .data_bits = cur->data_bits,
            .stop_bits = cur->stop_bits,
            .parity    = cur->parity,
            .gpio_tx   = cur->gpio_tx,
            .gpio_rx   = cur->gpio_rx,
        };
        bridge_uart_set_params(&p);
    }
    /* RFC2217 SET_CONTROL: DTR/RTS → board GPIO（路径 B：直接替代 USB-UART 桥）*/
    if (board_serial_ctrl_is_supported()) {
        board_serial_ctrl_set(dtr, rts);
    } else {
        ESP_LOGI(TAG, "RFC2217 DTR=%d RTS=%d (board not wired)", dtr, rts);
    }
    /* USB 目标可能正处于 EN 复位后的重枚举窗口：纯控制事件（非 SET_BAUDRATE
     * 复用回调）也同步记忆到 USB 侧，重开后按主机最新态重放。*/
    if (baud == 0) bridge_usb_host_set_control(dtr, rts);
}

/* — USB CDC 拔出：立即切回 UART 兜底 transport（retry 重开成功后再切回 Host）— */
static void cdc_disconnect_cb(void *arg)
{
    (void)arg;
    bridge_serial_set_transport(bridge_uart_transport());
    ESP_LOGW(TAG, "USB CDC gone — transport fell back to UART1");
    /* USB-JTAG 目标 EN 复位会触发同一事件：必须立刻唤醒重开，
     * ROM 下载模式只在总线上停留几百 ms（旧节拍最坏要等 8s）。*/
    if (s_cdc_retry_task_hdl) xTaskNotifyGive(s_cdc_retry_task_hdl);
}

/* — cdc_retry_task: 后台重扫 CDC-ACM（Host 模式下插/拔 USB 设备自动重连）— */
static int s_cdc_fail_streak;   /* 连续 open 失败计数 → 每 2 次触发 A/C 口互切 */

static void cdc_retry_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "cdc_retry_task started — first open immediately, 5s idle scan...");
    vTaskDelay(pdMS_TO_TICKS(300));  /* 让 usb_host lib 完成安装 */
    while (1) {
        if (bridge_usb_host_is_open()) {
            /* 在线：5s 空闲节拍，掉线通知可立即打断 */
            s_cdc_fail_streak = 0;
            xTaskNotifyWait(0, 0xFFFFFFFF, NULL, pdMS_TO_TICKS(5000));
            continue;
        }
        ESP_LOGI(TAG, "cdc_retry #%d: trying bridge_usb_host_open(1500)...", ++s_cdc_retry_count);
        esp_err_t r = bridge_usb_host_open(1500);
        s_cdc_retry_last_err = r;
        if (r == ESP_OK) {
            s_cdc_fail_streak = 0;
            bridge_serial_set_transport(bridge_usb_host_transport());
            ESP_LOGI(TAG, "=== CDC-ACM OPENED via retry! bridge READY ===");
            continue;
        }
        ESP_LOGI(TAG, "cdc_retry: still no device (%s)", esp_err_to_name(r));
        /* PowerHub 正面 A/C 双口：连续 2 次失败互切 mux（~3.5s/轮，无设备时空翻无害）*/
        if (++s_cdc_fail_streak % 2 == 0) {
            board_usb_host_switch_alt();
        }
        /* 离线：短间隔重试；掉线通知把 500ms 等待压成 0，复位重枚举几乎下一轮就抓到 */
        xTaskNotifyWait(0, 0xFFFFFFFF, NULL, pdMS_TO_TICKS(500));
    }
}

/* — led_sem_task: headless 板 WS2812 状态语义（250ms tick，差量写 I2C）—
 * #7 OK键背光=心跳（2s 暗绿脉冲）· #6 同区=电源（绿=外电 / 充电呼吸 / 黄=电池 / 红=低电）
 * #5 SEL键旁=WiFi（绿=STA · 蓝=AP 待配网 · 橙闪=重连中）
 * #0/#1 正面C/A口旁=USB路由（暗蓝）· #1 叠加倒灌 TRIP 红快闪（最高优先级）
 * #2/3/4=备用灭。灯定义按物理位置分组：5/6/7 设备状态，0-4 接口状态。 */
static void led_sem_task(void *arg)
{
    (void)arg;
    typedef struct { uint8_t r, g, b, bri; } led_t;
    static led_t last[8];
    memset(last, 0xFF, sizeof(last));   /* 强制首轮全写 */
    uint16_t bat_mv = 0;
    uint8_t chg = 0, ext = 0;
    int pct = 0;

    for (uint32_t tick = 0; ; tick++) {
        if (tick % 32 == 0) {   /* ~2s 轮询电源状态 */
            board_powerhub_pwr_get(&bat_mv, &pct, &chg, &ext);
        }

        led_t now[8] = {0};

        /* #7 心跳：每 2s 一个 250ms 青脉冲（#6 绿常亮时绿色心跳会被淹没） */
        if (tick % 32 < 4) now[7] = (led_t){0, 180, 180, 50};

        /* #6 电源（OK 键背光）：充电=橙呼吸（64 阶 ~3.8s）；
         * 不充电时按电量 绿/黄/红 常亮。满电后 STM32 仍报 chg=1，
         * 必须同时有外电才算真在充。 */
        if (ext == 1 && chg == 1 && pct < 100) {
            /* 64 阶 sin 呼吸（20-120）。STM32 满电涓流期仍报 charging，
             * 必须 pct<100 才算真在充，否则满电后呼吸停不下来 */
            uint8_t bri = (uint8_t)(70.0f + 50.0f *
                          sinf(6.2831853f * (float)(tick % 64) / 64.0f));
            now[6] = (led_t){220, 100, 0, bri};
        } else if (pct > 60) {
            now[6] = (led_t){0, 220, 0, 120};     /* 高电量/充满：绿常亮 */
        } else if (pct > 15) {
            now[6] = (led_t){220, 180, 0, 120};   /* 中电量：黄常亮 */
        } else if (pct > 0) {
            now[6] = (led_t){220, 0, 0, 120};     /* 低电量：红常亮 */
        } else {
            now[6] = (led_t){0, 0, 0, 0};         /* 读不到电源状态：灭 */
        }

        /* #5 WiFi */
        if (bridge_wifi_is_connected()) {
            now[5] = (led_t){0, 200, 0, 12};
        } else if (bridge_wifi_ap_is_active()) {
            now[5] = (led_t){0, 0, 200, 12};
        } else {
            now[5] = (tick % 16 < 8) ? (led_t){220, 120, 0, 12} : (led_t){0, 0, 0, 0};
        }

        /* #0/#1 USB 接口状态 + 倒灌报警。
         * 语义：未枚举到设备=两口蓝常亮（待命）；枚举到设备=当前口绿常亮（工作）；倒灌=红闪最高优先级 */
        if (board_powerhub_backfeed_tripped()) {
            now[1] = (tick % 8 < 4) ? (led_t){220, 0, 0, 200} : (led_t){0, 0, 0, 0};
        } else if (s_usb_host_enabled) {
            if (bridge_usb_host_is_open()) {
                uint8_t mode = board_powerhub_usb_mode_get();
                uint8_t idx = (mode == 1) ? 1 : (mode == 2) ? 0 : 255;
                if (idx != 255) now[idx] = (led_t){0, 220, 0, 12};
            } else {
                now[0] = (led_t){0, 0, 180, 12};
                now[1] = (led_t){0, 0, 180, 12};
            }
        }

        /* #2 UART PORT（PORT.C）：同 USB 灯逻辑——供电=蓝（待命），
         * 有 RX 数据活动=绿（UART 无枚举概念，2s 活动窗口判定"有设备"），断电=灭 */
        if (board_powerhub_uart_port_on()) {
            now[2] = bridge_uart_rx_active(2000) ? (led_t){0, 220, 0, 12}
                                                 : (led_t){0, 0, 180, 12};
        }

        for (int i = 0; i < 8; i++) {
            if (memcmp(&now[i], &last[i], sizeof(led_t)) != 0) {
                board_led_raw(i, now[i].r, now[i].g, now[i].b, now[i].bri);
                last[i] = now[i];
            }
        }
        vTaskDelay(pdMS_TO_TICKS(60));   /* FreeRTOS 10ms 粒度，实际 ~62.5ms/tick */
    }
}

/* — portal_mgr_task: WiFi 连启 bridge；断连开 AP+portal — */
static void portal_mgr_task(void *arg)
{
    uint16_t tcp_port = *(uint16_t *)arg;
    static char s_ap_ip[] = "192.168.4.1";

    bool services_started = false;
    int  s_fail_loops = 0;  /* 连续连接失败计数, ×2s = 实际等待时间 */
    #define BOOT_GRACE_LOOPS 4  /* 4×2s = 8s ≈ bridge_wifi_connect 超时 */

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        bool connected = bridge_wifi_is_connected();

        if (connected) {
            s_fail_loops = 0;
            if (!services_started) {
                esp_err_t t1 = bridge_tcp_start(tcp_port);
                esp_err_t t2 = bridge_rfc2217_start(tcp_port + 1);
                esp_err_t t3 = bridge_mdns_start(tcp_port, tcp_port + 1);
                services_started = true;
                ESP_LOGI(TAG, "bridge: tcp=%s rfc2217=%s mdns=%s",
                         t1 == ESP_OK ? "on" : esp_err_to_name(t1),
                         t2 == ESP_OK ? "on" : esp_err_to_name(t2),
                         t3 == ESP_OK ? "on" : esp_err_to_name(t3));
            }
            /* UI update: WiFi IP (绿色) */
            ui_view_manager_set_wifi(UI_WIFI_STA_CONNECTED, bridge_wifi_get_ip_str());
            if (bridge_wifi_ap_is_active()) {
                bridge_wifi_ap_stop();
                ESP_LOGI(TAG, "WiFi recovered, SoftAP stopped — portal stays on http://airserial.local/");
            }
        } else {
            s_fail_loops++;

            /* 耐心窗口: 前 8 秒不开 AP, 等 STA async connect 自己超时 */
            if (s_fail_loops <= BOOT_GRACE_LOOPS && !bridge_wifi_ap_is_active()) {
                ESP_LOGI(TAG, "WiFi not connected yet (wait %d/%d) — keep red",
                         s_fail_loops, BOOT_GRACE_LOOPS);
                ui_view_manager_set_wifi(UI_WIFI_STA_DISCONNECTED, NULL);
                continue;
            }

            /* 超时了 — 开 AP + portal */
            if (!bridge_wifi_ap_is_active()) {
                ESP_LOGW(TAG, "WiFi offline — opening SoftAP %s", s_ap_ssid);
                bridge_wifi_ap_start(s_ap_ssid, NULL);
            }
            /* UI update: AP 已启动才显示黄色, 否则显示红色等待 */
            if (bridge_wifi_ap_is_active()) {
                ui_view_manager_set_wifi(UI_WIFI_AP, s_ap_ip);
            } else {
                ui_view_manager_set_wifi(UI_WIFI_STA_DISCONNECTED, NULL);
            }
            if (!bridge_web_portal_is_running()) {
                bridge_web_portal_start(s_ap_ssid, s_ap_ip);
                register_extra_uris();
            }
        }
    }
}

/* — USB Host flag 加载 —
 *
 * 三态逻辑：
 *   NVS key 存在, val=1    → 用户手动开了 Host (尊重)
 *   NVS key 存在, val=0    → 用户手动关了 Host (尊重)
 *   NVS key 不存在         → 第一次开机！按 USB 拓扑自动决定默认值 + 写入 NVS
 *
 * 拓扑自动默认：
 *   INDEPENDENT → 默认 ON（有独立串口芯片，Host 模式 console 活）
 *   SHARED_PHY  → 默认 OFF（单口共享 PHY，Host 模式 console 断）
 *   NO_HOST     → 默认 OFF（根本不能跑 Host）
 *   UNKNOWN     → 默认 OFF（保守安全）
 */
static void load_usb_host_flag(void)
{
    nvs_handle_t h;
    esp_err_t nvs_ret = nvs_open(NVS_NS_DIAG, NVS_READONLY, &h);

    if (nvs_ret == ESP_OK) {
        uint8_t val = 0;
        esp_err_t get_ret = nvs_get_u8(h, NVS_KEY_USB_ON, &val);
        nvs_close(h);

        if (get_ret == ESP_OK) {
            /* key 存在 → 用户显式设置过，尊重 */
            s_usb_host_enabled = (val == 1);
            ESP_LOGI(TAG, "USB Host = %s (NVS user setting)", s_usb_host_enabled ? "ON" : "OFF");
            return;
        }
        /* ESP_ERR_NVS_NOT_FOUND → 第一次开机，继续走自动检测 */
    }

    /* —— 自动检测默认值 —— */
    board_usb_topo_t topo = board_get_usb_topo();
    s_usb_host_enabled = false;  /* 保守默认 */

    switch (topo) {
        case USB_TOPO_INDEPENDENT:
            s_usb_host_enabled = true;
            ESP_LOGI(TAG, "Auto-detect: INDEPENDENT topo → default Host ON ✅");
            break;
        case USB_TOPO_SHARED_PHY:
            ESP_LOGI(TAG, "Auto-detect: SHARED_PHY topo → default Host OFF (console disconnect risk)");
            break;
        case USB_TOPO_NO_HOST:
            ESP_LOGW(TAG, "Auto-detect: NO_HOST topo → Host unsupported, staying OFF");
            break;
        default:
            ESP_LOGW(TAG, "Auto-detect: UNKNOWN topo → conservative OFF");
            break;
    }

    /* 把自动检测结果写入 NVS，变成 sticky，用户 Portal 开关会覆盖 */
    if (nvs_open(NVS_NS_DIAG, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY_USB_ON, s_usb_host_enabled ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "Auto-set default written to NVS: usb_host_on=%d", s_usb_host_enabled ? 1 : 0);
    }
}

/* — SHARED_PHY 板 PHY 归位（host_off 软重启后 Device 不枚举修复）—
 *
 * StickS3 等 SHARED_PHY 拓扑上 USB-OTG 与 USB-Serial-JTAG 共用同一个内置
 * FSLS PHY，归属由 RTC 域寄存器 sw_usb_phy_sel 决定（0=Serial-JTAG,
 * 1=OTG Wrap）。数字复位（esp_restart / 看门狗 / USB_UART_CHIP_RESET /
 * panic）不清 RTC 域：跑过 Host 后该位残留为 1，重启后 Serial-JTAG 拿不到
 * PHY → PC 不枚举，唯真断电(POR)可解。
 *
 * Device 模式启动时显式把 PHY 申请给 Serial-JTAG：内部会复位 USB WRAP
 *（清掉 Host 残留的 D+/D- 15K 下拉）+ 拨回 mux + 使能 pad 重新枚举。
 * POR 默认态本就归 Serial-JTAG，跳过以免无谓的 USB 闪断。handle 持有
 * 到关机，不释放（释放会关掉 wrap 时钟）。*/
static usb_phy_handle_t s_device_phy;

static void reclaim_usb_phy_for_device(void)
{
    if (board_get_usb_topo() != USB_TOPO_SHARED_PHY || s_usb_host_enabled) {
        return;
    }
    if (esp_rom_get_reset_reason(PRO_CPU_NUM) == RESET_REASON_CHIP_POWER_ON) {
        return;  /* 上电复位：mux 默认归 Serial-JTAG，无需干预 */
    }

    usb_phy_config_t cfg = {
        .controller  = USB_PHY_CTRL_SERIAL_JTAG,
        .target      = USB_PHY_TARGET_INT,
        /* 必须 DEFAULT：SERIAL_JTAG 控制器不允许 OTG set_mode，传 DEVICE 会 abort */
        .otg_mode    = USB_PHY_MODE_DEFAULT,
        .otg_speed   = USB_PHY_SPEED_UNDEFINED,
        .ext_io_conf = NULL,
        .otg_io_conf = NULL,
    };
    esp_err_t r = usb_new_phy(&cfg, &s_device_phy);
    if (r == ESP_OK) {
        ESP_LOGW(TAG, "USB PHY reclaimed for Serial-JTAG (non-POR reset, was held by OTG Host)");
    } else {
        ESP_LOGW(TAG, "USB PHY reclaim failed: %s — power cycle may be needed", esp_err_to_name(r));
    }
}

/* — 生成 SoftAP SSID（AirSerial-XXXX, XXXX = STA MAC 后 4 位）— */
static void make_ap_ssid(void)
{
    uint8_t mac[6] = {0};
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        snprintf(s_ap_ssid, sizeof(s_ap_ssid), "AirSerial-%02X%02X", mac[4], mac[5]);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "AirSerial %s booting on %s (%s)",
             AIRSERIAL_VERSION,
             board_get_info()->name,
             board_get_info()->target);

    /* —— 1. NVS init + crash 恢复 —— */
    {
        esp_err_t ne = nvs_flash_init();
        if (ne == ESP_ERR_NVS_NO_FREE_PAGES || ne == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            nvs_flash_erase();
            nvs_flash_init();
        }
        bridge_crash_try_load_past();
    }

    /* —— 1b. 常驻 RAM 日志环（v0.4.2 /api/diag）——
     * 必须在 bridge_sd_log_start 之前装：先装的是内层钩子，
     * SD 黑匣子后装成外层，两份日志互不干扰。 */
    bridge_logbuf_init();

    /* —— 2. board_init — boot_splash + 状态页 + USB 拓扑检测 —— */
    ESP_ERROR_CHECK(board_init());
    /* board_init 内部调了 board_detect_usb_topo()，现在 board_get_usb_topo() 有值了 */

    /* —— 2b. SD 黑匣子（有 SD 槽且可写才启用；失败静默）—— */
    bridge_sd_log_start("/sdcard");

    /* —— 3. USB Host flag —— */
    load_usb_host_flag();
#ifdef AIRSERIAL_FORCE_USB_HOST
    ESP_LOGW(TAG, "=== BUILD FLAG: Forcing USB Host ON ===");
    s_usb_host_enabled = true;
#endif

    /* —— 3.5 SHARED_PHY Device 模式：把 PHY 从 Host 残留态领回 Serial-JTAG —— */
    /* 必须在任何后续 USB 输出依赖之前；Host 模式时跳过（host_init 自己会配 PHY）*/
    reclaim_usb_phy_for_device();

    /* —— 3. bridge_core 子系统 —— */
    /* bridge_serial_init 必须有 transport，先传 dummy send，UART/USB Host 会热替换 */
    ESP_ERROR_CHECK(bridge_serial_init(&s_dummy_transport));

    /* —— 3b. UART transport（默认 115200 8N1，引脚由 bridge_uart.h 按板分叉）—— */
    /* 默认启用：简单可靠，不需要 USB Host 模式，CP2104/Downloader Kit 一插就通 */
    {
        esp_err_t u = bridge_uart_init();
        if (u == ESP_OK) {
            ESP_LOGI(TAG, "UART transport READY (115200 8N1)");
        } else {
            ESP_LOGW(TAG, "UART init failed: %s — stay with dummy transport", esp_err_to_name(u));
        }
    }
    /* tcp/rfc2217/mdns 无 init，portal_mgr 任务里按连接状态 start */

    /* RFC2217 + TCP 共用统一的 client 协调器（portal pause/resume + WiFi 省电）
     *
     * Runtime 检测 PSRAM：esp_psram_is_initialized() → 有 PSRAM
     *   有 PSRAM → s_portal_autopause=false → portal 永不因 bridge client 而停
     *   无 PSRAM → s_portal_autopause=true  → 有 client 时停 portal 省 ~20KB
     * 用 esp_psram_is_initialized() 而非 heap_caps_get_free_size(MALLOC_CAP_SPIRAM)
     *   因为 SPIRAM_USE_MEMMAP=y 但 USE_MALLOC=n 时 heap_caps 看不到 PSRAM，
     *   而 esp_psram_is_initialized() 是 bootloader init 后就靠谱的硬件检测。*/
#if CONFIG_SPIRAM
    s_portal_autopause = !esp_psram_is_initialized();
    ESP_LOGI(TAG, "portal auto-pause = %s (%s PSRAM, size=%d KB)",
             s_portal_autopause ? "ON" : "off",
             s_portal_autopause ? "no" : "has",
             esp_psram_get_size() / 1024);
#else
    /* 编译期无 PSRAM（Cardputer ADV 等 S3FN8 板）：portal 自动暂停省 RAM */
    s_portal_autopause = true;
    ESP_LOGI(TAG, "portal auto-pause = ON (no PSRAM, compile-time)");
#endif

    s_portal_resume_timer = xTimerCreate("portal_resume", pdMS_TO_TICKS(10000),
                                          pdFALSE, NULL, portal_resume_timer_cb);
    /* /api/diag 日志尾部缓冲互斥（portal 起来后才可能被请求） */
    s_diag_log_lock = xSemaphoreCreateMutex();
    bridge_rfc2217_set_client_callback(bridge_client_cb, (void *)"rfc2217");
    bridge_tcp_set_client_callback(bridge_client_cb, (void *)"tcp");

    /* RFC2217 带外控制回调：SET_BAUDRATE → bridge_uart，DTR/RTS 占位 */
    bridge_rfc2217_set_ctrl_callback(rfc2217_ctrl_cb, NULL);

    /* —— 3c. 板级键盘（Cardputer ADV TCA8418；其他板弱符号 NOT_SUPPORTED）——
     * 按键字节流直接写 bridge_serial TX 环，送达当前 active transport（USB CDC / UART） */
    if (board_kbd_is_supported()) {
        esp_err_t k = board_kbd_init(kbd_to_serial, NULL);
        if (k == ESP_OK) {
            ESP_LOGI(TAG, "keyboard ready");
        } else {
            ESP_LOGW(TAG, "keyboard init failed: %s", esp_err_to_name(k));
        }
    }

    /* —— 4. WiFi —— */
    esp_err_t wifi_ret = bridge_wifi_init();
    if (wifi_ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init failed: %s", esp_err_to_name(wifi_ret));
    } else {
        /* DHCP hostname + SoftAP SSID：AirSerial-XXXX（XXXX = STA MAC 后 4 位）*/
        uint8_t mac[6] = {0};
        char hostname[32] = {0};
        esp_wifi_get_mac(WIFI_IF_STA, mac);
        snprintf(hostname, sizeof(hostname), "AirSerial-%02X%02X", mac[4], mac[5]);
        make_ap_ssid();  /* 复用同一 MAC 段 */

        esp_netif_t *sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (sta_netif) {
            esp_err_t hret = esp_netif_set_hostname(sta_netif, hostname);
            ESP_LOGI(TAG, "DHCP hostname: '%s' -> %s", hostname, esp_err_to_name(hret));
        }

        bridge_wifi_cred_t creds[BRIDGE_WIFI_MAX_CREDS];
        int nc = bridge_wifi_load_all_creds(creds, BRIDGE_WIFI_MAX_CREDS);

        if (nc > 0) {
            ESP_LOGI(TAG, "boot: %d saved creds, scan-first connect", nc);
            bridge_wifi_boot_connect_scan_first();
        } else {
            ESP_LOGI(TAG, "no saved creds → open SoftAP");
            ESP_ERROR_CHECK(bridge_wifi_ap_start(s_ap_ssid, NULL));
        }

        /* Portal + USB Host handlers — 无论 AP 还是 STA 模式都必须启动！
         * 之前的 bug：STA 模式有保存凭证时完全跳过 portal → HTTP server 挂了 */
        ESP_LOGI(TAG, "starting web portal + USB Host handlers");
        bridge_web_portal_start(s_ap_ssid, bridge_wifi_ap_is_active() ? "192.168.4.1" : bridge_wifi_get_ip_str());
        register_extra_uris();
    }

    /* —— 5. USB Host —— */
    if (!s_usb_host_enabled) {
        ESP_LOGI(TAG, "USB Host init SKIPPED (default safe)");
        ESP_LOGI(TAG, "  → Device mode, USB-Serial-JTAG stays available");
    } else {
        ESP_LOGW(TAG, "=== USB Host ENABLED — switching PHY to OTG Host ===");
        if (board_usb_host_init_safe()) {
            ESP_LOGI(TAG, "  → INDEPENDENT topo: console survives PHY switch ✅");
        } else {
            ESP_LOGW(TAG, "  → SHARED_PHY topo: CONSOLE WILL DISCONNECT after usb_host_install() ⚠️");
            ESP_LOGW(TAG, "  → Last message before console dies...");
            vTaskDelay(pdMS_TO_TICKS(500));  /* 等日志刷出来 */
        }
        ESP_LOGW(TAG, "  → POST /api/usb/host_off + reboot to recover Device mode");

        /* 板级 Host 前置准备（PowerHub: 开 PC_USB 5V + USB Switch 切正面口；
         * 其他板弱符号空实现）*/
        esp_err_t prep = board_usb_host_prepare();
        if (prep != ESP_OK) {
            ESP_LOGE(TAG, "board_usb_host_prepare failed: %s — Host init aborted",
                     esp_err_to_name(prep));
        } else if (bridge_usb_host_init() == ESP_OK) {
            bridge_usb_host_set_disconnect_callback(cdc_disconnect_cb, NULL);
            /* open 全权交给 cdc_retry_task——boot 不做同步 open，
             * 避免无设备/错口时 app_main 白等数秒拖慢 WiFi/UI 起动 */
            ESP_LOGI(TAG, "USB Host ready — CDC open deferred to retry task");
            BaseType_t ok = xTaskCreate(cdc_retry_task, "cdc_retry", 3072, NULL, 3, &s_cdc_retry_task_hdl);
            if (ok != pdPASS) ESP_LOGE(TAG, "cdc_retry task create failed");
        } else {
            ESP_LOGE(TAG, "USB Host init FAILED — stay with UART transport");
        }
    }

    /* —— UI update: Host 状态 —— */
    ui_view_manager_set_host_state(s_usb_host_enabled, bridge_usb_host_is_open() ? 1 : 0);

    /* —— 6. portal_mgr 任务 —— */
    {
        static uint16_t s_tcp_port = 3333;
        BaseType_t ok = xTaskCreate(portal_mgr_task, "portal_mgr", 4096,
                                    &s_tcp_port, 4, NULL);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "portal_mgr task create failed");
            if (bridge_wifi_is_connected()) {
                (void)bridge_tcp_start(s_tcp_port);
                (void)bridge_rfc2217_start(s_tcp_port + 1);
                (void)bridge_mdns_start(s_tcp_port, s_tcp_port + 1);
            }
        }
    }

    /* —— 7. headless 板状态灯语义（PowerHub WS2812；其他板空驱动，不建任务）—— */
    if (board_get_tier() == BOARD_TIER_0_HEADLESS) {
        BaseType_t ok = xTaskCreate(led_sem_task, "led_sem", 2048, NULL, 1, NULL);
        if (ok != pdPASS) ESP_LOGE(TAG, "led_sem task create failed");
    }

    ESP_LOGI(TAG, "========== AirSerial boot complete ==========");
    ESP_LOGI(TAG, "  board:    %s (%s)", board_get_info()->name, board_get_info()->target);
    ESP_LOGI(TAG, "  wifi:     %s", bridge_wifi_is_connected() ? "connected" : "AP mode");
    ESP_LOGI(TAG, "  usb_host: %s", s_usb_host_enabled ? "ENABLED (risky)" : "OFF (safe default)");
    ESP_LOGI(TAG, "  monitor:  USB-Serial-JTAG available");
    ESP_LOGI(TAG, "==============================================");
}
