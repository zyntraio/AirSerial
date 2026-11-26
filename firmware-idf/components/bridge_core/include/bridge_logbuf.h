/*
 * bridge_logbuf —— 常驻 RAM 日志环（v0.4.2 诊断导出用）
 *
 * 与 bridge_sd_log 的区别：
 *   - bridge_sd_log 只有 SD 挂载成功才装钩子（无 SD 板没有日志）；
 *   - 本模块永远启用，钩在 esp_log_set_vprintf 链上，只保留最近 4KB 日志，
 *     供 GET /api/diag 打包成文本下载——无 SD 板也能带走现场日志。
 *
 * 设计取舍：
 *   - 日志调用点只做格式化 + 入环，绝不做 I/O；
 *   - 取不到锁直接丢弃（优先保证串口桥/HTTP 不被日志拖住）；
 *   - 静态缓冲，不占堆；行>160 字节截断（诊断看尾部足够）。
 *
 * 与 bridge_sd_log 的叠加顺序：本模块必须先 init（内层），sd_log 后 init
 * （外层）。这样 sd_log 的 prev 指向本模块钩子，两份日志都能拿到。
 */
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* app_main 早期调用一次（NVS init 后、bridge_sd_log_start 之前）。重复调用无副作用 */
void bridge_logbuf_init(void);

/* 复制最近 cap-1 字节日志到 out（始终 0 结尾），返回实际字节数。
 * 调用者提供 out（建议 4KB），不可传 NULL。 */
size_t bridge_logbuf_snapshot(char *out, size_t cap);

#ifdef __cplusplus
}
#endif
