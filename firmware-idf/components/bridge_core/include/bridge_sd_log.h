/*
 * bridge_sd_log.h —— SD 黑匣子：运行日志落盘（可选特性）
 *
 * 有 SD 槽且可写的板启用；无 SD / 未插卡 / 挂载失败一律静默跳过。
 * 启用后所有 ESP_LOG 输出除 console 外同时追加到 <dir>/airserial.log，
 * 超过 1MB 轮转为 airserial.log.1（只保留一份历史）。
 */
#pragma once

#include <stdbool.h>

/* 尝试在 dir 下启用日志落盘。成功返回 true；任何失败返回 false 且不影响启动。 */
bool bridge_sd_log_start(const char *dir);

/* 是否已启用 */
bool bridge_sd_log_active(void);

/* 强制刷盘（正常流程退出前调用） */
void bridge_sd_log_flush(void);

/* 关闭并恢复原 vprintf */
void bridge_sd_log_stop(void);
