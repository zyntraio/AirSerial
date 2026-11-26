/*
 * tca8418.h — TCA8418 键盘矩阵驱动（Cardputer ADV 专用）
 *
 * 硬件：TCA8418 @ I2C 0x34，7x8 矩阵，SDA/SCL/INT 可配
 * 输出：按键事件 → 修饰键状态机 → ASCII / VT100 控制序列回调
 *
 * 本驱动只暴露 init，事件处理在内部 task 完成。
 */
#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 键盘输入回调：按键产生的字节流（ASCII / VT100 控制序列）
 * 注意：回调在 task 上下文执行，可以做阻塞 I/O（如 bridge_serial_write） */
typedef void (*tca8418_input_fn_t)(const uint8_t *data, int len, void *arg);

/* 初始化 TCA8418 键盘
 * sda_gpio/scl_gpio: I2C 引脚
 * int_gpio:          中断引脚（active-low，NEGEDGE）
 * cb:                按键输出回调（NULL 则只初始化不输出）
 * arg:               回调用户参数
 */
esp_err_t tca8418_init(int sda_gpio, int scl_gpio, int int_gpio,
                       tca8418_input_fn_t cb, void *arg);

/* 查询 Shift/Fn 锁定状态（UI 状态指示用）
 * 返回 false 表示驱动未初始化 */
bool tca8418_lock_query(bool *shift_locked, bool *fn_locked);

#ifdef __cplusplus
}
#endif
