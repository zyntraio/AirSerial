/*
 * ui_view_manager — StickS3 240x135 横屏 UI
 *
 * 双字体: AsciiFont8x16 (大字体, STATUS) + Adafruit 5x7 (小字体, TERMINAL)
 * 单一 UI task 独占 LCD，整块 framebuffer → 单次 draw_bitmap
 */

#include "ui_view_manager.h"
#include "sdkconfig.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_psram.h"
#include "esp_heap_caps.h"
#include "bridge_uart.h"
#include "bridge_usb_host.h"
#include "bridge_tcp.h"
#include "bridge_rfc2217.h"
#include "board.h"
#include "app_version.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"

#include <string.h>
#include <stdio.h>

/* — 按键 GPIO 按板分叉 —
 * StickS3/N16R8: KEY1=G11, KEY2=G12（G12 做 STATUS/TERMINAL 切换）
 * Cardputer ADV: 仅 BtnA=G0（顶部按键，兼下载模式），单键切换
 * PowerHub: 无按键（headless）——注意 GPIO_NUM_x 是枚举不是宏，
 * 预处理判断必须靠 CONFIG_BOARD_TYPE，不能直接 #if GPIO */
#if defined(CONFIG_BOARD_TYPE_CARD_PUTER_ADV)
#define UI_KEY_TOGGLE_GPIO   0
#define UI_KEY_TOGGLE_NAME   "BtnG0"
#define UI_HAS_TOGGLE_KEY    1
#define UI_TIER1_TERMINAL    1   /* 有键盘：全屏终端（7 行输出 + 1 行输入） */
#elif defined(CONFIG_BOARD_TYPE_POWERHUB)
#define UI_KEY_TOGGLE_GPIO   (-1)
#define UI_KEY_TOGGLE_NAME   "none"
#define UI_HAS_TOGGLE_KEY    0
#define UI_TIER1_TERMINAL    0
#else
#define UI_KEY_TOGGLE_GPIO   12
#define UI_KEY_TOGGLE_NAME   "KEY2"
#define UI_HAS_TOGGLE_KEY    1
#define UI_TIER1_TERMINAL    0
#endif

/* — 8x16 字体（M5GFX Ascii8x16.h, PROGMEM）— */
#define PROGMEM
#include "Ascii8x16.h"

/* — 5x7 字体（M5GFX glcdfont.h, 256 字符 0x00-0xFF, 列优先, PROGMEM）— */
#include "glcdfont.h"

#define TAG "ui_view"

/* — 屏幕参数（横屏 240×135）— */
static int  s_hres = 240;
static int  s_vres = 135;
static void *s_panel = NULL;

/* — 全局状态 — */
typedef struct {
    ui_wifi_mode_t wifi_mode;   /* AP / STA_CONNECTED / STA_DISCONNECTED */
    char  wifi_ip[16];          /* STA 连上时的 IP, AP 时显示 192.168.4.1 */
    bool  host_on;              /* USB Host 开关 */
    int   cdc_count;            /* USB Host 枚举到的 CDC 设备数 */
    int   tcp_conns;            /* TCP 客户端连接数 */
    int   rfc2217_conns;        /* RFC2217 客户端连接数 */
    uint32_t uart_baud;         /* 当前 UART 波特率 */
    int   psram_free_kb;        /* PSRAM 剩余 KB（无 PSRAM = -1）*/
} s_status_t;

static s_status_t s_st = { .wifi_mode = UI_WIFI_STA_DISCONNECTED,
                           .wifi_ip = "-", .host_on = false, .cdc_count = 0,
                           .tcp_conns = 0, .rfc2217_conns = 0 };

/* — TERMINAL view 行缓冲（小字体 5x7: 40 chars/line × 16 lines）— */
#define TERM_MAX_ROWS 64
#define TERM_SLOTS    (TERM_MAX_ROWS + 1)  /* 多留一格给"正在写入的空行" */
#define TERM_MAX_COLS 40
static char s_term_buf[TERM_SLOTS][TERM_MAX_COLS + 1];
static int  s_term_head = 0;
static int  s_term_used = 0;
static int  s_term_col  = 0;
/* 实际换行宽度：Tier1（8x16 大字）= 30 列，其余（5x7 小字）= 40 列 */
static int  s_term_cols = TERM_MAX_COLS;

#if UI_TIER1_TERMINAL
/* — Tier1 输入行：8x16 共 30 列，1 列提示符 + 29 列内容 — */
#define T1_COLS       40     /* 输出区 5x7：40 列 */
#define T1_OUT_ROWS   14     /* 输出区 14 行（14*8 = 112px） */
#define T1_IN_COLS    30     /* 输入行 8x16：30 列 */
#define T1_IN_ROW     7      /* 输入行 8x16 的 y = 7*16 = 112px */
#define T1_INPUT_MAX  128    /* 输入缓冲区（整条命令） */
#define T1_VIEW_COLS  25     /* 输入行可见列数（右侧 4 列留给锁定框） */
#define T1_HIST_MAX   8

static char s_input[T1_INPUT_MAX + 1];
static int  s_input_len;
static int  s_input_cur;
static char s_hist[T1_HIST_MAX][T1_INPUT_MAX + 1];
static int  s_hist_count;
static int  s_hist_idx;      /* == s_hist_count 表示当前正在编辑新行 */
static int  s_esc_state;     /* 0=普通 1=ESC 2=ESC[ 3=ESC[<数字> */
static int  s_esc_num;       /* CSI 参数字（3=Delete, 5=PageUp, 6=PageDown）*/
static TickType_t s_esc_tick;/* 收到 ESC 的时刻（用于单独 ESC 的超时转发）*/
static int  s_scroll;        /* 输出区回看偏移（行），0 = 实时 */
static bool s_last_shift;    /* 锁定状态快照：修饰键不产生字节，主循环轮询变化 */
static bool s_last_fn;

/* 键盘输入 ring：kbd task 生产 → ui task 消费（framebuffer 只允许 ui task 碰） */
#define KBD_RING_SIZE 128
static uint8_t s_kbd_ring[KBD_RING_SIZE];
static volatile int s_kbd_wr, s_kbd_rd;
#endif

/* — lock-free 串口 ring buffer — */
#define SERIAL_RING_SIZE 2048
static uint8_t  s_serial_ring[SERIAL_RING_SIZE];
static volatile int s_ring_wr = 0;
static volatile int s_ring_rd = 0;

static inline int ring_writable(void) {
    int w = s_ring_wr, r = s_ring_rd;
    if (w >= r) return SERIAL_RING_SIZE - (w - r) - 1;
    return r - w - 1;
}
static inline int ring_readable(void) {
    int w = s_ring_wr, r = s_ring_rd;
    if (w >= r) return w - r;
    return SERIAL_RING_SIZE - r + w;
}
static void ring_write(const uint8_t *data, int len) {
    if (ring_writable() < len) {
        int drop = len - ring_writable();
        s_ring_rd = (s_ring_rd + drop) % SERIAL_RING_SIZE;
    }
    for (int i = 0; i < len; i++) {
        s_serial_ring[s_ring_wr] = data[i];
        s_ring_wr = (s_ring_wr + 1) % SERIAL_RING_SIZE;
    }
}
static int ring_read(uint8_t *dst, int max) {
    int n = ring_readable();
    if (n > max) n = max;
    for (int i = 0; i < n; i++) {
        dst[i] = s_serial_ring[s_ring_rd];
        s_ring_rd = (s_ring_rd + 1) % SERIAL_RING_SIZE;
    }
    return n;
}

/* — FreeRTOS — */
typedef enum { EVT_KEY, EVT_REFRESH, EVT_KBD } ui_evt_t;
static QueueHandle_t s_evt_queue;
static TimerHandle_t s_status_timer;
static TaskHandle_t  s_ui_task;
static volatile ui_view_t s_current_view = VIEW_BOOT;

typedef struct { ui_evt_t type; int key_gpio; } ui_event_msg_t;

static void IRAM_ATTR key_isr_handler(void *arg) {
    int gpio_num = (int)(intptr_t)arg;
    ui_event_msg_t msg = { .type = EVT_KEY, .key_gpio = gpio_num };
    BaseType_t high = pdFALSE;
    xQueueSendFromISR(s_evt_queue, &msg, &high);
    if (high) portYIELD_FROM_ISR();
}

/* — RGB565 颜色 — */
#define CGA_BG          0x0000
#define CGA_FG_NORMAL   0x03E0
#define CGA_FG_OK       0x07E0   /* 纯绿, M5Launcher 标准 */
#define CGA_FG_ERROR    0xF800
#define CGA_FG_WARN     0xFFE0
#define CGA_FG_HUD      0x07FF
#define CGA_FG_DIM      0x7BEF
#define CGA_FG_TITLE    0xFFFF

/* — Framebuffer — */
static uint16_t s_fb[240 * 135];

/* — ========= 绘制原语 ========= — */
static inline void set_px(int x, int y, uint16_t color) {
    if ((unsigned)x < (unsigned)s_hres && (unsigned)y < (unsigned)s_vres)
        s_fb[y * s_hres + x] = color;
}

static void clear_fb(uint16_t color) {
    for (int i = 0; i < s_hres * s_vres; i++) s_fb[i] = color;
}

static void draw_hline(int y, uint16_t color) {
    if ((unsigned)y >= (unsigned)s_vres) return;
    for (int x = 0; x < s_hres; x++) s_fb[y * s_hres + x] = color;
}

static void flush_screen(void) {
    if (!s_panel) return;
    esp_lcd_panel_draw_bitmap((esp_lcd_panel_handle_t)s_panel,
                              0, 0, s_hres, s_vres, (uint8_t *)s_fb);
}

/* — ========= 8x16 大字体绘制（STATUS view 用）—
 * FontLib8x16: 256 字符, 16 字节/字符
 * 字符索引 = char code (0x00-0xFF) — 0x20=space 在 index 32
 * 行优先: glyph[row], bit7=左, bit0=右
 * 8px 宽 × 16px 高 — 240/8 = 30 列, 135/16 = 8 行
 * 为了更好看，每行加 2px gap — 实际用 8px char + 2px gap = 10px/char
 * 240/10 = 24 列，正好整数！ */
#define F8X16_W  8
#define F8X16_H  16
#define F8X16_GAP 2   /* 字符间距 */
#define F8X16_PITCH (F8X16_W + F8X16_GAP)  /* 10px per char */
#define F8X16_COLS 24 /* 240 / 10 */
#define F8X16_ROWS 8  /* 135 / 16 = 8.4 → 8行，底部留 7px */

static void draw_char_8x16(int col, int row, char c, uint16_t color) {
    if (col < 0 || col >= F8X16_COLS) return;
    if (row < 0 || row >= F8X16_ROWS) return;

    /* FontLib8x16 直接用 char code 做 index */
    const uint8_t *glyph = &FontLib8x16[(uint8_t)c * F8X16_H];

    int x_start = col * F8X16_PITCH;
    int y_start = row * F8X16_H;

    for (int r = 0; r < F8X16_H; r++) {
        uint8_t row_data = glyph[r];
        for (int bit = 0; bit < F8X16_W; bit++) {
            /* bit7 = leftmost pixel */
            if (row_data & (0x80 >> bit)) {
                set_px(x_start + bit, y_start + r, color);
            }
        }
    }
}

static void draw_string_8x16(int col, int row, const char *str, uint16_t color) {
    while (*str && col < F8X16_COLS) {
        draw_char_8x16(col, row, *str++, color);
        col++;
    }
}

/* — Tier1 专用：8x16 等宽（8px pitch = 30 列），字符紧排无间隙 — */
static void draw_char_8x16_p(int col, int row, char c, uint16_t color,
                             int pitch, int max_cols) {
    if (col < 0 || col >= max_cols || row < 0) return;
    const uint8_t *glyph = &FontLib8x16[(uint8_t)c * F8X16_H];
    int x_start = col * pitch;
    int y_start = row * F8X16_H;
    for (int r = 0; r < F8X16_H; r++) {
        uint8_t row_data = glyph[r];
        for (int bit = 0; bit < F8X16_W; bit++) {
            if (row_data & (0x80 >> bit))
                set_px(x_start + bit, y_start + r, color);
        }
    }
}

/* — ========= 5x7 小字体绘制（TERMINAL view 用）—
 * M5GFX glcdfont.h: 256 字符 (0x00-0xFF), 5 字节/字符，列优先
 * 索引: (uint8_t)c * 5, bit0=top (Adafruit 标准)
 * 5px 宽 + 1px gap = 6px, 8px 行高
 * 240/6 = 40 列, 135/8 = 16 行 */
#define F5X7_W  5
#define F5X7_H  8
#define F5X7_PITCH 6   /* 5+1 */
#define F5X7_COLS 40   /* 240/6 */
#define F5X7_ROWS 16   /* 135/8 = 16.8 → 16 */

static void draw_char_5x7(int col, int row, char c, uint16_t color) {
    if (col < 0 || col >= F5X7_COLS) return;
    /* row 边界放宽，set_px 会 clip 超出屏幕的像素 */
    if (row < 0) return;

    /* M5GFX glcdfont.h: 256 字符从 0x00 开始, 数组名 font[] */
    const uint8_t *glyph = &font[(uint8_t)c * 5];
    int x_start = col * F5X7_PITCH;
    int y_start = row * F5X7_H;

    for (int col_idx = 0; col_idx < F5X7_W; col_idx++) {
        uint8_t col_data = glyph[col_idx];
        for (int row_idx = 0; row_idx < F5X7_H; row_idx++) {
            /* Adafruit glcdfont: 列优先, bit0=top */
            if (col_data & (0x01 << row_idx)) {
                set_px(x_start + col_idx, y_start + row_idx, color);
            }
        }
    }
}

static void draw_string_5x7(int col, int row, const char *str, uint16_t color) {
    while (*str && col < F5X7_COLS) {
        draw_char_5x7(col, row, *str++, color);
        col++;
    }
}

/* 像素坐标版 5x7（状态框内用，不受 40 列网格限制） */
static void draw_char_5x7_px(int x_start, int y_start, char c, uint16_t color) {
    const uint8_t *glyph = &font[(uint8_t)c * 5];
    for (int col_idx = 0; col_idx < F5X7_W; col_idx++) {
        uint8_t col_data = glyph[col_idx];
        for (int row_idx = 0; row_idx < F5X7_H; row_idx++) {
            if (col_data & (0x01 << row_idx))
                set_px(x_start + col_idx, y_start + row_idx, color);
        }
    }
}

/* — ========= STATUS view ========= —
 * 布局 (240×135 横屏):
 *   row 0-3: 8x16 大字 (WiFi/Host/TCP 状态)
 *   底部 1 行: 5x7 小字提示 ([KEY2]=Terminal)
 *   中间自动留白 */
static void render_status_view(void) {
    clear_fb(CGA_BG);

    /* 标题 + 状态行: 8x16 大字。标题 = AirSerial-<MAC 后四位>，多机同网一眼区分 */
    uint8_t s_mac[6];
    esp_read_mac(s_mac, ESP_MAC_WIFI_STA);
    char title[24];
    snprintf(title, sizeof(title), "AirSerial-%02X%02X", s_mac[4], s_mac[5]);
    int title_col = (F8X16_COLS - (int)strlen(title)) / 2;
    if (title_col < 0) title_col = 0;
    draw_string_8x16(title_col, 0, title, CGA_FG_TITLE);

    char line[32];
    uint16_t wifi_color;
    const char *wifi_label;
    switch (s_st.wifi_mode) {
    case UI_WIFI_AP:
        wifi_color = CGA_FG_WARN;     /* 黄色 */
        wifi_label = "AP: 192.168.4.1";
        break;
    case UI_WIFI_STA_CONNECTED:
        wifi_color = CGA_FG_OK;       /* 绿色 */
        snprintf(line, sizeof(line), "IP: %s", s_st.wifi_ip);
        wifi_label = line;
        break;
    default: /* UI_WIFI_STA_DISCONNECTED */
        wifi_color = CGA_FG_ERROR;    /* 红色 */
        wifi_label = "IP: ---.---.---.---";
        break;
    }
    draw_string_8x16(0, 1, wifi_label, wifi_color);

    snprintf(line, sizeof(line), "Host: %s CDC:%d",
             s_st.host_on ? "ON " : "OFF", s_st.cdc_count);
    draw_string_8x16(0, 2, line, s_st.host_on ? CGA_FG_OK : CGA_FG_ERROR);

    snprintf(line, sizeof(line), "TCP:%d RFC2217:%d",
             s_st.tcp_conns, s_st.rfc2217_conns);
    draw_string_8x16(0, 3, line, CGA_FG_WARN);

    /* 波特率 + PSRAM free 合并为大字 row 4 */
    if (s_st.psram_free_kb >= 0) {
        snprintf(line, sizeof(line), "%lubd PSRAM:%dK",
                 (unsigned long)s_st.uart_baud, s_st.psram_free_kb);
    } else {
        snprintf(line, sizeof(line), "%lubd PSRAM:none",
                 (unsigned long)s_st.uart_baud);
    }
    draw_string_8x16(0, 4, line, CGA_FG_HUD);

    /* 底部提示: 5x7 小字, 版本号在前, 落底 (row 16 → y=128~135, 刚好贴边) */
    char hint[64];
    snprintf(hint, sizeof(hint), "%s   [%s]=Terminal", AIRSERIAL_VERSION, UI_KEY_TOGGLE_NAME);
    int hint_len = (int)strlen(hint);
    int hint_col = (F5X7_COLS - hint_len) / 2;
    if (hint_col < 0) hint_col = 0;
    int hint_row = F5X7_ROWS;   /* row 16, y=128, 落底 */
    draw_string_5x7(hint_col, hint_row, hint, CGA_FG_DIM);

    flush_screen();
}

/* — ========= TERMINAL view（小字体密排）— */
static void render_terminal_view(void) {
    clear_fb(CGA_BG);

    /* 标题条 */
    char title[64];
    snprintf(title, sizeof(title), "=== Terminal [%s]=Status ===", UI_KEY_TOGGLE_NAME);
    /* 用 5x7 字体写标题，240px 宽正好 40 字符 */
    for (int c = 0; title[c] && c < F5X7_COLS; c++)
        draw_char_5x7(c, 0, title[c], CGA_FG_HUD);

    /* 分隔 */
    for (int y = F5X7_H; y < F5X7_H + 1; y++) draw_hline(y, CGA_FG_HUD);

    if (s_term_used == 0) {
        const char *wait = "(waiting for serial data...)";
        draw_string_5x7(0, 2, wait, CGA_FG_DIM);
    } else {
        /* 显示最后 F5X7_ROWS - 2 = 14 行历史 */
        int display_rows = F5X7_ROWS - 2;
        int start = s_term_head - display_rows + 1;
        if (start < 0) start += TERM_SLOTS;
        for (int i = 0; i < display_rows && i < s_term_used; i++) {
            int buf_idx = (start + i) % TERM_SLOTS;
            draw_string_5x7(0, 2 + i, s_term_buf[buf_idx], CGA_FG_OK);
        }
    }

    flush_screen();
}

/* — ========= 串口输出解析（控制符 + ANSI 转义序列）=========
 * 所有视图共用：
 *   \r  回列 0 并清行（esptool 进度条原地覆盖，不再刷屏换行）
 *   \b  退一格并擦字符
 *   \t  推进到 4 列制表位
 *   ESC 序列整体吞掉（CSI / OSC / 两字节转义），不再把 "[0;32m" 当正文 */
#define TERM_ESC_IDLE    0
#define TERM_ESC_ESC     1   /* 收到 ESC */
#define TERM_ESC_CSI     2   /* ESC [ ... */
#define TERM_ESC_OSC     3   /* ESC ] ... 到 BEL / ST */
#define TERM_ESC_OSC_ESC 4   /* OSC 内收到 ESC，等 '\\' */
#define TERM_ESC_INTER   5   /* ESC ( / ) / # 等两字节转义 */

static int s_term_esc = TERM_ESC_IDLE;

static void term_newline(void) {
    s_term_head = (s_term_head + 1) % TERM_SLOTS;
    if (s_term_used < TERM_MAX_ROWS) s_term_used++;
    s_term_col = 0;
    memset(s_term_buf[s_term_head], 0, TERM_MAX_COLS + 1);
#if UI_TIER1_TERMINAL
    /* 正在回看时新行到达：偏移跟着加，保持窗口内容不漂移 */
    if (s_scroll > 0) s_scroll++;
#endif
}

static void term_putc(uint8_t ch) {
    if (s_term_col >= s_term_cols) term_newline();   /* 长行折行 */
    s_term_buf[s_term_head][s_term_col++] = (char)ch;
    s_term_buf[s_term_head][s_term_col] = '\0';
}

/* 消费一个串口字节；返回是否有可见内容变化 */
static bool term_feed(uint8_t ch) {
    switch (s_term_esc) {
    case TERM_ESC_ESC:
        if (ch == '[') { s_term_esc = TERM_ESC_CSI; return false; }
        if (ch == ']') { s_term_esc = TERM_ESC_OSC; return false; }
        if (ch >= 0x20 && ch <= 0x2F) { s_term_esc = TERM_ESC_INTER; return false; }
        s_term_esc = TERM_ESC_IDLE;
        return false;
    case TERM_ESC_CSI:
        /* 参数 0x20~0x3F 全吞，遇最终字节 0x40~0x7E 结束；
         * 遇到 ESC 重新开始，遇到其它控制字节中止（防止序列吞掉正文） */
        if (ch == 0x1B) { s_term_esc = TERM_ESC_ESC; return false; }
        if (ch < 0x20) { s_term_esc = TERM_ESC_IDLE; return false; }
        if (ch >= 0x40 && ch <= 0x7E) s_term_esc = TERM_ESC_IDLE;
        return false;
    case TERM_ESC_OSC:
        if (ch == 0x07) s_term_esc = TERM_ESC_IDLE;
        else if (ch == 0x1B) s_term_esc = TERM_ESC_OSC_ESC;
        else if (ch < 0x20) s_term_esc = TERM_ESC_IDLE;   /* 未终结则中止 */
        return false;
    case TERM_ESC_OSC_ESC:
        s_term_esc = (ch == '\\') ? TERM_ESC_IDLE : TERM_ESC_OSC;
        return false;
    case TERM_ESC_INTER:
        s_term_esc = TERM_ESC_IDLE;
        return false;
    default:
        break;
    }

    if (ch == 0x1B) { s_term_esc = TERM_ESC_ESC; return false; }

    switch (ch) {
    case '\n':
        term_newline();
        return true;
    case '\r':
        /* 只回列 0，不清行：兼容 \r\n 结尾的普通输出；
         * 进度条覆盖由后续 term_putc 逐字符截断，不会残留长行尾巴 */
        s_term_col = 0;
        return true;
    case 0x08:
        if (s_term_col > 0) {
            s_term_buf[s_term_head][--s_term_col] = '\0';
            return true;
        }
        return false;
    case '\t': {
        int next = (s_term_col / 4 + 1) * 4;
        if (next > s_term_cols) next = s_term_cols;
        while (s_term_col < next) term_putc(' ');
        return true;
    }
    default:
        if (ch < 0x20 || ch == 0x7F) return false;
        term_putc(ch);
        return true;
    }
}

static void term_puts(const char *str) {
    while (*str) term_feed((uint8_t)*str++);
}

#if UI_TIER1_TERMINAL
/* — ========= Tier1 全屏终端（8x16, 30 列 × 8 行）=========
 * 行 0-13: 串口输出（5x7, 40 列）
 * 行 7   : 输入行（'>' + 29 列编辑区 + 光标下划线）
 * 无独立 HUD；启动横幅直接写进输出区。 */

/* 右下角锁定状态框：Shift 锁显示 "Aa"，Fn 锁显示 "fn"（横排，贴合键帽标注）。
 * 框位 x=216..238, y=112..134。 */
static void draw_lock_box(void) {
    board_kbd_lock_t st;
    if (!board_kbd_lock_query(&st)) return;

    const int x0 = 216, y0 = 112, x1 = 238, y1 = 134;
    const bool locked = st.shift_locked || st.fn_locked;
    uint16_t frame = locked ? CGA_FG_OK : CGA_FG_DIM;

    for (int x = x0; x <= x1; x++) {
        set_px(x, y0, frame);
        set_px(x, y1, frame);
    }
    for (int y = y0; y <= y1; y++) {
        set_px(x0, y, frame);
        set_px(x1, y, frame);
    }

    if (st.shift_locked || st.fn_locked) {
        /* 两字符横排：5px 字宽 + 1px 间隙 = 11px，框内居中 */
        int tx = x0 + 1 + ((x1 - x0 - 1) - 11) / 2;
        int ty = y0 + 1 + ((y1 - y0 - 1) - F5X7_H) / 2;
        draw_char_5x7_px(tx,     ty, st.shift_locked ? 'A' : 'f', CGA_FG_OK);
        draw_char_5x7_px(tx + 6, ty, st.shift_locked ? 'a' : 'n', CGA_FG_OK);
    }
}

static void render_tier1_view(void) {
    clear_fb(CGA_BG);

    /* 可用总行数 = 已存行数 + 正在写入的空行（ring 多留一格，最老一行不会被挤掉） */
    int total = s_term_used + 1;
    int max_off = total > T1_OUT_ROWS ? total - T1_OUT_ROWS : 0;
    if (s_scroll > max_off) s_scroll = max_off;
    if (s_scroll < 0) s_scroll = 0;

    /* 输出区：回看时窗口上移 s_scroll 行 */
    int shown = total < T1_OUT_ROWS ? total : T1_OUT_ROWS;
    int end = s_term_head - s_scroll;
    while (end < 0) end += TERM_SLOTS;
    int start = end - shown + 1;
    if (start < 0) start += TERM_SLOTS;
    for (int i = 0; i < shown; i++) {
        int idx = (start + i) % TERM_SLOTS;
        const char *line = s_term_buf[idx];
        for (int c = 0; line[c] && c < T1_COLS; c++)
            draw_char_5x7(c, i, line[c], CGA_FG_OK);
    }

    /* 回看指示：右侧 2px 滚动条（实时时隐藏） */
    if (s_scroll > 0 && max_off > 0) {
        int track = T1_OUT_ROWS * F5X7_H;
        int thumb = track * shown / total;
        if (thumb < 6) thumb = 6;
        if (thumb > track) thumb = track;
        int pos = (track - thumb) * (max_off - s_scroll) / max_off;
        for (int y = pos; y < pos + thumb; y++)
            for (int x = 238; x < 240; x++)
                set_px(x, y, CGA_FG_WARN);
    }

    /* 输入行分隔线（第 7 行上方） */
    for (int y = T1_IN_ROW * F8X16_H - 1; y < T1_IN_ROW * F8X16_H; y++)
        draw_hline(y, CGA_FG_DIM);

    /* 输入行：'<'（左侧有隐藏内容）或 '>' + 可见窗口 */
    int view_start = (s_input_cur >= T1_VIEW_COLS)
                     ? s_input_cur - (T1_VIEW_COLS - 1) : 0;
    draw_char_8x16_p(0, T1_IN_ROW, view_start > 0 ? '<' : '>',
                     view_start > 0 ? CGA_FG_WARN : CGA_FG_OK, 8, T1_IN_COLS);
    for (int i = view_start, n = 0; i < s_input_len && n < T1_VIEW_COLS;
         i++, n++)
        draw_char_8x16_p(1 + n, T1_IN_ROW, s_input[i], CGA_FG_OK, 8, T1_IN_COLS);

    /* 光标：绿色下划线 2px */
    int cx = (1 + s_input_cur - view_start) * 8;
    int cy = T1_IN_ROW * F8X16_H + F8X16_H - 2;
    for (int dx = 0; dx < 8; dx++)
        for (int dy = 0; dy < 2; dy++)
            set_px(cx + dx, cy + dy, CGA_FG_OK);

    draw_lock_box();

    flush_screen();
}

/* 历史命令：up 取更早，down 取更新 */
static void t1_hist_load(int idx) {
    if (idx < 0 || idx > s_hist_count) return;
    s_hist_idx = idx;
    if (idx == s_hist_count) {           /* 回到正在编辑的空行 */
        s_input[0] = '\0';
        s_input_len = 0;
    } else {
        strlcpy(s_input, s_hist[idx], sizeof(s_input));
        s_input_len = (int)strlen(s_input);
    }
    s_input_cur = s_input_len;
}

/* 光标处插入字符 */
static void t1_insert(char ch) {
    if (s_input_len >= T1_INPUT_MAX) return;
    memmove(&s_input[s_input_cur + 1], &s_input[s_input_cur],
            (size_t)(s_input_len - s_input_cur));
    s_input[s_input_cur] = ch;
    s_input_len++;
    s_input_cur++;
    s_input[s_input_len] = '\0';
}

/* CLI 回复 → 终端输出区（键盘通道） */
static void t1_cli_reply(const char *line, void *arg) {
    (void)arg;
    term_puts(line);
}

/* 回车：回显命令行 → 本地命令分发 → 未命中则发往 active transport → 存历史 */
static void t1_commit(void) {
    char echo[T1_INPUT_MAX + 4];
    snprintf(echo, sizeof(echo), "> %s", s_input);
    term_puts(echo);
    term_newline();

    if (s_input_len > 0) {
        /* 先尝试本地命令（与 RFC2217 / Web WS 共用 bridge_cli_process），
         * 命中则不下发目标板；前缀 "!airsn " 不符时原样穿透。 */
        char line[T1_INPUT_MAX + 2];
        memcpy(line, s_input, (size_t)s_input_len + 1);
        line[s_input_len] = '\n';
        line[s_input_len + 1] = '\0';

        if (!bridge_cli_process(line, t1_cli_reply, NULL, "KBD")) {
            bridge_serial_write((const uint8_t *)s_input, (size_t)s_input_len, 0);
            const uint8_t cr = '\r';
            bridge_serial_write(&cr, 1, 0);
        }

        /* 历史去重（连续相同不重复存） */
        bool dup = (s_hist_count > 0) &&
                   (strcmp(s_hist[s_hist_count - 1], s_input) == 0);
        if (!dup) {
            if (s_hist_count < T1_HIST_MAX) {
                strlcpy(s_hist[s_hist_count], s_input, T1_INPUT_MAX + 1);
                s_hist_count++;
            } else {
                memmove(s_hist[0], s_hist[1],
                        sizeof(s_hist[0]) * (T1_HIST_MAX - 1));
                strlcpy(s_hist[T1_HIST_MAX - 1], s_input, T1_INPUT_MAX + 1);
            }
        }
    }

    s_input[0] = '\0';
    s_input_len = 0;
    s_input_cur = 0;
    s_hist_idx = s_hist_count;
    s_scroll = 0;      /* 回车回到实时视图 */
}

/* 回看翻页：+1 = 往更早（上），-1 = 往更新（下）；0 = 实时 */
static void t1_scroll(int dir) {
    int total = s_term_used + 1;
    int max_off = total > T1_OUT_ROWS ? total - T1_OUT_ROWS : 0;
    s_scroll += dir * (T1_OUT_ROWS - 1);   /* 重叠 1 行，保持上下文连贯 */
    if (s_scroll > max_off) s_scroll = max_off;
    if (s_scroll < 0) s_scroll = 0;
}

/* 处理一个输入字节（ui task 上下文） */
static void t1_process_byte(uint8_t b) {
    /* ANSI 序列：方向键 ESC [ A~D；Delete = ESC [ 3 ~；Fn+[ / Fn+] = 5~/6~ */
    if (s_esc_state == 1) {
        if (b == '[') { s_esc_state = 2; return; }
        /* 其余为 Alt+<键> 的 Meta 序列：ESC + 字符原样转发目标板 */
        if (b >= 0x20 && b <= 0x7E) {
            uint8_t seq[2] = { 0x1B, b };
            bridge_serial_write(seq, 2, 0);
        }
        s_esc_state = 0;
        return;
    }
    if (s_esc_state == 2) {
        if (b >= '0' && b <= '9') { s_esc_num = b - '0'; s_esc_state = 3; return; }
        switch (b) {
        case 'A': s_esc_state = 0; t1_hist_load(s_hist_idx - 1); return;  /* 上 */
        case 'B': s_esc_state = 0; t1_hist_load(s_hist_idx + 1); return;  /* 下 */
        case 'C': s_esc_state = 0;
                  if (s_input_cur < s_input_len) s_input_cur++;
                  return;                                                 /* 右 */
        case 'D': s_esc_state = 0;
                  if (s_input_cur > 0) s_input_cur--;
                  return;                                                 /* 左 */
        default:  s_esc_state = 0; return;
        }
    }
    if (s_esc_state == 3) {
        s_esc_state = 0;
        if (b != '~') return;
        if (s_esc_num == 3) {
            /* 删除光标处字符（Fn+Backspace） */
            if (s_input_cur < s_input_len) {
                memmove(&s_input[s_input_cur], &s_input[s_input_cur + 1],
                        (size_t)(s_input_len - s_input_cur));
                s_input_len--;
            }
        } else if (s_esc_num == 5) {
            t1_scroll(+1);                                    /* PageUp */
        } else if (s_esc_num == 6) {
            t1_scroll(-1);                                    /* PageDown */
        }
        return;
    }
    if (b == 0x1B) { s_esc_state = 1; s_esc_tick = xTaskGetTickCount(); return; }

    if (b == '\r' || b == '\n') {
        t1_commit();
    } else if (b == 0x08 || b == 0x7F) {          /* Backspace */
        if (s_input_cur > 0) {
            memmove(&s_input[s_input_cur - 1], &s_input[s_input_cur],
                    (size_t)(s_input_len - s_input_cur + 1));
            s_input_cur--;
            s_input_len--;
        }
    } else if (b < 0x20) {
        /* Ctrl 组合（0x01~0x1F，含 Ctrl+C/D、Tab）不进输入行，直通目标板 */
        bridge_serial_write(&b, 1, 0);
    } else if (b >= 0x20 && b <= 0x7E) {
        t1_insert((char)b);
    }
}

/* 消费 kbd ring（ui task 上下文），返回是否有改动 */
static bool t1_drain_kbd(void) {
    bool changed = false;
    while (s_kbd_rd != s_kbd_wr) {
        uint8_t b = s_kbd_ring[s_kbd_rd];
        s_kbd_rd = (s_kbd_rd + 1) % KBD_RING_SIZE;
        t1_process_byte(b);
        changed = true;
    }
    return changed;
}
#endif  /* UI_TIER1_TERMINAL */

/* — ========= 主 UI task ========= — */
static void ui_task(void *arg) {
    ui_view_manager_switch(VIEW_BOOT);

    /* === Boot splash：ROADMAP 完整版 AirSerial ASCII art (5x7) === */
    ESP_LOGI(TAG, "Boot splash landscape 240x135...");
    clear_fb(CGA_BG);

    /* ROADMAP §7.3 定稿版: 去掉虚线分隔, 名字一体 */
    static const char *s_logo_lines[] = {
        "   _   _       ",
        "  /_\\ (_)_ _  ",
        " / _ \\| | '_| ",
        "/_/ \\_\\_|_|  ",
        " ___          _      _",
        "/ __| ___ _ _(_)__ _| |",
        "\\__ \\/ -_) '_| / _` | |",
        "|___/\\___|_| |_\\__,_|_|",
    };
    #define LOGO_LINES 8
    #define LOGO_COLS  30

    /* 5x7: pitch=6px, 30×6=180px, 240 居中 → col 5 */
    int logo_col = (F5X7_COLS - LOGO_COLS) / 2;
    /* 9 行 × 8px = 72px, 135 居中 → row 3 (y=24) */
    int logo_row = 3;
    for (int i = 0; i < LOGO_LINES; i++) {
        draw_string_5x7(logo_col, logo_row + i, s_logo_lines[i], CGA_FG_OK);
    }

    flush_screen();
    vTaskDelay(pdMS_TO_TICKS(2000));

    xTimerStart(s_status_timer, 0);

#if UI_TIER1_TERMINAL
    /* Tier1：直接进全屏终端，启动信息写进输出区（无独立 HUD） */
    s_term_cols = T1_COLS;   /* 输出区 5x7 折行宽度 40 列 */
    term_puts(AIRSERIAL_VERSION);
    term_newline();
    term_puts("RFC2217:3334  TCP:3333");
    term_newline();
    term_puts("BtnG0=status Fn=arrows");
    term_newline();
    ui_view_manager_switch(VIEW_TERMINAL);
#else
    ui_view_manager_switch(VIEW_STATUS);
#endif

    /* === 主循环 === */
    ui_event_msg_t msg;
    while (true) {
        if (xQueueReceive(s_evt_queue, &msg, pdMS_TO_TICKS(100))) {
            if (msg.type == EVT_KEY) {
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(msg.key_gpio) == 0) {
                    ESP_LOGI(TAG, "KEY GPIO%d pressed", msg.key_gpio);
                    if (msg.key_gpio == UI_KEY_TOGGLE_GPIO) {
                        ui_view_t next = (s_current_view == VIEW_STATUS) ? VIEW_TERMINAL : VIEW_STATUS;
                        ui_view_manager_switch(next);
                    }
                }
            } else if (msg.type == EVT_REFRESH && s_current_view == VIEW_STATUS) {
                render_status_view();
            } else if (msg.type == EVT_KBD) {
                /* Tier1 输入由下方 drain 统一消费 */
            }
        }

        /* 串口 ring 始终消费（任何视图都不丢字节），只有终端视图才重绘。
         * 每次最多 32×128 字节，避免高吞吐时长时间霸占 ui task。 */
        bool dirty = false;
        for (int chunks = 0; ring_readable() > 0 && chunks < 32; chunks++) {
            uint8_t tmp[128];
            int n = ring_read(tmp, sizeof(tmp));
            for (int i = 0; i < n; i++) {
                if (term_feed(tmp[i])) dirty = true;
            }
        }

#if UI_TIER1_TERMINAL
        /* 单独的 ESC（Fn+Esc）没有后续字节：超时后按原始 ESC 转发目标板 */
        if (s_esc_state == 1 &&
            (xTaskGetTickCount() - s_esc_tick) >= pdMS_TO_TICKS(40)) {
            const uint8_t esc = 0x1B;
            bridge_serial_write(&esc, 1, 0);
            s_esc_state = 0;
        }
        if (t1_drain_kbd()) dirty = true;
        /* 修饰键锁定切换不产生字节，靠轮询刷新右下角状态框 */
        board_kbd_lock_t lock;
        if (board_kbd_lock_query(&lock) &&
            (lock.shift_locked != s_last_shift || lock.fn_locked != s_last_fn)) {
            s_last_shift = lock.shift_locked;
            s_last_fn = lock.fn_locked;
            dirty = true;
        }
        if (dirty && s_current_view == VIEW_TERMINAL) render_tier1_view();
#else
        if (dirty && s_current_view == VIEW_TERMINAL) render_terminal_view();
#endif
    }
}

static void status_timer_cb(TimerHandle_t timer) {
    /* 轮询拉取波特率 + PSRAM free + 桥接连接状态（1.5s 一次，不频繁）*/
    s_st.uart_baud = bridge_uart_get_baud();
#if CONFIG_SPIRAM
    if (esp_psram_is_initialized()) {
        s_st.psram_free_kb = (int)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);
    } else {
        s_st.psram_free_kb = -1;
    }
#else
    s_st.psram_free_kb = -1;   /* 编译期无 PSRAM 的板子直接显示 N/A */
#endif
    /* CDC/TCP/RFC2217 连接状态直接轮询权威来源（setter 推送曾接线遗漏，恒显 0）*/
    s_st.cdc_count      = bridge_usb_host_is_open() ? 1 : 0;
    s_st.tcp_conns      = bridge_tcp_has_client() ? 1 : 0;
    s_st.rfc2217_conns  = bridge_rfc2217_has_client() ? 1 : 0;

    ui_event_msg_t msg = { .type = EVT_REFRESH };
    xQueueSend(s_evt_queue, &msg, 0);
}

/* ============ 公共 API ============ */

esp_err_t ui_view_manager_start(void *panel, int hres, int vres, int cols, int rows) {
    s_panel = panel;
    s_hres = 240;   /* 强制横屏 */
    s_vres = 135;
    ESP_LOGI(TAG, "Landscape %dx%d — 8x16: %dx%d chars, 5x7: %dx%d chars",
             s_hres, s_vres, F8X16_COLS, F8X16_ROWS, F5X7_COLS, F5X7_ROWS);

    memset(s_term_buf, 0, sizeof(s_term_buf));

    s_evt_queue = xQueueCreate(8, sizeof(ui_event_msg_t));
    if (!s_evt_queue) return ESP_ERR_NO_MEM;

#if UI_HAS_TOGGLE_KEY
    gpio_config_t key_cfg = {
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_ANYEDGE,  /* 必须开中断！board_keys_init 会 DISABLE */
        .pin_bit_mask = (1ULL << UI_KEY_TOGGLE_GPIO),
    };
    ESP_ERROR_CHECK(gpio_config(&key_cfg));
    gpio_install_isr_service(0);
    gpio_isr_handler_add(UI_KEY_TOGGLE_GPIO, key_isr_handler,
                         (void *)(intptr_t)UI_KEY_TOGGLE_GPIO);
    ESP_LOGI(TAG, "%s (GPIO%d) ISR installed (ANYEDGE)",
             UI_KEY_TOGGLE_NAME, UI_KEY_TOGGLE_GPIO);
#else
    ESP_LOGI(TAG, "no UI key on this board");
#endif

    s_status_timer = xTimerCreate("ui_status", pdMS_TO_TICKS(1500),
                                  pdTRUE, NULL, status_timer_cb);
    xTaskCreatePinnedToCore(ui_task, "ui_task", 4096, NULL, 4, &s_ui_task, 1);
    return ESP_OK;
}

void ui_view_manager_switch(ui_view_t view) {
    if (s_current_view == view) return;
    ESP_LOGI(TAG, "View: %d → %d", s_current_view, view);
    s_current_view = view;
    if (view == VIEW_STATUS) render_status_view();
#if UI_TIER1_TERMINAL
    else if (view == VIEW_TERMINAL) render_tier1_view();
#else
    else if (view == VIEW_TERMINAL) render_terminal_view();
#endif
}

ui_view_t ui_view_manager_current(void) { return s_current_view; }

bool ui_view_manager_kbd_input(const uint8_t *data, int len) {
#if UI_TIER1_TERMINAL
    if (!data || len <= 0 || !s_evt_queue) return false;
    for (int i = 0; i < len; i++) {
        int next = (s_kbd_wr + 1) % KBD_RING_SIZE;
        if (next == s_kbd_rd) break;    /* ring 满：丢新字节，不阻塞 kbd task */
        s_kbd_ring[s_kbd_wr] = data[i];
        s_kbd_wr = next;
    }
    ui_event_msg_t msg = { .type = EVT_KBD };
    xQueueSend(s_evt_queue, &msg, 0);
    return true;
#else
    (void)data; (void)len;
    return false;
#endif
}

void ui_view_manager_push_serial(const uint8_t *data, int len) {
    if (!data || len > 0) ring_write(data, len);
}

void ui_view_manager_set_wifi(ui_wifi_mode_t mode, const char *ip) {
    s_st.wifi_mode = mode;
    if (ip && ip[0]) snprintf(s_st.wifi_ip, sizeof(s_st.wifi_ip), "%s", ip);
    else             snprintf(s_st.wifi_ip, sizeof(s_st.wifi_ip), "-");
}

void ui_view_manager_set_host_state(bool on, int cdc) {
    s_st.host_on = on; s_st.cdc_count = cdc;
}

void ui_view_manager_set_conn_count(int tcp, int rfc) {
    s_st.tcp_conns = tcp; s_st.rfc2217_conns = rfc;
}
