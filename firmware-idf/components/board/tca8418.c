/*
 * tca8418.c — TCA8418 键盘矩阵驱动（Cardputer ADV 专用）
 *
 * 参考：M5Stack Cardputer ADV 官方 Keyboard/TCA8418KeyboardReader
 * 矩阵：7x8（TCA8418 原始坐标）→ remap → 4x14（键值表坐标）
 *
 * 事件流：INT GPIO ISR → task 通知 → drain FIFO → 修饰键状态机 → 回调
 */
#include "tca8418.h"

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define TAG "tca8418"

#define TCA8418_ADDR        0x34

/* — 寄存器 — */
#define TCA8418_REG_CFG             0x01
#define TCA8418_REG_INT_STAT        0x02
#define TCA8418_REG_KEY_LCK_EC      0x03
#define TCA8418_REG_KEY_EVENT_A     0x04
#define TCA8418_REG_KP_GPIO_1       0x1D
#define TCA8418_REG_KP_GPIO_2       0x1E
#define TCA8418_REG_KP_GPIO_3       0x1F
#define TCA8418_REG_GPI_EM_1        0x20
#define TCA8418_REG_GPI_EM_2        0x21
#define TCA8418_REG_GPI_EM_3        0x22
#define TCA8418_REG_GPIO_DIR_1      0x23
#define TCA8418_REG_GPIO_DIR_2      0x24
#define TCA8418_REG_GPIO_DIR_3      0x25
#define TCA8418_REG_GPIO_INT_LVL_1  0x26
#define TCA8418_REG_GPIO_INT_LVL_2  0x27
#define TCA8418_REG_GPIO_INT_LVL_3  0x28
#define TCA8418_REG_DEBOUNCE_DIS_1  0x29
#define TCA8418_REG_DEBOUNCE_DIS_2  0x2A
#define TCA8418_REG_DEBOUNCE_DIS_3  0x2B
#define TCA8418_REG_GPIO_PULL_1     0x2C
#define TCA8418_REG_GPIO_PULL_2     0x2D
#define TCA8418_REG_GPIO_PULL_3     0x2E
#define TCA8418_REG_GPIO_INT_EN_1   0x1A
#define TCA8418_REG_GPIO_INT_EN_2   0x1B
#define TCA8418_REG_GPIO_INT_EN_3   0x1C
#define TCA8418_REG_GPIO_DAT_STAT_1 0x14
#define TCA8418_REG_GPIO_DAT_STAT_2 0x15
#define TCA8418_REG_GPIO_DAT_STAT_3 0x16
#define TCA8418_REG_GPIO_DAT_OUT_1  0x17
#define TCA8418_REG_GPIO_DAT_OUT_2  0x18
#define TCA8418_REG_GPIO_DAT_OUT_3  0x19

#define TCA8418_REG_CFG_GPI_IEN     0x02
#define TCA8418_REG_CFG_KE_IEN      0x01

/* — 键码定义（与 Keyboard_def.h 对齐）— */
#define KEY_FN          0xff
#define KEY_OPT         0x00
#define KEY_LEFT_CTRL   0x80
#define KEY_LEFT_SHIFT  0x81
#define KEY_LEFT_ALT    0x82
#define KEY_F1          0x3A
#define KEY_F2          0x3B
#define KEY_F3          0x3C
#define KEY_F4          0x3D
#define KEY_F5          0x3E
#define KEY_F6          0x3F
#define KEY_F7          0x40
#define KEY_F8          0x41
#define KEY_F9          0x42
#define KEY_F10         0x43
#define KEY_F11         0x44
#define KEY_F12         0x45
#define KEY_RIGHT       0x4F
#define KEY_LEFT        0x50
#define KEY_DOWN        0x51
#define KEY_UP          0x52
#define KEY_BACKSPACE   0x2a
#define KEY_TAB         0x2b
#define KEY_ENTER       0x28
#define KEY_ESCAPE      0x29
#define KEY_DELETE      0x4c
#define KEY_NONE        0x00

/* — 4x14 键值表（value_first, value_second, value_third）— */
typedef struct {
    uint8_t first;   /* 无修饰 */
    uint8_t second;  /* Shift / Ctrl */
    uint8_t third;   /* Fn */
} keyval_t;

static const keyval_t s_keymap[4][14] = {
    {{'`', '~', KEY_ESCAPE},
     {'1', '!', KEY_F1},
     {'2', '@', KEY_F2},
     {'3', '#', KEY_F3},
     {'4', '$', KEY_F4},
     {'5', '%', KEY_F5},
     {'6', '^', KEY_F6},
     {'7', '&', KEY_F7},
     {'8', '*', KEY_F8},
     {'9', '(', KEY_F9},
     {'0', ')', KEY_F10},
     {'-', '_', KEY_F11},
     {'=', '+', KEY_F12},
     {KEY_BACKSPACE, KEY_BACKSPACE, KEY_DELETE}},
    {{KEY_TAB, KEY_TAB, KEY_NONE},
     {'q', 'Q', KEY_NONE},
     {'w', 'W', KEY_NONE},
     {'e', 'E', KEY_NONE},
     {'r', 'R', KEY_NONE},
     {'t', 'T', KEY_NONE},
     {'y', 'Y', KEY_NONE},
     {'u', 'U', KEY_NONE},
     {'i', 'I', KEY_NONE},
     {'o', 'O', KEY_NONE},
     {'p', 'P', KEY_NONE},
     {'[', '{', KEY_NONE},
     {']', '}', KEY_NONE},
     {'\\', '|', KEY_NONE}},
    {{KEY_FN, KEY_FN, KEY_FN},
     {KEY_LEFT_SHIFT, KEY_LEFT_SHIFT, KEY_NONE},
     {'a', 'A', KEY_NONE},
     {'s', 'S', KEY_NONE},
     {'d', 'D', KEY_NONE},
     {'f', 'F', KEY_NONE},
     {'g', 'G', KEY_NONE},
     {'h', 'H', KEY_NONE},
     {'j', 'J', KEY_NONE},
     {'k', 'K', KEY_NONE},
     {'l', 'L', KEY_NONE},
     {';', ':', KEY_UP},
     {'\'', '\"', KEY_NONE},
     {KEY_ENTER, KEY_ENTER, KEY_NONE}},
    {{KEY_LEFT_CTRL, KEY_LEFT_CTRL, KEY_NONE},
     {KEY_OPT, KEY_OPT, KEY_NONE},
     {KEY_LEFT_ALT, KEY_LEFT_ALT, KEY_NONE},
     {'z', 'Z', KEY_NONE},
     {'x', 'X', KEY_NONE},
     {'c', 'C', KEY_NONE},
     {'v', 'V', KEY_NONE},
     {'b', 'B', KEY_NONE},
     {'n', 'N', KEY_NONE},
     {'m', 'M', KEY_NONE},
     {',', '<', KEY_LEFT},
     {'.', '>', KEY_DOWN},
     {'/', '?', KEY_RIGHT},
     {' ', ' ', KEY_NONE}}
};

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_tca_dev = NULL;
static tca8418_input_fn_t s_input_cb = NULL;
static void *s_input_arg = NULL;

static volatile bool s_isr_flag = false;
static TaskHandle_t s_kbd_task_hdl = NULL;

/* 修饰键锁定状态（按一下锁定，再按一下解锁，Shift/Fn 互斥） */
static bool s_lock_fn = false;
static bool s_lock_shift = false;

/* Ctrl/Alt 为按住态（靠 release 事件清除），不锁定 */
static bool s_ctrl_down = false;
static bool s_alt_down = false;

static esp_err_t tca_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_tca_dev, buf, 2, 100);
}

static esp_err_t tca_read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_tca_dev, &reg, 1, val, 1, 100);
}

/* TCA8418 原始 7x8 → 4x14 键值表坐标 */
static void remap_key(uint8_t raw_row, uint8_t raw_col, uint8_t *out_row, uint8_t *out_col)
{
    *out_col = raw_row * 2;
    if (raw_col > 3) (*out_col)++;
    *out_row = (raw_col + 4) % 4;
}

/*
 * 注意：M5 的特殊键码与 ASCII 字符撞号（KEY_ENTER=0x28='('、
 * KEY_BACKSPACE=0x2A='*'、KEY_F1..F12=0x3A..0x45 覆盖 ':' 到 'E'、
 * KEY_DELETE=0x4C='L'、方向键=0x4F..0x52 覆盖 'O'~'R'）。
 * 因此特殊键必须按物理键位（first 列）判断，Fn 层单独分支，
 * 绝不能拿输出字符去 switch 特殊键码。
 */
/* Ctrl + 物理键 → ASCII 控制字节；无对应组合返回 -1 */
static int ctrl_byte(uint8_t first)
{
    if (first >= 'a' && first <= 'z') return first - 'a' + 1;
    switch (first) {
        case ' ':  return 0x00;
        case '[':  return 0x1B;
        case '\\': return 0x1C;
        case ']':  return 0x1D;
        case '^':  return 0x1E;
        case '_':  return 0x1F;
        default:   return -1;
    }
}

static void handle_press(const keyval_t *kv)
{
    if (!s_input_cb) return;

    const uint8_t first = kv->first;
    uint8_t buf[8];
    int len = 0;

    /* 修饰键：按物理键位判定，Shift/Fn 为锁定 + 互斥 */
    if (first == KEY_FN) {
        s_lock_fn = !s_lock_fn;
        if (s_lock_fn) s_lock_shift = false;
        ESP_LOGI(TAG, "Fn lock=%d", s_lock_fn);
        return;
    }
    if (first == KEY_LEFT_SHIFT) {
        s_lock_shift = !s_lock_shift;
        if (s_lock_shift) s_lock_fn = false;
        ESP_LOGI(TAG, "Shift lock=%d", s_lock_shift);
        return;
    }
    /* Ctrl/Alt 按住生效（release 时清除）；Opt 无组合，忽略 */
    if (first == KEY_LEFT_CTRL) {
        if (!s_ctrl_down) ESP_LOGD(TAG, "Ctrl down");
        s_ctrl_down = true;
        return;
    }
    if (first == KEY_LEFT_ALT) {
        if (!s_alt_down) ESP_LOGD(TAG, "Alt down");
        s_alt_down = true;
        return;
    }
    if (first == KEY_OPT) return;

    if (s_lock_fn) {
        /* Fn 层：third 列存放 M5 特殊键码，与 ASCII 撞号，单独分支。
         * '[' / ']' 的 third 为 KEY_NONE，这里按物理键位复用为翻页键：
         * Fn+[ → PageUp (ESC[5~)，Fn+] → PageDown (ESC[6~)。 */
        if (first == '[') {
            buf[0] = 0x1B; buf[1] = '['; buf[2] = '5'; buf[3] = '~'; len = 4;
        } else if (first == ']') {
            buf[0] = 0x1B; buf[1] = '['; buf[2] = '6'; buf[3] = '~'; len = 4;
        } else switch (kv->third) {
            case KEY_ESCAPE: buf[0] = 0x1B; len = 1; break;
            case KEY_DELETE:
                buf[0] = 0x1B; buf[1] = '['; buf[2] = '3'; buf[3] = '~'; len = 4;
                break;
            case KEY_UP:
                buf[0] = 0x1B; buf[1] = '['; buf[2] = 'A'; len = 3; break;
            case KEY_DOWN:
                buf[0] = 0x1B; buf[1] = '['; buf[2] = 'B'; len = 3; break;
            case KEY_RIGHT:
                buf[0] = 0x1B; buf[1] = '['; buf[2] = 'C'; len = 3; break;
            case KEY_LEFT:
                buf[0] = 0x1B; buf[1] = '['; buf[2] = 'D'; len = 3; break;
            default:
                /* KEY_NONE、F1~F12 及其余键 Fn 层无输出 */
                return;
        }
    } else {
        /* 普通 / Shift 层：表内除特殊键外均为纯 ASCII */
        uint8_t out = s_lock_shift ? kv->second : kv->first;

        if (s_ctrl_down) {
            /* Ctrl 组合优先：字母 → 0x01~0x1A，部分符号 → 0x00/0x1B~0x1F */
            int cb = ctrl_byte(first);
            if (cb >= 0) { buf[0] = (uint8_t)cb; len = 1; }
        } else if (s_alt_down) {
            /* Alt 组合：ESC 前缀 + 字符（终端标准 Meta 序列） */
            if (out >= ' ' && out <= '~') {
                buf[0] = 0x1B; buf[1] = out; len = 2;
            }
        } else if (first == KEY_TAB) {
            buf[0] = '\t'; len = 1;
        } else if (first == KEY_BACKSPACE) {
            buf[0] = 0x08; len = 1;                 /* BS */
        } else if (first == KEY_ENTER) {
            buf[0] = '\r'; len = 1;                 /* CR */
        } else if (out >= ' ' && out <= '~') {
            buf[0] = out; len = 1;
        }
    }

    if (len > 0) {
        ESP_LOGD(TAG, "kbd out: 0x%02X", buf[0]);
        s_input_cb(buf, len, s_input_arg);
    }
}

/*
 * release 事件：Shift/Fn 为锁定式（press 时切换），无需处理；
 * Ctrl/Alt 是按住态，必须在 release 时清除，否则组合键会一直生效。
 */

static void IRAM_ATTR tca_isr_handler(void *arg)
{
    s_isr_flag = true;
    if (s_kbd_task_hdl) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(s_kbd_task_hdl, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

static void process_event(uint8_t event)
{
    /* TCA8418 数据手册 KEY_EVENT_A：bit7=1 按下，bit7=0 松开。
     * 早期版本极性写反（靠松开触发），按键表面上仍能用，
     * 但会让 Ctrl/Alt 按住态反相：点一下 Ctrl 反而锁住。 */
    bool release = (event & 0x80) == 0;
    uint8_t raw = event & 0x7F;
    if (raw == 0) return;
    raw--; /* 0x01 对应 buffer 0 */

    uint8_t raw_row = raw / 10;
    uint8_t raw_col = raw % 10;
    uint8_t row, col;
    remap_key(raw_row, raw_col, &row, &col);

    if (row >= 4 || col >= 14) {
        ESP_LOGW(TAG, "remap out of range: raw(%d,%d) -> (%d,%d)",
                 raw_row, raw_col, row, col);
        return;
    }

    const keyval_t *kv = &s_keymap[row][col];

    if (release) {
        if (kv->first == KEY_LEFT_CTRL)      s_ctrl_down = false;
        else if (kv->first == KEY_LEFT_ALT)  s_alt_down = false;
        ESP_LOGD(TAG, "key up: raw(%d,%d) -> (%d,%d)", raw_row, raw_col, row, col);
        return;
    }

    /* press 事件：修饰键切换锁定，普通键按当前层输出 */
    handle_press(kv);
}

static void drain_events(void)
{
    uint8_t ec;
    while (tca_read_reg(TCA8418_REG_KEY_LCK_EC, &ec) == ESP_OK && (ec & 0x0F)) {
        uint8_t event;
        if (tca_read_reg(TCA8418_REG_KEY_EVENT_A, &event) != ESP_OK) break;
        if (event == 0) break;
        process_event(event);
    }
    tca_write_reg(TCA8418_REG_INT_STAT, 1);
    uint8_t istat;
    tca_read_reg(TCA8418_REG_INT_STAT, &istat);
    if ((istat & 0x01) == 0) {
        s_isr_flag = false;
    }
}

static void kbd_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "kbd_task started");

    while (1) {
        /* 优先等中断通知，50ms 超时后轮询兜底 */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50))) {
            /* 中断唤醒 */
            drain_events();
        } else {
            /* 超时：轮询一次事件 FIFO */
            uint8_t ec;
            if (tca_read_reg(TCA8418_REG_KEY_LCK_EC, &ec) == ESP_OK && (ec & 0x0F)) {
                drain_events();
            }
        }
    }
}

esp_err_t tca8418_init(int sda_gpio, int scl_gpio, int int_gpio,
                       tca8418_input_fn_t cb, void *arg)
{
    ESP_LOGI(TAG, "TCA8418 init: SDA=G%d SCL=G%d INT=G%d", sda_gpio, scl_gpio, int_gpio);

    /* 1. I2C bus @ 400kHz */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = 0,
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus create failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 2. 探测地址 */
    if (i2c_master_probe(s_i2c_bus, TCA8418_ADDR, 200) != ESP_OK) {
        ESP_LOGE(TAG, "TCA8418 not found at 0x%02X", TCA8418_ADDR);
        i2c_del_master_bus(s_i2c_bus);
        s_i2c_bus = NULL;
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "TCA8418 found at 0x%02X", TCA8418_ADDR);

    /* 3. 添加设备 @ 400kHz */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TCA8418_ADDR,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_tca_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TCA8418 device add failed: %s", esp_err_to_name(err));
        i2c_del_master_bus(s_i2c_bus);
        s_i2c_bus = NULL;
        return err;
    }

    /* 4. 初始化芯片（严格参照 Adafruit_TCA8418::begin + matrix(7,8)） */
    tca_write_reg(TCA8418_REG_GPIO_DIR_1, 0x00);
    tca_write_reg(TCA8418_REG_GPIO_DIR_2, 0x00);
    tca_write_reg(TCA8418_REG_GPIO_DIR_3, 0x00);

    tca_write_reg(TCA8418_REG_GPI_EM_1, 0xFF);
    tca_write_reg(TCA8418_REG_GPI_EM_2, 0xFF);
    tca_write_reg(TCA8418_REG_GPI_EM_3, 0xFF);

    tca_write_reg(TCA8418_REG_GPIO_INT_LVL_1, 0x00);
    tca_write_reg(TCA8418_REG_GPIO_INT_LVL_2, 0x00);
    tca_write_reg(TCA8418_REG_GPIO_INT_LVL_3, 0x00);

    tca_write_reg(TCA8418_REG_GPIO_INT_EN_1, 0xFF);
    tca_write_reg(TCA8418_REG_GPIO_INT_EN_2, 0xFF);
    tca_write_reg(TCA8418_REG_GPIO_INT_EN_3, 0xFF);

    /* matrix 7x8 */
    tca_write_reg(TCA8418_REG_KP_GPIO_1, 0x7F);
    tca_write_reg(TCA8418_REG_KP_GPIO_2, 0xFF);
    tca_write_reg(TCA8418_REG_KP_GPIO_3, 0x00);

    /* flush events + clear INT_STAT */
    uint8_t dummy;
    while (tca_read_reg(TCA8418_REG_KEY_EVENT_A, &dummy) == ESP_OK && dummy != 0) {}
    tca_write_reg(TCA8418_REG_INT_STAT, 0x03);

    /* enable interrupts: KE_IEN | GPI_IEN（参照 Adafruit_TCA8418::enableInterrupts） */
    uint8_t cfg;
    tca_read_reg(TCA8418_REG_CFG, &cfg);
    cfg |= (TCA8418_REG_CFG_GPI_IEN | TCA8418_REG_CFG_KE_IEN);
    tca_write_reg(TCA8418_REG_CFG, cfg);

    /* 5. INT GPIO: falling edge（TCA8418 INT 开漏 active-low） */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << int_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&io_conf);
    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "gpio_install_isr_service: %s", esp_err_to_name(isr_err));
    }
    esp_err_t add_err = gpio_isr_handler_add(int_gpio, tca_isr_handler, NULL);
    if (add_err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(add_err));
    }

    /* 6. 回读验证关键寄存器 */
    uint8_t v1, v2, v3;
    tca_read_reg(TCA8418_REG_KP_GPIO_1, &v1);
    tca_read_reg(TCA8418_REG_KP_GPIO_2, &v2);
    tca_read_reg(TCA8418_REG_KP_GPIO_3, &v3);
    ESP_LOGI(TAG, "KP_GPIO: %02X %02X %02X", v1, v2, v3);
    tca_read_reg(TCA8418_REG_CFG, &v1);
    ESP_LOGI(TAG, "CFG=0x%02X", v1);
    ESP_LOGI(TAG, "INT pin level = %d", gpio_get_level(int_gpio));

    /* 7. 启动键盘任务 */
    s_input_cb = cb;
    s_input_arg = arg;
    BaseType_t ok = xTaskCreate(kbd_task, "kbd_tca", 3072, NULL, 5, &s_kbd_task_hdl);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "kbd_task create failed");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "TCA8418 init done");
    return ESP_OK;
}

bool tca8418_lock_query(bool *shift_locked, bool *fn_locked)
{
    if (!s_tca_dev) return false;
    if (shift_locked) *shift_locked = s_lock_shift;
    if (fn_locked) *fn_locked = s_lock_fn;
    return true;
}
