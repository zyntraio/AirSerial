/*
 * board_cardputer_adv — M5Stack Cardputer ADV 板级胶水
 *
 * Stamp-S3A (ESP32-S3FN8)：8MB flash，无 PSRAM
 * 单 Type-C：USB-SERIAL-JTAG + OTG 共享 PHY → SHARED_PHY topo
 *   USB Host 需自供电 OTG 转接（VBUS 只进不出，用户实测可枚举）
 * 屏：ST7789V2 1.14" 240x135 SPI
 * 键盘：TCA8418 @ I2C 0x34（SDA=G8/SCL=G9，INT=G11）——v0.4.0 后续接入
 * 主路线：USB Host（自供电 OTG）；兜底：Grove G1/G2 UART + EXT 排针 DTR/RTS
 *
 * Tier 1: 有屏有键盘 → 全屏终端
 */
#include "board.h"
#include "ui_cga.h"
#include "ui_view_manager.h"
#include "tca8418.h"

#include "esp_log.h"
#include "esp_efuse.h"
#include "esp_efuse_table.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_lcd_panel_dev.h"
#include "esp_lcd_io_spi.h"
#include "driver/sdspi_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define TAG "board_cardputer_adv"

/* — 屏幕能力（ui_cga 用）—
 * ST7789V2 240x135 原生横屏 */
#define BOARD_LCD_COLS   30    /* 240px / ~8px 每字符 */
#define BOARD_LCD_ROWS   8     /* 135px / 16px 每行 */
#define BOARD_LCD_HRES   240
#define BOARD_LCD_VRES   135

/* — LCD GPIO（官方 PinMap：ST7789V2）— */
#define LCD_MOSI_GPIO   35
#define LCD_SCK_GPIO    36
#define LCD_RS_GPIO     34    /* 官方丝印 RS = DC */
#define LCD_CS_GPIO     37
#define LCD_RST_GPIO    33
#define LCD_BL_GPIO     38
#define LCD_SPI_HOST    SPI2_HOST

/* — DTR/RTS（EXT 14P 排针 pin3/pin5，丝印 INT/BUSY）—
 * 开漏 + idle 释放，同 sticks3/powerhub 模式（防探测期误夹目标板）。
 * esptool classic_bootloader_reset 约定：RTS→EN, DTR→IO0 */
#define BOARD_DTR_GPIO   4    /* 客户端 DTR → 目标板 IO0/BOOT */
#define BOARD_RTS_GPIO   6    /* 客户端 RTS → 目标板 EN/RST */

/* — 键盘（TCA8418 @ I2C 0x34，SDA=G8/SCL=G9，INT=G11）— */
#define KBD_I2C_SDA_GPIO  8
#define KBD_I2C_SCL_GPIO  9
#define KBD_INT_GPIO      11

/* — microSD（官方 PinMap，SPI3，避开屏的 SPI2）—
 * ⚠ SPI3 与 EXT 14P 共用：Cap LoRa/GPS 模块的 SCK/MOSI/MISO 就是这三根线，
 *   两者靠各自 CS 区分（SD=G12 / LoRa=G5）。挂 SD 前必须先把 LoRa CS 拉高，
 *   否则 SX1262 会在 CMD0 的时钟上抢答（实测 MISO 读出 0xA8 状态字节）。 */
#define SD_SCK_GPIO       40
#define SD_MISO_GPIO      39
#define SD_MOSI_GPIO      14
#define SD_CS_GPIO        12
#define SD_SPI_HOST       SPI3_HOST

/* — EXT 14P 上的 Cap LoRa-1262 / LoRa868（M5 U214）—
 * RST=G3  IRQ=G4  NSS=G5  BUSY=G6  GPS UART=G13/G15
 * G4/G6 恰好是本板 DTR/RTS 脚，插模块时被模块输出占用 → 禁用 DTR/RTS
 * 模块自带 PI4IOE5V6408 @ I2C 0x43（G8/G9），用它做插拔检测 */
#define EXT_LORA_RST_GPIO  3
#define EXT_LORA_CS_GPIO   5
#define EXT_LORA_IOE_ADDR  0x43

static esp_lcd_panel_handle_t s_panel;

/* — 设备描述（ui_cga 分级用）— */
static board_info_t s_info = {
    .name       = "M5Stack Cardputer ADV",
    .target     = "esp32s3",
    .has_lcd    = true,
    .has_kbd    = true,   /* TCA8418 已接入 */
    .has_psram  = false,  /* S3FN8 无 PSRAM */
    .cols       = BOARD_LCD_COLS,
    .rows       = BOARD_LCD_ROWS,
    .tier       = BOARD_TIER_1_TERMINAL,
};

const board_info_t *board_get_info(void)
{
    return &s_info;
}

/* — USB 拓扑：硬声明 SHARED_PHY（与 sticks3 同构，无 PMIC/mux） — */
static board_usb_topo_t s_detected_topo = USB_TOPO_UNKNOWN;

board_usb_topo_t board_get_usb_topo(void) { return s_detected_topo; }
bool board_usb_host_init_safe(void)
{
    /* SHARED_PHY：Host init 后 console 会断——开发期注意安全 */
    return s_detected_topo == USB_TOPO_INDEPENDENT;
}

void board_detect_usb_topo(void)
{
    ESP_LOGI(TAG, "=== USB topology detect ===");
    const board_usb_topo_t board_declared = USB_TOPO_SHARED_PHY;
    bool otg_disabled = esp_efuse_read_field_bit(ESP_EFUSE_DIS_USB_OTG);
    ESP_LOGI(TAG, "  efuse OTG disabled: %d", otg_disabled);
    if (otg_disabled) {
        s_detected_topo = USB_TOPO_NO_HOST;
        ESP_LOGW(TAG, "  efuse OTG disabled overrides -> NO_HOST");
    } else {
        s_detected_topo = board_declared;
    }
    ESP_LOGI(TAG, "  => USB topo: %s",
             s_detected_topo == USB_TOPO_SHARED_PHY ? "SHARED_PHY" :
             s_detected_topo == USB_TOPO_NO_HOST   ? "NO_HOST"    : "UNKNOWN");
}

/* — 对外暴露 LCD panel handle — */
void *board_get_lcd_panel(void) { return s_panel; }
int   board_get_lcd_hres(void) { return BOARD_LCD_HRES; }
int   board_get_lcd_vres(void) { return BOARD_LCD_VRES; }

/* — ui_cga draw_row 回调 — */
static esp_err_t board_lcd_draw_row(int row, const uint8_t *pixels, int width_bytes)
{
    if (!s_panel) return ESP_ERR_INVALID_STATE;
    int y_start = row * 16;
    int y_end   = y_start + 15;
    esp_lcd_panel_draw_bitmap(s_panel, 0, y_start, BOARD_LCD_HRES, y_end + 1, pixels);
    return ESP_OK;
}

/* — LCD init（ADV 无 PMIC，BL 直接 GPIO）— */
static esp_err_t board_lcd_init(void)
{
    ESP_LOGI(TAG, "=== LCD init (ST7789V2 240x135) ===");

    /* BL 先关，init 完再开 */
    gpio_config_t bl_cfg = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << LCD_BL_GPIO),
    };
    ESP_ERROR_CHECK(gpio_config(&bl_cfg));
    gpio_set_level(LCD_BL_GPIO, 0);

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = LCD_MOSI_GPIO,
        .miso_io_num = -1,
        .sclk_io_num = LCD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = BOARD_LCD_HRES * 16 * 2,   /* 行刷：一行 16px 高 */
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = LCD_RS_GPIO,
        .cs_gpio_num = LCD_CS_GPIO,
        .pclk_hz = 40 * 1000 * 1000,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    esp_lcd_panel_io_handle_t io_handle = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &io_handle));

    esp_lcd_panel_dev_config_t dev_cfg = {
        .reset_gpio_num = LCD_RST_GPIO,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian = LCD_RGB_DATA_ENDIAN_LITTLE,
        .bits_per_pixel = 16,
        .flags.reset_active_high = 0,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &dev_cfg, &s_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    /* ST7789V2 240x135：CGRAM 内部是 135x240 竖向，横屏必须 swap_xy。
     * 实机校准（2026-10-19）：invert + swap_xy + mirror_x，gap=(40,53) 显示位置正确 */
    esp_lcd_panel_invert_color(s_panel, true);
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, true, false));
    esp_lcd_panel_set_gap(s_panel, 40, 53);

    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
    vTaskDelay(pdMS_TO_TICKS(100));

    gpio_set_level(LCD_BL_GPIO, 1);
    ESP_LOGI(TAG, "BL GPIO%d = 1 (ON)", LCD_BL_GPIO);

    ui_cga_set_panel_callbacks(board_lcd_draw_row, BOARD_LCD_HRES);
    ESP_LOGI(TAG, "=== LCD init done ===");
    return ESP_OK;
}

/* ================================================================
 *  microSD — SPI 模式（SPI3：SCK=G40 MISO=G39 MOSI=G14 CS=G12）
 *  官方例程 25MHz；此处 20MHz 起步，失败降 10MHz 重试
 * ================================================================ */
static sdmmc_card_t *s_sd_card;
static bool s_ext_lora_present;

/* EXT 总线上其他设备的 CS 必须先进入无效态（IDF《Sharing the SPI bus
 * among SD card and other SPI devices》要求：init bus → 其它 CS 拉高 → mount） */
static void ext_bus_quiet(void)
{
    gpio_config_t cfg = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << EXT_LORA_CS_GPIO) | (1ULL << EXT_LORA_RST_GPIO),
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(EXT_LORA_CS_GPIO, 1);    /* NSS 无效 → SX1262 释放 MISO */
    gpio_set_level(EXT_LORA_RST_GPIO, 1);   /* 模块出复位 */
}

/* 探测 EXT 上的 Cap 模块：LoRa-1262 自带 PI4IOE5V6408 @ 0x43（G8/G9）。
 * 只做一次性探测，建完即删总线，随后键盘驱动会自己重建同一条总线 */
static bool ext_lora_detect(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = KBD_I2C_SDA_GPIO,
        .scl_io_num = KBD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        return false;
    }
    bool present = (i2c_master_probe(bus, EXT_LORA_IOE_ADDR, 50) == ESP_OK);
    i2c_del_master_bus(bus);
    return present;
}

static esp_err_t sd_mount_once(int freq_khz)
{
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;
    host.max_freq_khz = freq_khz;

    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.host_id = SD_SPI_HOST;
    slot_cfg.gpio_cs = SD_CS_GPIO;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };

    return esp_vfs_fat_sdspi_mount("/sdcard", &host, &slot_cfg,
                                   &mount_cfg, &s_sd_card);
}

static esp_err_t board_sd_init(void)
{
    ESP_LOGI(TAG, "=== microSD init (SPI3: SCK=G%d MISO=G%d MOSI=G%d CS=G%d, EXT 共用) ===",
             SD_SCK_GPIO, SD_MISO_GPIO, SD_MOSI_GPIO, SD_CS_GPIO);

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SD_MOSI_GPIO,
        .miso_io_num = SD_MISO_GPIO,
        .sclk_io_num = SD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    /* 挂载前先让 EXT 上的 LoRa 模块闭嘴（Code：唯一能解释 a8a8 指纹的动作） */
    ext_bus_quiet();

    /* 冷启动时卡上电晚于主机：先留 500ms 余量再挂载 */
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_err_t err = sd_mount_once(20000);
    if (err != ESP_OK) {
        /* 同总线多设备抬高 AC 负载，20MHz 边沿变缓时卡认不出时钟：
         * 按 IDF 建议降速重试一次 */
        ESP_LOGW(TAG, "microSD mount failed @20MHz: %s, retry @10MHz",
                 esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(50));
        err = sd_mount_once(10000);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "microSD mount failed: %s (卡未插入或不是 FAT?)", esp_err_to_name(err));
        return err;
    }

    uint64_t total = 0, free_b = 0;
    esp_vfs_fat_info("/sdcard", &total, &free_b);
    ESP_LOGI(TAG, "microSD mounted at /sdcard: %.8s, %lluMB total, %lluMB free",
             s_sd_card->cid.name,
             (unsigned long long)(total >> 20),
             (unsigned long long)(free_b >> 20));
    return ESP_OK;
}

/* ================================================================
 *  DTR/RTS — UART 兜底路线的 esptool 自动复位（EXT 排针 G4/G6）
 *  ⚠ 插着 Cap LoRa 模块时 G4/G6 被 SX1262 的 IRQ/BUSY 推挽输出占用，
 *    我们再去开漏拉低就是两个驱动器打架 → 检测到模块就整体禁用
 * ================================================================ */
static bool s_serial_ctrl_inited;

esp_err_t board_serial_ctrl_init(void)
{
    if (s_serial_ctrl_inited) return ESP_OK;
    if (s_ext_lora_present) {
        ESP_LOGW(TAG, "EXT cap module present: DTR/RTS disabled "
                      "(G%d=LoRa IRQ, G%d=LoRa BUSY are module outputs)",
                 BOARD_DTR_GPIO, BOARD_RTS_GPIO);
        return ESP_ERR_NOT_SUPPORTED;
    }

    gpio_config_t cfg = {
        .mode = GPIO_MODE_OUTPUT_OD,
        .pin_bit_mask = (1ULL << BOARD_DTR_GPIO) | (1ULL << BOARD_RTS_GPIO),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    /* idle：释放（高阻），电平由目标板板上拉定义 */
    gpio_set_level(BOARD_DTR_GPIO, 1);
    gpio_set_level(BOARD_RTS_GPIO, 1);

    s_serial_ctrl_inited = true;
    ESP_LOGI(TAG, "DTR/RTS init: DTR=G%d RTS=G%d (EXT 14P pin3/pin5, idle=release/OD)",
             BOARD_DTR_GPIO, BOARD_RTS_GPIO);
    return ESP_OK;
}

esp_err_t board_serial_ctrl_set(bool dtr_active, bool rts_active)
{
    if (!s_serial_ctrl_inited) return ESP_ERR_INVALID_STATE;
    gpio_set_level(BOARD_DTR_GPIO, dtr_active ? 0 : 1);
    gpio_set_level(BOARD_RTS_GPIO, rts_active ? 0 : 1);
    return ESP_OK;
}

bool board_serial_ctrl_is_supported(void) { return !s_ext_lora_present; }

/* ================================================================
 *  键盘 — TCA8418 @ I2C 0x34（SDA=G8/SCL=G9，INT=G11）
 * ================================================================ */
static board_kbd_input_fn_t s_kbd_cb;
static void *s_kbd_cb_arg;

static void kbd_input_trampoline(const uint8_t *data, int len, void *arg)
{
    (void)arg;
    if (s_kbd_cb) {
        s_kbd_cb(data, len, s_kbd_cb_arg);
    }
}

esp_err_t board_kbd_init(board_kbd_input_fn_t cb, void *arg)
{
    s_kbd_cb = cb;
    s_kbd_cb_arg = arg;
    esp_err_t err = tca8418_init(KBD_I2C_SDA_GPIO, KBD_I2C_SCL_GPIO,
                                 KBD_INT_GPIO, kbd_input_trampoline, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TCA8418 kbd init failed: %s", esp_err_to_name(err));
        s_info.has_kbd = false;
        return err;
    }
    ESP_LOGI(TAG, "keyboard init OK (TCA8418 @ 0x34)");
    return ESP_OK;
}

bool board_kbd_is_supported(void) { return true; }

bool board_kbd_lock_query(board_kbd_lock_t *out)
{
    if (!out) return false;
    return tca8418_lock_query(&out->shift_locked, &out->fn_locked);
}

esp_err_t board_init(void)
{
    ESP_LOGI(TAG, "board_init (M5Stack Cardputer ADV)");
    ESP_LOGI(TAG, "  console: USB-SERIAL-JTAG (Type-C)");
    ESP_LOGI(TAG, "  flash: 8MB, PSRAM: none (S3FN8)");

    /* LCD init — 失败不 crash，log warning 继续跑 */
    esp_err_t lcd_err = board_lcd_init();
    if (lcd_err != ESP_OK) {
        ESP_LOGW(TAG, "LCD init FAILED: %s — continuing without display",
                 esp_err_to_name(lcd_err));
        s_info.has_lcd = false;
    }

    /* bridge_uart: Grove G1(TX)/G2(RX)，引脚分叉在 bridge_uart.h 按板宏 */

    /* EXT 14P 上是否插着 Cap LoRa 模块（决定 DTR/RTS 能否使用） */
    s_ext_lora_present = ext_lora_detect();
    ESP_LOGI(TAG, "EXT 14P cap module: %s",
             s_ext_lora_present ? "Cap LoRa-1262 detected (PI4IOE @0x43)"
                                : "none (or LoRa868 without IOE)");

    /* microSD（失败不阻断启动） */
    board_sd_init();

    /* DTR/RTS（EXT 排针 G4/G6） */
    board_serial_ctrl_init();

    board_detect_usb_topo();

    if (s_panel) {
        ESP_LOGI(TAG, "starting ui_view_manager...");
        ui_view_manager_start(s_panel, BOARD_LCD_HRES, BOARD_LCD_VRES,
                              BOARD_LCD_COLS, BOARD_LCD_ROWS);
    }

    board_fill_psram_cap(&s_info);

    ESP_LOGI(TAG, "board_init done");
    return ESP_OK;
}
