#include "lcd.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "LCD";

/* 本阶段：核心板单独使用（不插小智底板）。
 * 底板上的麦克风和功放芯片才占用 GPIO1/2/39/40/41/42，单独用核心板时这六根全空闲，
 * 所以屏改接这六根，让 GPIO19/20 的原生 USB 保持可用。
 *
 * 接线（核心板 P2 那一排，从 TXD0 那头开始数）：
 *   屏 CS  -> GPIO1  (P2-3)
 *   屏 DC  -> GPIO42 (P2-5)
 *   屏 RST -> GPIO41 (P2-6)
 *   屏 SDA -> GPIO40 (P2-7)
 *   屏 SCL -> GPIO39 (P2-8)
 *   屏 GND -> P2-20(GND)，屏 VCC -> P1-20(3.3V)
 *   屏 BL  -> 3.3V 常亮（GPIO 直驱电流不够，会闪）
 */

#define LCD_HOST        SPI2_HOST
#define LCD_PIN_SCLK    GPIO_NUM_39
#define LCD_PIN_MOSI    GPIO_NUM_40
#define LCD_PIN_DC      GPIO_NUM_42
#define LCD_PIN_CS      GPIO_NUM_1
#define LCD_PIN_BL      GPIO_NUM_2
#define LCD_RST_GPIO    GPIO_NUM_41

#define LCD_PCLK_HZ     (40 * 1000 * 1000)

static esp_lcd_panel_handle_t s_panel = NULL;
/* 传输完成信号量：确保 DMA 真正搬完之后才把缓冲区还给摄像头或被释放 */
static SemaphoreHandle_t s_trans_done = NULL;

static bool on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                esp_lcd_panel_io_event_data_t *edata,
                                void *user_ctx)
{
    (void)io;
    (void)edata;
    (void)user_ctx;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_trans_done, &woken);
    return woken == pdTRUE;
}

int lcd_init(void)
{
    s_trans_done = xSemaphoreCreateBinary();

    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_PIN_SCLK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * LCD_V_RES * 2 + 8,
    };
    if (spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        ESP_LOGE(TAG, "SPI 总线初始化失败");
        return -1;
    }

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = LCD_PIN_DC,
        .cs_gpio_num = LCD_PIN_CS,
        .pclk_hz = LCD_PCLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 2,
    };
    esp_lcd_panel_io_handle_t io = NULL;
    if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io) != ESP_OK) {
        ESP_LOGE(TAG, "面板 IO 创建失败");
        return -1;
    }

    esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = on_color_trans_done,
    };
    esp_lcd_panel_io_register_event_callbacks(io, &cbs, NULL);

    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = LCD_RST_GPIO,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    if (esp_lcd_new_panel_st7789(io, &panel_cfg, &s_panel) != ESP_OK) {
        ESP_LOGE(TAG, "ST7789 驱动安装失败");
        return -1;
    }

    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);
    esp_lcd_panel_invert_color(s_panel, true);
    esp_lcd_panel_swap_xy(s_panel, true);          /* 旋转 90°，得到 320x240 */
    esp_lcd_panel_mirror(s_panel, true, false);
    esp_lcd_panel_set_gap(s_panel, 0, 0);
    esp_lcd_panel_disp_on_off(s_panel, true);

    /* 背光：本阶段屏的 BL 直接接 3.3V 常亮，GPIO2 保留输出高（不接屏也无害） */
    gpio_config_t bl_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ull << LCD_PIN_BL),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&bl_cfg);
    gpio_set_level(LCD_PIN_BL, 1);

    ESP_LOGI(TAG, "ST7789 就绪：%dx%d（旋转后）", LCD_H_RES, LCD_V_RES);
    return 0;
}

void lcd_draw_frame(const void *rgb565, int w, int h)
{
    if (!s_panel || !rgb565 || !s_trans_done) {
        return;
    }
    /* 先把上一轮的残留信号清掉，避免误判 */
    xSemaphoreTake(s_trans_done, 0);

    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, w, h, rgb565);

    /* 关键：必须等 DMA 真搬完，调用者才能把这块内存还给摄像头或释放，
       否则屏上读到的是已经被覆盖的数据（表现为灰白、花屏、撕裂）。 */
    if (xSemaphoreTake(s_trans_done, pdMS_TO_TICKS(500)) != pdTRUE) {
        ESP_LOGW(TAG, "等传输完成超时");
    }
}
