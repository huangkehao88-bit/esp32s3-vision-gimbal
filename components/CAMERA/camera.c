#include "camera.h"
#include "esp_log.h"

static const char *TAG = "CAM";

/* 摄像头 DVP 引脚按 S3-CAM-DevPro V2.0 原理图核对固定，与 GPIO 分配一致：
   D0=11 D1=9 D2=8 D3=10 D4=12 D5=18 D6=17 D7=16
   XCLK=15 SIOD=4 SIOC=5 VSYNC=6 HREF=7 PCLK=13
   这块板没有 PWDN 和 RESET 脚，都为 -1。 */

static camera_config_t s_cfg = {
    .pin_pwdn     = -1,
    .pin_reset    = -1,
    .pin_xclk     = 15,
    .pin_sccb_sda = 4,
    .pin_sccb_scl = 5,
    .pin_d7       = 16,
    .pin_d6       = 17,
    .pin_d5       = 18,
    .pin_d4       = 12,
    .pin_d3       = 10,
    .pin_d2       = 8,
    .pin_d1       = 9,
    .pin_d0       = 11,
    .pin_vsync    = 6,
    .pin_href     = 7,
    .pin_pclk     = 13,
    .xclk_freq_hz = 20000000,
    /* XCLK 用 LEDC_TIMER_0 / CHANNEL_0，舵机必须避开这两个（已用 TIMER_1） */
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_RGB565,
    .frame_size   = FRAMESIZE_QVGA,      /* 320x240，正好铺满旋转后的 2.0 寸屏 */
    .jpeg_quality = 12,
    .fb_count     = 2,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_LATEST,
};

int camera_init(void)
{
    esp_err_t err = esp_camera_init(&s_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "摄像头初始化失败: 0x%x", err);
        ESP_LOGE(TAG, "0x105 = 未检测到传感器；检查 DVP 排线是否插紧");
        return -1;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "传感器 PID=0x%02X，QVGA RGB565 已就绪", s->id.PID);
    }
    return 0;
}

void camera_show_config(void)
{
    ESP_LOGI(TAG, "XCLK=15 SIOD=4 SIOC=5 VSYNC=6 HREF=7 PCLK=13");
    ESP_LOGI(TAG, "D0=11 D1=9 D2=8 D3=10 D4=12 D5=18 D6=17 D7=16");
}
