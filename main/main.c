#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "camera.h"
#include "lcd.h"

/* ---- 阶段开关 ----
 * 0 = 只验证"摄像头 -> 屏"这条链路（核心板单独用，不接舵机和编码器）
 * 1 = 再加上手动云台（编码器转底座、按键抬俯仰）
 *
 * 屏接 GPIO1/2/39/40/41/42（见 lcd.c），云台改用 38/48/47/21/46（见 gimbal.h），
 * 两组不重叠，可以同时开。
 */
#define ENABLE_GIMBAL   1

static const char *TAG = "VISION";

#if ENABLE_GIMBAL
#include "gimbal.h"
#include "encoder.h"
#include "key.h"
#define ENC_STEP_DEG   3.0f
#define KEY_STEP_DEG   10.0f
#endif

/* ---------------- 屏上叠加层（HUD） ----------------
 * 直接改摄像头帧缓冲里的像素，不额外申请内存、不做二次拷贝。
 * 画面正中画十字准星，右下角两行数字分别是偏航角和俯仰角。
 * 数字用 8x8 点阵，只做了 0~9 和 P、T 这十二个字形。
 */

static const uint8_t s_glyphs[12][8] = {
    {0x3C,0x66,0x76,0x7E,0x6E,0x66,0x3C,0x00}, /* 0 */
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, /* 1 */
    {0x3C,0x66,0x06,0x0C,0x18,0x30,0x7E,0x00}, /* 2 */
    {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00}, /* 3 */
    {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00}, /* 4 */
    {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00}, /* 5 */
    {0x1C,0x30,0x60,0x7C,0x66,0x66,0x3C,0x00}, /* 6 */
    {0x7E,0x06,0x0C,0x18,0x18,0x18,0x18,0x00}, /* 7 */
    {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00}, /* 8 */
    {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x18,0x00}, /* 9 */
    {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00}, /* P */
    {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, /* T */
};

static void put_px(uint16_t *buf, int w, int h, int x, int y, uint16_t c)
{
    if (x < 0 || y < 0 || x >= w || y >= h) {
        return;
    }
    buf[(size_t)y * w + x] = c;
}

static void draw_glyph(uint16_t *buf, int w, int h, int x, int y,
                       const uint8_t *g, uint16_t c)
{
    for (int r = 0; r < 8; r++) {
        for (int b = 0; b < 8; b++) {
            if (g[r] & (0x80 >> b)) {
                put_px(buf, w, h, x + b, y + r, c);
            }
        }
    }
}

static void draw_text(uint16_t *buf, int w, int h, int x, int y,
                      const char *s, uint16_t c)
{
    for (; *s; s++, x += 8) {
        int idx;
        if (*s >= '0' && *s <= '9') {
            idx = *s - '0';
        } else if (*s == 'P') {
            idx = 10;
        } else if (*s == 'T') {
            idx = 11;
        } else {
            continue;
        }
        draw_glyph(buf, w, h, x, y, s_glyphs[idx], c);
    }
}

static void hud_draw(uint16_t *buf, int w, int h, float pan, float tilt)
{
    int cx = w / 2;
    int cy = h / 2;

    /* 十字准星：白色，中间留出空档，最中心点一个红点当瞄准参照 */
    for (int d = 2; d <= 14; d++) {
        put_px(buf, w, h, cx + d, cy, 0xFFFF);
        put_px(buf, w, h, cx - d, cy, 0xFFFF);
        put_px(buf, w, h, cx, cy + d, 0xFFFF);
        put_px(buf, w, h, cx, cy - d, 0xFFFF);
    }
    put_px(buf, w, h, cx, cy, 0xF800);

    /* 右下角两行：偏航、俯仰 */
    char s[8];
    int x0 = w - 4 * 8 - 4;
    snprintf(s, sizeof(s), "P%03d", (int)(pan + 0.5f));
    draw_text(buf, w, h, x0, h - 20, s, 0x07E0);
    snprintf(s, sizeof(s), "T%03d", (int)(tilt + 0.5f));
    draw_text(buf, w, h, x0, h - 10, s, 0x07E0);
}

/* ---------------- 颜色块检测 ----------------
 * 找画面里最集中的一块红色，算质心和包围框。
 * 这是视觉伺服的第一步：先把"目标在哪"变成两个数字（cx, cy）。
 * 为了省时间，扫描时横竖各隔一个像素取一个，对质心精度影响很小，
 * 但耗时降到四分之一。
 */

typedef struct {
    bool found;
    int  cx, cy;              /* 质心 */
    int  minx, miny, maxx, maxy;
    int  count;
} blob_t;

#define BLOB_MIN_PIXELS  60

/* 红色判定：R 要在 6bit 尺度上明显压过 G 和 B。
 * 只用"R 高"不够，肤色 R 也高，必须再加"占优"这个条件。 */
static inline bool is_red(uint16_t p)
{
    int r  = (p >> 11) & 0x1F;
    int g  = (p >> 5)  & 0x3F;
    int b  =  p        & 0x1F;
    int r6 = r << 1;                 /* 归一到 0~62，与 G 同尺度 */
    return (r6 >= 36) &&
           (r6 > (g * 3) / 2 + 4) &&
           (r6 > (b * 3) / 2 + 4);
}

#define GRID_COLS      10
#define GRID_ROWS      8
#define BLOB_MIN_CELL  6             /* 最密那格至少 6 个采样点才算数 */

static blob_t find_red_blob(uint16_t *buf, int w, int h)
{
    blob_t b = {0};
    b.minx = w;
    b.miny = h;
    b.maxx = -1;
    b.maxy = -1;

    int cw = w / GRID_COLS;
    int ch = h / GRID_ROWS;

    static int cell[GRID_ROWS][GRID_COLS];
    memset(cell, 0, sizeof(cell));

    /* 第一遍：粗扫，数每格里有多少红点 */
    for (int y = 0; y < h; y += 2) {
        uint16_t *row = &buf[(size_t)y * w];
        int gy = y / ch;
        for (int x = 0; x < w; x += 2) {
            if (is_red(row[x])) cell[gy][x / cw]++;
        }
    }

    /* 最密的一格，就是目标大概所在的位置 */
    int best = 0, bx = 0, by = 0;
    for (int j = 0; j < GRID_ROWS; j++) {
        for (int i = 0; i < GRID_COLS; i++) {
            if (cell[j][i] > best) {
                best = cell[j][i];
                bx = i;
                by = j;
            }
        }
    }
    if (best < BLOB_MIN_CELL) return b;   /* found 还是 false */

    /* 第二遍：只在最密格周围 3x3 格内精算，手上的红点被排除在外 */
    int x0 = (bx > 0 ? bx - 1 : 0) * cw;
    int x1 = ((bx < GRID_COLS - 1 ? bx + 1 : bx) + 1) * cw - 1;
    int y0 = (by > 0 ? by - 1 : 0) * ch;
    int y1 = ((by < GRID_ROWS - 1 ? by + 1 : by) + 1) * ch - 1;
    if (x1 > w - 1) x1 = w - 1;
    if (y1 > h - 1) y1 = h - 1;

    long sx = 0, sy = 0;
    for (int y = y0; y <= y1; y += 2) {
        uint16_t *row = &buf[(size_t)y * w];
        for (int x = x0; x <= x1; x += 2) {
            if (is_red(row[x])) {
                b.count++;
                sx += x;
                sy += y;
                if (x < b.minx) b.minx = x;
                if (x > b.maxx) b.maxx = x;
                if (y < b.miny) b.miny = y;
                if (y > b.maxy) b.maxy = y;
            }
        }
    }

    if (b.count < BLOB_MIN_PIXELS) return b;

    b.found = true;
    b.cx = (int)(sx / b.count);
    b.cy = (int)(sy / b.count);

    /* 质心做一阶低通，抑制逐帧跳动 */
    static int last_cx = -1, last_cy = -1;
    if (last_cx < 0) {
        last_cx = b.cx;
        last_cy = b.cy;
    } else {
        last_cx = b.cx = (b.cx + last_cx) / 2;
        last_cy = b.cy = (b.cy + last_cy) / 2;
    }
    return b;
}

static void draw_box(uint16_t *buf, int w, int h,
                     int x0, int y0, int x1, int y1, uint16_t c)
{
    for (int x = x0; x <= x1; x++) {
        put_px(buf, w, h, x, y0, c);
        put_px(buf, w, h, x, y1, c);
    }
    for (int y = y0; y <= y1; y++) {
        put_px(buf, w, h, x0, y, c);
        put_px(buf, w, h, x1, y, c);
    }
}

#if ENABLE_GIMBAL
/* ================= 视觉伺服：外环 + 内环 + 在线雅可比辨识 =================
 *
 * 外环（视觉，约 12Hz）：看目标偏了多少像素，换算成"该转多少度"，只更新目标角。
 * 内环（位置，100Hz）：让舵机以限定速度平滑逼近目标角，不直接吃阶跃。
 *
 * 为什么必须有内环：视觉环一次可能要求转 5°，若直接把 5° 写成 PWM，
 * SG90 会猛冲、过冲，再被下一帧拉回来，来回震荡收不住。
 * 把"该在哪"和"怎么走过去"拆开，舵机永远只走平滑小步，这就是位置环。
 *
 * 雅可比：像素/度 这个系数随距离变化——目标近，转一度图像移得多。
 * 这里不写死，运行时用"这一帧舵机转了 Δ度、图像质心移了 Δ像素"反推，
 * 再与旧值滑动平均。在线辨识，远近自动适配，不用手工标定。
 */

#define VISION_KP           0.60f
#define VISION_DEADBAND     6.0f      /* 像素死区：已经很近了就不再动 */
#define VISION_MAX_STEP     8.0f      /* 单帧最多转 8°，防暴冲 */
#define VISION_LOST_FRAMES  5

#define K_INIT              5.0f      /* 320px 宽 / 60° 视场 ≈ 5.3 */
#define K_MIN               1.5f
#define K_MAX               18.0f
#define K_ALPHA             0.20f

#define SERVO_RATE_HZ       100
#define SERVO_MAX_RATE      30.0f     /* 度/秒，SG90 带负载的安全值 */
#define SERVO_WRITE_DB      0.15f     /* 小于这个角度不重复写 PWM */

static volatile float s_tgt_pan  = GIMBAL_PAN_CENTER;
static volatile float s_tgt_tilt = GIMBAL_TILT_CENTER;
static volatile float s_acc_dpan = 0.0f;   /* 两帧视觉之间累积的偏航转角 */
static float s_k_px_deg          = K_INIT;
static int   s_lost              = 0;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 内环：100Hz 平滑逼近，天然带速度限制 */
static void servo_loop_task(void *arg)
{
    float cur_pan  = gimbal_get_pan();
    float cur_tilt = gimbal_get_tilt();
    float step = SERVO_MAX_RATE / SERVO_RATE_HZ;   /* 每周期最多 0.3° */

    for (;;) {
        float dp = s_tgt_pan - cur_pan;
        if (dp >  step) dp =  step;
        if (dp < -step) dp = -step;

        float dt = s_tgt_tilt - cur_tilt;
        if (dt >  step) dt =  step;
        if (dt < -step) dt = -step;

        if (dp > SERVO_WRITE_DB || dp < -SERVO_WRITE_DB) {
            cur_pan += dp;
            gimbal_set_pan(cur_pan);
            s_acc_dpan = s_acc_dpan + dp;
        }
        if (dt > SERVO_WRITE_DB || dt < -SERVO_WRITE_DB) {
            cur_tilt += dt;
            gimbal_set_tilt(cur_tilt);
        }

        vTaskDelay(pdMS_TO_TICKS(1000 / SERVO_RATE_HZ));
    }
}

/* 外环：用一帧的检测结果更新目标角，顺带修正雅可比系数 */
static void vision_update(blob_t *blob, int w, int h)
{
    if (!blob->found) {
        if (s_lost < VISION_LOST_FRAMES) s_lost++;
        return;                       /* 丢目标就原地保持，不甩头 */
    }

    float accum = s_acc_dpan;
    s_acc_dpan = 0.0f;

    static int  prev_cx = 0;
    static bool prev_ok = false;

    if (prev_ok && accum < 20.0f && accum > -20.0f) {
        if (accum > 1.5f || accum < -1.5f) {
            /* 舵机右转 accum 度，画面内容左移，质心应减小，比值取正 */
            float k_meas = (float)(prev_cx - blob->cx) / accum;
            if (k_meas > K_MIN && k_meas < K_MAX) {
                s_k_px_deg = s_k_px_deg * (1.0f - K_ALPHA) + k_meas * K_ALPHA;
            }
        }
    }
    prev_cx = blob->cx;
    prev_ok = true;
    s_lost = 0;

    float dx = (float)(blob->cx - w / 2);
    float dy = (float)(blob->cy - h / 2);

    float dpan = 0.0f, dtilt = 0.0f;

    if (dx > VISION_DEADBAND || dx < -VISION_DEADBAND) {
        dpan = clampf(dx * VISION_KP / s_k_px_deg,
                      -VISION_MAX_STEP, VISION_MAX_STEP);
    }
    if (dy > VISION_DEADBAND || dy < -VISION_DEADBAND) {
        /* 图像 y 向下为正；抬头会让画面内容下移，所以取负 */
        dtilt = clampf(-dy * VISION_KP / s_k_px_deg,
                       -VISION_MAX_STEP, VISION_MAX_STEP);
    }

    /* 目标是积分量，必须在限位内夹住，否则顶到限位后会往回冲 */
    s_tgt_pan  = clampf(s_tgt_pan  + dpan,  GIMBAL_PAN_MIN,  GIMBAL_PAN_MAX);
    s_tgt_tilt = clampf(s_tgt_tilt + dtilt, GIMBAL_TILT_MIN, GIMBAL_TILT_MAX);
}
#endif

/* 采集一帧 -> 颜色检测 -> 叠 HUD -> 刷到屏 */
static void video_task(void *arg)
{
    uint32_t cnt = 0;
    TickType_t t0 = xTaskGetTickCount();
    uint32_t fail = 0;

    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            if (++fail % 50 == 1) {
                ESP_LOGW(TAG, "取帧失败（累计 %lu 次）", (unsigned long)fail);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        fail = 0;

        int w = fb->width;
        int h = fb->height;
        uint16_t *px = (uint16_t *)fb->buf;

        int64_t t_det0 = esp_timer_get_time();
        blob_t blob = find_red_blob(px, w, h);
        int dt_us = (int)(esp_timer_get_time() - t_det0);

#if ENABLE_GIMBAL
        vision_update(&blob, w, h);
#endif

        if (blob.found) {
            draw_box(px, w, h, blob.minx, blob.miny, blob.maxx, blob.maxy, 0xFFE0);
            /* 质心画成 5x5 绿色小方块 */
            for (int dy = -2; dy <= 2; dy++) {
                for (int dx = -2; dx <= 2; dx++) {
                    put_px(px, w, h, blob.cx + dx, blob.cy + dy, 0x07E0);
                }
            }
        }

#if ENABLE_GIMBAL
        hud_draw(px, w, h, gimbal_get_pan(), gimbal_get_tilt());
#endif
        lcd_draw_frame(fb->buf, w, h);
        esp_camera_fb_return(fb);

        cnt++;
        TickType_t now = xTaskGetTickCount();
        if ((now - t0) >= pdMS_TO_TICKS(1000)) {
            ESP_LOGI(TAG, "帧率 %lu fps  检测 %d us", (unsigned long)cnt, dt_us);
            if (blob.found) {
                ESP_LOGI(TAG, "目标(%d,%d) dx=%d dy=%d 面积=%d",
                         blob.cx, blob.cy,
                         blob.cx - w / 2, blob.cy - h / 2,
                         blob.count);
            } else {
                ESP_LOGI(TAG, "画面里没找到红色目标");
            }
#if ENABLE_GIMBAL
            ESP_LOGI(TAG, "K=%.2f px/deg  目标P=%.1f T=%.1f  实际P=%.1f T=%.1f  丢帧=%d",
                     s_k_px_deg, s_tgt_pan, s_tgt_tilt,
                     gimbal_get_pan(), gimbal_get_tilt(), s_lost);
#endif
            cnt = 0;
            t0 = now;
        }
    }
}

#if ENABLE_GIMBAL
static void input_task(void *arg)
{
    while (1) {
        encoder_scan();
        int8_t d = encoder_read_delta();
        if (d != 0) {
            /* 手动只改"目标角"，由内环平滑走过去，避免与视觉环打架 */
            s_tgt_pan = clampf(s_tgt_pan + d * ENC_STEP_DEG,
                               GIMBAL_PAN_MIN, GIMBAL_PAN_MAX);
            ESP_LOGI(TAG, "手动偏航目标 -> %.0f°", s_tgt_pan);
        }

        if (key_scan() == KEY_SHIFT) {
            float tilt = s_tgt_tilt + KEY_STEP_DEG;
            if (tilt > GIMBAL_TILT_MAX) {
                tilt = GIMBAL_TILT_MIN;      /* 到顶回到底，方便反复测试 */
            }
            s_tgt_tilt = tilt;
            ESP_LOGI(TAG, "俯仰目标 -> %.0f°", tilt);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
#endif

/* 诊断用：把整屏刷成纯色。
 * 摄像头没起来时刷红，用来区分"屏和接线是好的，问题在摄像头"与"屏根本没亮"。 */
static void fill_screen(uint16_t color)
{
    size_t n = (size_t)LCD_H_RES * LCD_V_RES;
    uint16_t *buf = heap_caps_malloc(n * 2, MALLOC_CAP_SPIRAM);
    if (!buf) {
        ESP_LOGE(TAG, "刷屏缓冲申请失败");
        return;
    }
    for (size_t i = 0; i < n; i++) {
        buf[i] = color;
    }
    lcd_draw_frame(buf, LCD_H_RES, LCD_V_RES);
    free(buf);
}

/* 开机自检：依次刷红、绿、蓝、黑、白，每色停 0.8 秒。
 * 能看到颜色依次变化 => 屏和六根线全是好的，问题在图像数据。
 * 一直灰白 / 只有一种颜色 => 数据通道有问题，重点查 DC、CS、RST、SDA 四根。 */
static void color_test(void)
{
    static const uint16_t colors[5] = {0xF800, 0x07E0, 0x001F, 0x0000, 0xFFFF};
    static const char *names[5] = {"红", "绿", "蓝", "黑", "白"};

    for (int i = 0; i < 5; i++) {
        fill_screen(colors[i]);
        ESP_LOGI(TAG, "自检刷色：%s", names[i]);
        vTaskDelay(pdMS_TO_TICKS(800));
    }
}

void app_main(void)
{
#if ENABLE_GIMBAL
    gimbal_init();
    ESP_LOGI(TAG, "云台就绪 PAN=GPIO%d TILT=GPIO%d",
             (int)GIMBAL_PAN_PIN, (int)GIMBAL_TILT_PIN);
#else
    ESP_LOGI(TAG, "本阶段只验证 摄像头->屏，云台未启用");
#endif

    int cam_ok = (camera_init() == 0) ? 1 : 0;
    if (!cam_ok) {
        ESP_LOGE(TAG, "摄像头没起来：检查 DVP 排线是否插紧、传感器型号");
    }

    int lcd_ok = (lcd_init() == 0) ? 1 : 0;
    if (!lcd_ok) {
        ESP_LOGE(TAG, "屏幕没起来：检查 6 根信号线顺序和 3.3V/GND");
    } else {
        color_test();
    }

    if (lcd_ok && !cam_ok) {
        /* 屏亮但没图像 -> 刷红，说明屏这条路是通的 */
        fill_screen(0xF800);
        ESP_LOGW(TAG, "已刷红屏：屏通路正常，问题在摄像头");
    }

#if ENABLE_GIMBAL
    encoder_init();
    key_init();
    xTaskCreatePinnedToCore(input_task, "input", 3072, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(servo_loop_task, "servo", 3072, NULL, 6, NULL, 1);
#endif

    if (cam_ok) {
        xTaskCreatePinnedToCore(video_task, "video", 4096, NULL, 5, NULL, 0);
        ESP_LOGI(TAG, "启动完成：画面应实时出现在屏上");
    } else {
        ESP_LOGE(TAG, "摄像头不可用，未启动视频任务");
    }
}
