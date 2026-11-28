#include "gimbal.h"
#include "driver/ledc.h"

/* 双轴云台：两路舵机共用同一个 LEDC 定时器（50Hz / 10bit），各占一个通道。
   写法与 11_PWMServoMotor、26_RFIDDoorLock 的 SERVO 组件保持一致。

   【注意】摄像头 XCLK 由 esp32-camera 用 LEDC_TIMER_0 + LEDC_CHANNEL_0 产生，
   所以舵机必须换到 TIMER_1，否则 XCLK 出不来、摄像头没有图像。 */

#define LEDC_TIMER    LEDC_TIMER_1
#define LEDC_CH_PAN   LEDC_CHANNEL_1
#define LEDC_CH_TILT  LEDC_CHANNEL_2

#define DUTY_UNIT_US  1024.0f     /* 10bit 占空比全量程 */
#define PERIOD_US     20000.0f    /* 50Hz 周期 20ms */

static float s_pan  = GIMBAL_PAN_CENTER;
static float s_tilt = GIMBAL_TILT_CENTER;

/* 角度 -> 10bit 占空比：0.5ms~2.5ms 脉宽对应 0°~180° */
static void apply_duty(ledc_channel_t ch, float angle)
{
    /* 全量程线性映射：0° -> 25，180° -> 128（等价于 (angle/1800 + 0.025) * 1024） */
    float duty_f = (angle / 1800.0f + 0.025f) * DUTY_UNIT_US;
    if (duty_f < 0.0f)   duty_f = 0.0f;
    if (duty_f > 128.0f) duty_f = 128.0f;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (uint32_t)duty_f);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static float clamp_pan(float a)
{
    if (a < GIMBAL_PAN_MIN) a = GIMBAL_PAN_MIN;
    if (a > GIMBAL_PAN_MAX) a = GIMBAL_PAN_MAX;
    return a;
}

static float clamp_tilt(float a)
{
    if (a < GIMBAL_TILT_MIN) a = GIMBAL_TILT_MIN;
    if (a > GIMBAL_TILT_MAX) a = GIMBAL_TILT_MAX;
    return a;
}

void gimbal_init(void)
{
    ledc_timer_config_t timer_structure = {
        .clk_cfg = LEDC_AUTO_CLK,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = 50,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER,
    };
    ledc_timer_config(&timer_structure);

    ledc_channel_config_t ch_pan = {
        .channel = LEDC_CH_PAN,
        .duty = 77,
        .flags.output_invert = 0,
        .gpio_num = GIMBAL_PAN_PIN,
        .hpoint = 0,
        .intr_type = LEDC_INTR_DISABLE,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER,
    };
    ledc_channel_config(&ch_pan);

    ledc_channel_config_t ch_tilt = {
        .channel = LEDC_CH_TILT,
        .duty = 77,
        .flags.output_invert = 0,
        .gpio_num = GIMBAL_TILT_PIN,
        .hpoint = 0,
        .intr_type = LEDC_INTR_DISABLE,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER,
    };
    ledc_channel_config(&ch_tilt);

    gimbal_home();
}

void gimbal_set_pan(float angle)
{
    angle = clamp_pan(angle);
#if GIMBAL_PAN_REVERSE
    angle = 180.0f - angle;
#endif
    s_pan = angle;
    apply_duty(LEDC_CH_PAN, angle);
}

void gimbal_set_tilt(float angle)
{
    angle = clamp_tilt(angle);
#if GIMBAL_TILT_REVERSE
    angle = 180.0f - angle;
#endif
    s_tilt = angle;
    apply_duty(LEDC_CH_TILT, angle);
}

void gimbal_move(float pan, float tilt)
{
    gimbal_set_pan(pan);
    gimbal_set_tilt(tilt);
}

void gimbal_home(void)
{
    gimbal_set_pan(GIMBAL_PAN_CENTER);
    gimbal_set_tilt(GIMBAL_TILT_CENTER);
}

float gimbal_get_pan(void)  { return s_pan; }
float gimbal_get_tilt(void) { return s_tilt; }
