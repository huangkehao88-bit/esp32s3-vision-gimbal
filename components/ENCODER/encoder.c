#include "encoder.h"

/* A 相单沿解码：A 相每次跳变时读 B 相电平判断方向。
   不做 while 等待、不做阻塞，扫描周期由调用者决定（本工程 10ms）。 */

static int32_t s_delta  = 0;
static int     s_last_a = 1;

void encoder_init(void)
{
    gpio_config_t gpio_structure = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ull << ENCODER_A_PIN) | (1ull << ENCODER_B_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&gpio_structure);

    s_last_a = gpio_get_level(ENCODER_A_PIN);
}

void encoder_scan(void)
{
    int a = gpio_get_level(ENCODER_A_PIN);
    int b = gpio_get_level(ENCODER_B_PIN);

    if (a != s_last_a) {
        if (a == 1) {
            s_delta += (b == 0) ? 1 : -1;
        } else {
            s_delta += (b == 1) ? 1 : -1;
        }
        s_last_a = a;
    }
}

int8_t encoder_read_delta(void)
{
    int8_t val = (s_delta > 127) ? 127 : (s_delta < -127) ? -127 : (int8_t)s_delta;
    s_delta = 0;
    return val;
}
