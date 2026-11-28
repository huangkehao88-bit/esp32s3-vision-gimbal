#include "key.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* 按下边沿 + 20ms 消抖，按住不重复、松开才认下一次。
   不使用 while 死等松手，避免引脚被拉低时把调用任务永久挂住。 */

static uint8_t s_last = 1;

void key_init(void)
{
    gpio_config_t gpio_structure = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ull << KEY_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&gpio_structure);
}

uint8_t key_scan(void)
{
    uint8_t level = gpio_get_level(KEY_PIN);

    if (level == 0 && s_last == 1) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (gpio_get_level(KEY_PIN) == 0) {
            s_last = 0;
            return KEY_SHIFT;
        }
    }
    if (level == 1) {
        s_last = 1;
    }
    return KEY_NONE;
}
