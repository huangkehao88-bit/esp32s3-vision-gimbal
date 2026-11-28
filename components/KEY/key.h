#ifndef KEY_H
#define KEY_H

#include <stdint.h>
#include "driver/gpio.h"

/* 俯仰步进按键：核心板单独使用，板上没有按键，需要外接一个轻触开关。
   一端接 GPIO46，另一端接 GND，靠内部上拉，按下读 0。
   GPIO46 是 strapping 脚，但只影响上电瞬间 ROM 日志是否打印，
   不影响启动模式（启动模式由 GPIO0 决定），做普通按键是安全的。
   注意别接到 GPIO0，那个脚上电时被按住会直接进下载模式。
   如果你的编码器自带按键（EC11 常见的第 5 个脚），直接用它接到 46 最省事。 */

#define KEY_PIN         GPIO_NUM_46
#define KEY_NONE        0
#define KEY_SHIFT       1

void    key_init(void);
uint8_t key_scan(void);

#endif
