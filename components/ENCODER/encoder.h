#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include "driver/gpio.h"

/* 旋转编码器（EC11 类）：A/B 两相 + 可选按键，内部上拉，公共脚接地。
   核心板单独使用，接 47(A) 和 21(B)。这两个脚在丝印上写着 TFT_DC / TFT_RST，
   但那是给底板屏座预留的，核心板本身没接器件，所以是空脚。
   注意：不要改到 GPIO45，那是 strapping 脚，编码器静止时若有一相闭合接地，
   会改变上电瞬间的电平，可能导致 Flash 供电电压选错、板子起不来。 */
#define ENCODER_A_PIN   GPIO_NUM_47
#define ENCODER_B_PIN   GPIO_NUM_21

void   encoder_init(void);
void   encoder_scan(void);
int8_t encoder_read_delta(void);

#endif
