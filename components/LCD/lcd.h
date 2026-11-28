#ifndef LCD_H
#define LCD_H

#include <stdint.h>

/* 2.0 寸 ST7789（240x320）。旋转 90° 后逻辑分辨率变成 320x240，
   正好与摄像头的 FRAMESIZE_QVGA(320x240) 一一对应，不需要缩放。 */
#define LCD_H_RES   320
#define LCD_V_RES   240

int  lcd_init(void);
void lcd_draw_frame(const void *rgb565, int w, int h);

#endif
