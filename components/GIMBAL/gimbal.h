#ifndef GIMBAL_H
#define GIMBAL_H

/* 双轴云台驱动（第一阶段：开环角度控制 + 运动学标定）
 *
 * PAN  = 偏航轴，底部水平旋转，向右为正
 * TILT = 俯仰轴，竖直平面旋转，向上为正
 *
 * 角度统一用 float 保存：10bit PWM 在 180° 上对应约 0.176°/LSB，
 * 视觉伺服每帧修正量常常不到 1°，用整数度会把增量直接吃掉，控制精度会被量化卡死。
 */

#include "driver/gpio.h"

/* 【本阶段引脚依据：核心板单独使用，不插小智底板】
 *
 * 不插底板时，底板上那颗音频芯片（麦克风+功放）、屏座、按键、充电检测都不存在，
 * 它们占的脚随即全部空闲。当前总分配：
 *   屏（临时接法，见 lcd.c）: 39(SCL) 40(SDA) 41(RST) 42(DC) 1(CS) 2(BL)
 *   偏航舵机 : 38  （核心板丝印 TFT_BL，实际是空脚）
 *   俯仰舵机 : 48  （完全空闲）
 *   编码器   : 47(A) / 21(B) （核心板丝印 TFT_DC / TFT_RST，实际是空脚）
 *   按键     : 46  （需外接一个轻触开关到 GND，核心板本身没有按键）
 *   不动的脚 : 19/20(原生USB) 43/44(UART0) 35~37(Octal PSRAM) 26~32(Flash)
 *   摄像头   : 4 5 6 7 13 15 8 9 10 11 12 16 17 18（焊死，动不了）
 *
 * 为什么俯仰不用 GPIO45：45 是 strapping 脚，上电瞬间的电平决定 Flash 的 VDD_SPI
 * 取 1.8V 还是 3.3V，被外部拉低可能导致直接起不来。舵机信号线平时不拉低，
 * 但没必要冒这个险，所以换成彻底空闲的 48。 */

#define GIMBAL_PAN_PIN      GPIO_NUM_38
#define GIMBAL_TILT_PIN     GPIO_NUM_48

/* 装配方向修正：若实机转向与预期相反，把对应值改成 1 */
#define GIMBAL_PAN_REVERSE  0
#define GIMBAL_TILT_REVERSE 0

/* 软限位：防止撞支架造成堵转烧舵机。装好后按实际结构调整。 */
#define GIMBAL_PAN_MIN      0.0f
#define GIMBAL_PAN_MAX      180.0f
#define GIMBAL_TILT_MIN     30.0f
#define GIMBAL_TILT_MAX     150.0f

#define GIMBAL_PAN_CENTER   90.0f
#define GIMBAL_TILT_CENTER  90.0f

void  gimbal_init(void);

void  gimbal_set_pan(float angle);
void  gimbal_set_tilt(float angle);
void  gimbal_move(float pan, float tilt);
void  gimbal_home(void);

float gimbal_get_pan(void);
float gimbal_get_tilt(void);

#endif
