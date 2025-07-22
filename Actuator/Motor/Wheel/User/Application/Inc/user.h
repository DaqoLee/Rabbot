#pragma once
// #include "foc.h"
#include "stdio.h"
#include "conf.h"
#include "arm_math.h"

#ifdef __cplusplus
extern "C" {
#endif


void setup(void);
void FocLoop(void);
void UserLoop(void);
void torqueLoop(void);
// extern FOCController motor;
void HSVtoRGB(int h, int s, int v, uint8_t *r, uint8_t *g, uint8_t *b);
void ws2812_set_RGB(uint8_t R, uint8_t G, uint8_t B, uint16_t num);
void WS2812_Init();
#ifdef __cplusplus
}
#endif
