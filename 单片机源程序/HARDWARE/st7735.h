#ifndef __ST7735_H
#define __ST7735_H

#include "sys.h"

#define ST7735_WIDTH   128
#define ST7735_HEIGHT  160

#define ST7735_BLACK   0x0000
#define ST7735_WHITE   0xFFFF
#define ST7735_RED     0xF800
#define ST7735_GREEN   0x07E0
#define ST7735_BLUE    0x001F
#define ST7735_YELLOW  0xFFE0
#define ST7735_CYAN    0x07FF
#define ST7735_MAGENTA 0xF81F
#define ST7735_GRAY    0x8410

void ST7735_Init(void);
void ST7735_FillScreen(u16 color);
void ST7735_FillRect(u16 x, u16 y, u16 w, u16 h, u16 color);
void ST7735_DrawPixel(u16 x, u16 y, u16 color);
void ST7735_DrawChar(u16 x, u16 y, char ch, u16 color, u16 bg);
void ST7735_DrawString(u16 x, u16 y, const char *str, u16 color, u16 bg);

#endif
