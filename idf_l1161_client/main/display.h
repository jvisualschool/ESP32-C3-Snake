#pragma once
#include <stdint.h>
#include <stdbool.h>

#define LCD_W 240
#define LCD_H 320

void display_init(void);
void display_clear(uint16_t color);
void display_fill_rect(int x, int y, int w, int h, uint16_t color);
void display_draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale);
void display_draw_string(int x, int y, const char *str, uint16_t fg, uint16_t bg, int scale);

// Centered string (auto-calculates x from string length)
void display_draw_string_center(int y, const char *str, uint16_t fg, uint16_t bg, int scale);

// Centered string with dim color for chars in dim_chars (e.g. "[]," → 50% 밝기)
void display_draw_string_center_dim(int y, const char *str, uint16_t fg, uint16_t dim, uint16_t bg, int scale, const char *dim_chars);

// [ A ] 여백 2px, [ ] , 는 thin(얇게)+dim으로 중앙 정렬 (힌트용)
void display_draw_string_center_hint(int y, const char *str, uint16_t fg, uint16_t dim, uint16_t bg, int scale);

// "PRESS [ A ]" 한 줄: [ A ] 내부 여백 2px, [ ] thin+dim
void display_draw_title_press_a(int y, uint16_t fg, uint16_t dim, uint16_t bg, int scale);

// Thin title font (5x7) only for start screen titles
void display_draw_title_center(int y, const char *str, uint16_t fg, uint16_t bg, int scale);

// Horizontal line
void display_draw_hline(int y, int x1, int x2, uint16_t color, int thickness);

// Rounded rectangle fill (2px corner radius)
void display_fill_round_rect(int x, int y, int w, int h, uint16_t color);

// OLED (72x40 SSD1306)
void oled_init(void);
void oled_update(int score, uint32_t elapsed_sec);
void oled_clear(void);

// HSV -> byte-swapped RGB565 for ST7789
uint16_t display_hsv_to_rgb565(uint16_t hue, uint8_t sat, uint8_t val);

// Plain RGB565 -> byte-swapped for ST7789
uint16_t display_swap(uint16_t rgb565);

#define C_BLACK  0x0000
#define C_WHITE  display_swap(0xFFFF)
#define C_GREEN  display_swap(0x07E0)
#define C_BLUE   display_swap(0x001F)
