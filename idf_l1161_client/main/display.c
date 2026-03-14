#include "display.h"
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ssd1306.h"

#define LCD_MOSI  7
#define LCD_SCK   4
#define LCD_CS    10
#define LCD_DC    9
#define LCD_RST   8

#define BUF_LINES 8
static uint16_t g_buf[LCD_W * BUF_LINES];
static esp_lcd_panel_handle_t g_panel;
static esp_lcd_panel_handle_t g_oled_panel;
static TaskHandle_t g_main_task = NULL;

#define OLED_LOGICAL_W 40
#define OLED_LOGICAL_H 72
#define OLED_PHYS_W 72
#define OLED_PHYS_H 40
static uint8_t g_oled_fb[OLED_PHYS_W * OLED_PHYS_H / 8]; // Physical buffer

static bool lcd_on_color_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx) {
    BaseType_t high_task_wakeup = pdFALSE;
    if (g_main_task) vTaskNotifyGiveFromISR(g_main_task, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

static void wait_for_display(void) {
    if (g_main_task) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

// ========== 8x8 bitmap font (ASCII 32~126) ==========
// Each char is 8 bytes, each byte is one row (MSB=left pixel).
static const uint8_t font8x8[][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // 32 ' '
    {0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00}, // 33 '!'
    {0x66,0x66,0x24,0x00,0x00,0x00,0x00,0x00}, // 34 '"'
    {0x6C,0x6C,0xFE,0x6C,0xFE,0x6C,0x6C,0x00}, // 35 '#'
    {0x18,0x3E,0x60,0x3C,0x06,0x7C,0x18,0x00}, // 36 '$'
    {0x00,0xC6,0xCC,0x18,0x30,0x66,0xC6,0x00}, // 37 '%'
    {0x38,0x6C,0x38,0x76,0xDC,0xCC,0x76,0x00}, // 38 '&'
    {0x18,0x18,0x30,0x00,0x00,0x00,0x00,0x00}, // 39 '''
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, // 40 '('
    {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}, // 41 ')'
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, // 42 '*'
    {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}, // 43 '+'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, // 44 ','
    {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}, // 45 '-'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, // 46 '.'
    {0x06,0x0C,0x18,0x30,0x60,0xC0,0x80,0x00}, // 47 '/'
    {0x7C,0xC6,0xCE,0xD6,0xE6,0xC6,0x7C,0x00}, // 48 '0'
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, // 49 '1'
    {0x7C,0xC6,0x06,0x1C,0x30,0x66,0xFE,0x00}, // 50 '2'
    {0x7C,0xC6,0x06,0x3C,0x06,0xC6,0x7C,0x00}, // 51 '3'
    {0x1C,0x3C,0x6C,0xCC,0xFE,0x0C,0x1E,0x00}, // 52 '4'
    {0xFE,0xC0,0xFC,0x06,0x06,0xC6,0x7C,0x00}, // 53 '5'
    {0x38,0x60,0xC0,0xFC,0xC6,0xC6,0x7C,0x00}, // 54 '6'
    {0xFE,0xC6,0x0C,0x18,0x30,0x30,0x30,0x00}, // 55 '7'
    {0x7C,0xC6,0xC6,0x7C,0xC6,0xC6,0x7C,0x00}, // 56 '8'
    {0x7C,0xC6,0xC6,0x7E,0x06,0x0C,0x78,0x00}, // 57 '9'
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x00}, // 58 ':'
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x30}, // 59 ';'
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, // 60 '<'
    {0x00,0x00,0x7E,0x00,0x00,0x7E,0x00,0x00}, // 61 '='
    {0x60,0x30,0x18,0x0C,0x18,0x30,0x60,0x00}, // 62 '>'
    {0x7C,0xC6,0x0C,0x18,0x18,0x00,0x18,0x00}, // 63 '?'
    {0x7C,0xC6,0xDE,0xDE,0xDE,0xC0,0x78,0x00}, // 64 '@'
    {0x38,0x6C,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, // 65 'A'
    {0xFC,0x66,0x66,0x7C,0x66,0x66,0xFC,0x00}, // 66 'B'
    {0x3C,0x66,0xC0,0xC0,0xC0,0x66,0x3C,0x00}, // 67 'C'
    {0xF8,0x6C,0x66,0x66,0x66,0x6C,0xF8,0x00}, // 68 'D'
    {0xFE,0x62,0x68,0x78,0x68,0x62,0xFE,0x00}, // 69 'E'
    {0xFE,0x62,0x68,0x78,0x68,0x60,0xF0,0x00}, // 70 'F'
    {0x3C,0x66,0xC0,0xC0,0xCE,0x66,0x3A,0x00}, // 71 'G'
    {0xC6,0xC6,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, // 72 'H'
    {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 73 'I'
    {0x1E,0x0C,0x0C,0x0C,0xCC,0xCC,0x78,0x00}, // 74 'J'
    {0xE6,0x66,0x6C,0x78,0x6C,0x66,0xE6,0x00}, // 75 'K'
    {0xF0,0x60,0x60,0x60,0x62,0x66,0xFE,0x00}, // 76 'L'
    {0xC6,0xEE,0xFE,0xFE,0xD6,0xC6,0xC6,0x00}, // 77 'M'
    {0xC6,0xE6,0xF6,0xDE,0xCE,0xC6,0xC6,0x00}, // 78 'N'
    {0x7C,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, // 79 'O'
    {0xFC,0x66,0x66,0x7C,0x60,0x60,0xF0,0x00}, // 80 'P'
    {0x7C,0xC6,0xC6,0xC6,0xD6,0xDE,0x7C,0x06}, // 81 'Q'
    {0xFC,0x66,0x66,0x7C,0x6C,0x66,0xE6,0x00}, // 82 'R'
    {0x7C,0xC6,0x60,0x38,0x0C,0xC6,0x7C,0x00}, // 83 'S'
    {0x7E,0x7E,0x5A,0x18,0x18,0x18,0x3C,0x00}, // 84 'T'
    {0xC6,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, // 85 'U'
    {0xC6,0xC6,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, // 86 'V'
    {0xC6,0xC6,0xC6,0xD6,0xFE,0xEE,0xC6,0x00}, // 87 'W'
    {0xC6,0xC6,0x6C,0x38,0x6C,0xC6,0xC6,0x00}, // 88 'X'
    {0x66,0x66,0x66,0x3C,0x18,0x18,0x3C,0x00}, // 89 'Y'
    {0xFE,0xC6,0x8C,0x18,0x32,0x66,0xFE,0x00}, // 90 'Z'
    {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}, // 91 '['
    {0xC0,0x60,0x30,0x18,0x0C,0x06,0x02,0x00}, // 92 '\'
    {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}, // 93 ']'
    {0x10,0x38,0x6C,0xC6,0x00,0x00,0x00,0x00}, // 94 '^'
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF}, // 95 '_'
    {0x30,0x18,0x0C,0x00,0x00,0x00,0x00,0x00}, // 96 '`'
    {0x00,0x00,0x78,0x0C,0x7C,0xCC,0x76,0x00}, // 97 'a'
    {0xE0,0x60,0x7C,0x66,0x66,0x66,0xDC,0x00}, // 98 'b'
    {0x00,0x00,0x7C,0xC6,0xC0,0xC6,0x7C,0x00}, // 99 'c'
    {0x1C,0x0C,0x7C,0xCC,0xCC,0xCC,0x76,0x00}, // 100 'd'
    {0x00,0x00,0x7C,0xC6,0xFE,0xC0,0x7C,0x00}, // 101 'e'
    {0x38,0x6C,0x60,0xF0,0x60,0x60,0xF0,0x00}, // 102 'f'
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0xF8}, // 103 'g'
    {0xE0,0x60,0x6C,0x76,0x66,0x66,0xE6,0x00}, // 104 'h'
    {0x18,0x00,0x38,0x18,0x18,0x18,0x3C,0x00}, // 105 'i'
    {0x06,0x00,0x06,0x06,0x06,0x66,0x66,0x3C}, // 106 'j'
    {0xE0,0x60,0x66,0x6C,0x78,0x6C,0xE6,0x00}, // 107 'k'
    {0x38,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 108 'l'
    {0x00,0x00,0xEC,0xFE,0xD6,0xD6,0xD6,0x00}, // 109 'm'
    {0x00,0x00,0xDC,0x66,0x66,0x66,0x66,0x00}, // 110 'n'
    {0x00,0x00,0x7C,0xC6,0xC6,0xC6,0x7C,0x00}, // 111 'o'
    {0x00,0x00,0xDC,0x66,0x66,0x7C,0x60,0xF0}, // 112 'p'
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0x1E}, // 113 'q'
    {0x00,0x00,0xDC,0x76,0x60,0x60,0xF0,0x00}, // 114 'r'
    {0x00,0x00,0x7E,0xC0,0x7C,0x06,0xFC,0x00}, // 115 's'
    {0x30,0x30,0xFC,0x30,0x30,0x36,0x1C,0x00}, // 116 't'
    {0x00,0x00,0xCC,0xCC,0xCC,0xCC,0x76,0x00}, // 117 'u'
    {0x00,0x00,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, // 118 'v'
    {0x00,0x00,0xC6,0xD6,0xD6,0xFE,0x6C,0x00}, // 119 'w'
    {0x00,0x00,0xC6,0x6C,0x38,0x6C,0xC6,0x00}, // 120 'x'
    {0x00,0x00,0xC6,0xC6,0xCE,0x76,0x06,0xFC}, // 121 'y'
    {0x00,0x00,0xFC,0x98,0x30,0x64,0xFC,0x00}, // 122 'z'
    {0x0E,0x18,0x18,0x70,0x18,0x18,0x0E,0x00}, // 123 '{'
    {0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00}, // 124 '|'
    {0x70,0x18,0x18,0x0E,0x18,0x18,0x70,0x00}, // 125 '}'
    {0x76,0xDC,0x00,0x00,0x00,0x00,0x00,0x00}, // 126 '~'
};

// ========== Thin 5x7 title font (subset, uppercase only) ==========
// Each entry: 7 bits wide (bit6..bit0), 7 rows, MSB = left pixel
// Supported: ' ' . ! A B C D E G I K M N O P R S T U V
typedef struct {
    char ch;
    uint8_t rows[7];
} thin_glyph_t;

static const thin_glyph_t thin_font[] = {
    { ' ', {0,0,0,0,0,0,0} },
    { '.', {0,0,0,0,0,0,0x04} },
    { '!', {0x04,0x04,0x04,0x04,0x04,0x00,0x04} },
    { 'A', {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11} },
    { 'B', {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E} },
    { 'C', {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E} },
    { 'D', {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E} },
    { 'E', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F} },
    { 'G', {0x0E,0x11,0x10,0x17,0x11,0x11,0x0E} },
    { 'I', {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E} },
    { 'K', {0x11,0x12,0x14,0x18,0x14,0x12,0x11} },
    { 'M', {0x11,0x1B,0x15,0x11,0x11,0x11,0x11} },
    { 'N', {0x11,0x19,0x15,0x13,0x11,0x11,0x11} },
    { 'O', {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E} },
    { 'P', {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10} },
    { 'R', {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11} },
    { 'S', {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E} },
    { 'T', {0x1F,0x04,0x04,0x04,0x04,0x04,0x04} },
    { 'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0E} },
    { 'V', {0x11,0x11,0x11,0x0A,0x0A,0x04,0x04} },
    /* 얇은 괄호/쉼표 (2픽셀 선으로 [,] 덜 굵게) */
    { '[', {0x18,0x10,0x10,0x10,0x10,0x10,0x18} },  /* 좌측 2열 */
    { ']', {0x0C,0x04,0x04,0x04,0x04,0x04,0x0C} },  /* 우측 2열 */
    { ',', {0x00,0x00,0x00,0x00,0x00,0x08,0x10} },
};

static const thin_glyph_t *find_thin_glyph(char ch)
{
    for (size_t i = 0; i < sizeof(thin_font)/sizeof(thin_font[0]); ++i) {
        if (thin_font[i].ch == ch) return &thin_font[i];
    }
    return NULL;
}

// ========== Helpers ==========

uint16_t display_swap(uint16_t c)
{
    return (c >> 8) | (c << 8);
}

uint16_t display_hsv_to_rgb565(uint16_t h, uint8_t s, uint8_t v)
{
    h %= 360;
    uint8_t region = h / 60;
    uint8_t remainder = (h % 60) * 255 / 60;

    uint8_t p = (uint16_t)v * (255 - s) / 255;
    uint8_t q = (uint16_t)v * (255 - ((uint16_t)s * remainder / 255)) / 255;
    uint8_t t = (uint16_t)v * (255 - ((uint16_t)s * (255 - remainder) / 255)) / 255;

    uint8_t r, g, b;
    switch (region) {
    case 0:  r = v; g = t; b = p; break;
    case 1:  r = q; g = v; b = p; break;
    case 2:  r = p; g = v; b = t; break;
    case 3:  r = p; g = q; b = v; break;
    case 4:  r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
    }

    uint16_t rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    return display_swap(rgb565);
}

// ========== Low-level LCD ==========

void display_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;

    int max_lines = (int)(sizeof(g_buf) / (w * sizeof(uint16_t)));
    if (max_lines < 1) max_lines = 1;

    for (int row = 0; row < h; row += max_lines) {
        int lines = (h - row < max_lines) ? (h - row) : max_lines;
        int cnt = w * lines;
        for (int i = 0; i < cnt; i++) g_buf[i] = color;
        esp_lcd_panel_draw_bitmap(g_panel, x, y + row, x + w, y + row + lines, g_buf);
        wait_for_display();
    }
}

void display_clear(uint16_t color)
{
    display_fill_rect(0, 0, LCD_W, LCD_H, color);
}

// ========== Text rendering ==========

void display_draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale)
{
    int idx = (int)ch - 32;
    if (idx < 0 || idx > 94) idx = 0;

    int cw = 8 * scale;
    int ch_h = 8 * scale;

    if (x + cw > LCD_W || y + ch_h > LCD_H || x < 0 || y < 0) return;

    const uint8_t *glyph = font8x8[idx];

    // Build entire character into g_buf and send in one go (max 24*24 = 576 pixels, fits in buffer)
    if (cw * ch_h <= LCD_W * BUF_LINES) {
        int px = 0;
        for (int row = 0; row < 8; row++) {
            uint8_t bits = glyph[row];
            for (int sy = 0; sy < scale; sy++) {
                for (int col = 0; col < 8; col++) {
                    uint16_t c = (bits & (0x80 >> col)) ? fg : bg;
                    for (int sx = 0; sx < scale; sx++)
                        g_buf[px++] = c;
                }
            }
        }
        esp_lcd_panel_draw_bitmap(g_panel, x, y, x + cw, y + ch_h, g_buf);
        wait_for_display();
    } else {
        for (int row = 0; row < 8; row++) {
            uint8_t bits = glyph[row];
            for (int sy = 0; sy < scale; sy++) {
                int px = 0;
                for (int col = 0; col < 8; col++) {
                    uint16_t c = (bits & (0x80 >> col)) ? fg : bg;
                    for (int sx = 0; sx < scale; sx++)
                        g_buf[px++] = c;
                }
                esp_lcd_panel_draw_bitmap(g_panel, x, y + row * scale + sy,
                                          x + cw, y + row * scale + sy + 1, g_buf);
                wait_for_display();
            }
        }
    }
}

void display_draw_string(int x, int y, const char *str, uint16_t fg, uint16_t bg, int scale)
{
    int cx = x;
    int cw = 8 * scale;
    while (*str) {
        if (*str == '\n') {
            cx = x;
            y += 8 * scale + 4;
        } else {
            display_draw_char(cx, y, *str, fg, bg, scale);
            cx += cw;
        }
        str++;
    }
}

static int str_line_len(const char *s)
{
    int n = 0;
    while (*s && *s != '\n') { n++; s++; }
    return n;
}

void display_draw_string_center(int y, const char *str, uint16_t fg, uint16_t bg, int scale)
{
    int cw = 8 * scale;
    while (*str) {
        int len = str_line_len(str);
        int x = (LCD_W - len * cw) / 2;
        if (x < 0) x = 0;
        for (int i = 0; i < len; i++) {
            display_draw_char(x + i * cw, y, str[i], fg, bg, scale);
        }
        str += len;
        if (*str == '\n') str++;
        y += 8 * scale + 4;
    }
}

static int char_in_set(char c, const char *set)
{
    while (*set) { if (*set == c) return 1; set++; }
    return 0;
}

/* thin 폰트로 한 글자 그리기. 반환값: 글자 너비(5*scale). 없으면 0. */
static int draw_thin_glyph_at(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale)
{
    const thin_glyph_t *g = find_thin_glyph(ch);
    if (!g) return 0;
    int gw = 5 * scale;
    int px = 0;
    for (int row = 0; row < 7; row++) {
        uint8_t bits = g->rows[row];
        for (int sy = 0; sy < scale; sy++) {
            for (int col = 0; col < 5; col++) {
                uint16_t c = (bits & (1 << (4 - col))) ? fg : bg;
                for (int sx = 0; sx < scale; sx++) g_buf[px++] = c;
            }
        }
    }
    esp_lcd_panel_draw_bitmap(g_panel, x, y, x + gw, y + 7 * scale, g_buf);
    wait_for_display();
    return gw;
}

#define BRACKET_GAP_PX 2  /* [ A ] 내부 여백 2픽셀 */

/* [ A ] 는 여백 2px만, [ ] , 는 thin(얇게) + dim 색으로 중앙 정렬 */
void display_draw_string_center_hint(int y, const char *str, uint16_t fg, uint16_t dim, uint16_t bg, int scale)
{
    int cw = 8 * scale;
    int thin_w = 5 * scale;
    int total_w = 0;
    const char *p = str;
    int len = str_line_len(p);
    /* "[ A ]" 구간이면 5+2+8+2+5 = 18*scale+4, 아니면 글자별 너비 */
    if (len >= 5 && p[0] == '[' && p[1] == ' ' && p[2] == 'A' && p[3] == ' ' && p[4] == ']') {
        total_w += thin_w + BRACKET_GAP_PX + cw + BRACKET_GAP_PX + thin_w;
        p += 5;
        len -= 5;
    }
    for (int i = 0; i < len; i++)
        total_w += (char_in_set(p[i], "[],") ? thin_w : cw);
    int x = (LCD_W - total_w) / 2;
    if (x < 0) x = 0;
    p = str;
    len = str_line_len(p);
    if (len >= 5 && p[0] == '[' && p[1] == ' ' && p[2] == 'A' && p[3] == ' ' && p[4] == ']') {
        x += draw_thin_glyph_at(x, y, '[', dim, bg, scale);
        x += BRACKET_GAP_PX;
        display_draw_char(x, y, 'A', fg, bg, scale);
        x += cw;
        x += BRACKET_GAP_PX;
        x += draw_thin_glyph_at(x, y, ']', dim, bg, scale);
        p += 5;
        len -= 5;
    }
    for (int i = 0; i < len; i++) {
        char ch = p[i];
        if (char_in_set(ch, "[],")) {
            x += draw_thin_glyph_at(x, y, ch, dim, bg, scale);
        } else {
            display_draw_char(x, y, ch, fg, bg, scale);
            x += cw;
        }
    }
}

/* "PRESS [ A ]" 한 줄 중앙 정렬, [ A ] 내부 여백 2px, [ ] 는 thin+dim */
void display_draw_title_press_a(int y, uint16_t fg, uint16_t dim, uint16_t bg, int scale)
{
    int gw = 5 * scale;
    int spacing = 1 * scale;
    int cw = 8 * scale;
    /* "PRESS " = 6글자(공백 포함), "[ A ]" = thin+2+thin(A)+2+thin */
    int press_w = 6 * (gw + spacing) - spacing;
    int bracket_w = gw + BRACKET_GAP_PX + gw + BRACKET_GAP_PX + gw;
    int total_w = press_w + bracket_w;
    int x = (LCD_W - total_w) / 2;
    if (x < 0) x = 0;
    const char *press = "PRESS ";
    for (int i = 0; i < 6; i++) {
        char ch = press[i];
        const thin_glyph_t *g = find_thin_glyph(ch);
        if (g) {
            (void)draw_thin_glyph_at(x, y, ch, fg, bg, scale);
            x += gw + spacing;
        } else {
            display_draw_char(x, y, ch, fg, bg, scale);
            x += cw;
        }
    }
    x += draw_thin_glyph_at(x, y, '[', dim, bg, scale);
    x += BRACKET_GAP_PX;
    (void)draw_thin_glyph_at(x, y, 'A', fg, bg, scale);
    x += gw;
    x += BRACKET_GAP_PX;
    (void)draw_thin_glyph_at(x, y, ']', dim, bg, scale);
}

void display_draw_string_center_dim(int y, const char *str, uint16_t fg, uint16_t dim, uint16_t bg, int scale, const char *dim_chars)
{
    int cw = 8 * scale;
    while (*str) {
        int len = str_line_len(str);
        int x = (LCD_W - len * cw) / 2;
        if (x < 0) x = 0;
        for (int i = 0; i < len; i++) {
            uint16_t color = char_in_set(str[i], dim_chars) ? dim : fg;
            display_draw_char(x + i * cw, y, str[i], color, bg, scale);
        }
        str += len;
        if (*str == '\n') str++;
        y += 8 * scale + 4;
    }
}

void display_draw_title_center(int y, const char *str, uint16_t fg, uint16_t bg, int scale)
{
    // Thin font: 5px glyph + 1px space
    int gw = 5 * scale;
    int spacing = 1 * scale;
    while (*str) {
        int len = str_line_len(str);
        int total_w = len * (gw + spacing) - spacing;
        if (total_w < 0) total_w = 0;
        int x = (LCD_W - total_w) / 2;
        if (x < 0) x = 0;

        for (int i = 0; i < len; i++) {
            char ch = str[i];
            const thin_glyph_t *g = find_thin_glyph(ch);
            if (!g) {
                // fallback to regular font
                display_draw_char(x, y, ch, fg, bg, scale);
            } else {
                int px = 0;
                for (int row = 0; row < 7; row++) {
                    uint8_t bits = g->rows[row];
                    for (int sy = 0; sy < scale; sy++) {
                        for (int col = 0; col < 5; col++) {
                            uint16_t c = (bits & (1 << (4 - col))) ? fg : bg;
                            for (int sx = 0; sx < scale; sx++) {
                                g_buf[px++] = c;
                            }
                        }
                    }
                }
                esp_lcd_panel_draw_bitmap(g_panel, x, y, x + gw, y + 7 * scale, g_buf);
                wait_for_display();
            }
            x += gw + spacing;
        }

        str += len;
        if (*str == '\n') str++;
        y += 7 * scale + 6;
    }
}

void display_draw_hline(int y, int x1, int x2, uint16_t color, int thickness)
{
    if (thickness < 1) thickness = 1;
    display_fill_rect(x1, y, x2 - x1, thickness, color);
}

/* 둥근 사각형 채우기 (반지름 2픽셀, 모서리 빈 픽셀 없이 완성) */
void display_fill_round_rect(int x, int y, int w, int h, uint16_t color)
{
    const int r = 2;
    if (w < 2 * r || h < 2 * r) {
        display_fill_rect(x, y, w, h, color);
        return;
    }
    display_fill_rect(x + r, y, w - 2 * r, h, color);
    display_fill_rect(x, y + r, r, h - 2 * r, color);
    display_fill_rect(x + w - r, y + r, r, h - 2 * r, color);
    /* 네 모서리 둥글게 (2px 반경) + 꼭짓점 1픽셀씩 채워서 빈틈 없음 */
    display_fill_rect(x, y, 1, 1, color);
    display_fill_rect(x + 1, y, 1, 1, color);
    display_fill_rect(x, y + 1, 1, 1, color);
    display_fill_rect(x + 1, y + 1, 1, 1, color);
    display_fill_rect(x + w - 2, y, 1, 1, color);
    display_fill_rect(x + w - 1, y, 1, 1, color);
    display_fill_rect(x + w - 2, y + 1, 1, 1, color);
    display_fill_rect(x + w - 1, y + 1, 1, 1, color);
    display_fill_rect(x, y + h - 2, 1, 1, color);
    display_fill_rect(x, y + h - 1, 1, 1, color);
    display_fill_rect(x + 1, y + h - 2, 1, 1, color);
    display_fill_rect(x + 1, y + h - 1, 1, 1, color);
    display_fill_rect(x + w - 2, y + h - 2, 1, 1, color);
    display_fill_rect(x + w - 1, y + h - 2, 1, 1, color);
    display_fill_rect(x + w - 2, y + h - 1, 1, 1, color);
    display_fill_rect(x + w - 1, y + h - 1, 1, 1, color);
}

// ========== OLED SSD1306 (72x40) ==========

// Physical buffer is 72x40. Logical is 40x72 (Rotated +90)
static void oled_draw_pixel(int x, int y, int color)
{
    if (x < 0 || x >= OLED_LOGICAL_W || y < 0 || y >= OLED_LOGICAL_H) return;
    
    // +90 CW Rotation (180 from previous -90): 
    // Logical (x, y) 40x72 -> Physical (px, py) 72x40
    // px = (OLED_PHYS_W - 1) - y
    // py = x
    int px = (OLED_PHYS_W - 1) - y;
    int py = x;

    int page = py / 8;
    int bit = py % 8;
    if (color) g_oled_fb[page * OLED_PHYS_W + px] |= (1 << bit);
    else g_oled_fb[page * OLED_PHYS_W + px] &= ~(1 << bit);
}

static void oled_draw_char(int x, int y, char ch)
{
    int idx = (unsigned char)ch - 32;
    if (idx < 0 || idx > 94) idx = 0;
    const uint8_t *glyph = font8x8[idx];
    for (int r = 0; r < 8; r++) {
        uint8_t bits = glyph[r];
        for (int c = 0; c < 8; c++) {
            if (bits & (0x80 >> c)) oled_draw_pixel(x + c, y + r, 1);
        }
    }
}

static void oled_draw_string(int x, int y, const char *s)
{
    while (*s) {
        oled_draw_char(x, y, *s++);
        x += 8;
    }
}

void oled_clear(void)
{
    memset(g_oled_fb, 0, sizeof(g_oled_fb));
    if (g_oled_panel) {
        // Physical drawing: 72x40 at offset 28
        esp_lcd_panel_draw_bitmap(g_oled_panel, 28, 0, 28 + OLED_PHYS_W, OLED_PHYS_H, g_oled_fb);
    }
}

void oled_update(int score, uint32_t elapsed_sec)
{
    if (!g_oled_panel) return;
    memset(g_oled_fb, 0, sizeof(g_oled_fb));
    
    char buf[32];
    // Rotated 40x72 layout
    oled_draw_string(2, 4, "SCORE");
    snprintf(buf, sizeof(buf), "%d", score);
    oled_draw_string(2, 14, buf);
    
    oled_draw_string(2, 38, "TIME");
    uint32_t m = elapsed_sec / 60;
    uint32_t s = elapsed_sec % 60;
    snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned int)m, (unsigned int)s);
    oled_draw_string(2, 48, buf);
    
    // Physical drawing: 72x40 at offset 28
    esp_lcd_panel_draw_bitmap(g_oled_panel, 28, 0, 28 + OLED_PHYS_W, OLED_PHYS_H, g_oled_fb);
}

void oled_init(void)
{
    // I2C Initialize (GPIO 5, 6)
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = 0,
        .scl_io_num = 6,
        .sda_io_num = 5,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &bus_handle));

    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr = 0x3C,
        .scl_speed_hz = 100 * 1000, // 100kHz for stability
        .control_phase_bytes = 1,
        .dc_bit_offset = 6,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    esp_lcd_panel_io_handle_t io_handle = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(bus_handle, &io_config, &io_handle));

    esp_lcd_panel_dev_config_t panel_config = {
        .bits_per_pixel = 1,
        .reset_gpio_num = -1,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io_handle, &panel_config, &g_oled_panel));

    esp_lcd_panel_reset(g_oled_panel);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_lcd_panel_init(g_oled_panel);
    
    // --- Essential SSD1306 Configuration for 72x40 ---
    esp_lcd_panel_io_tx_param(io_handle, 0x8D, (uint8_t[]){0x14}, 1); // Charge Pump Enable (Bright)
    esp_lcd_panel_io_tx_param(io_handle, 0xD9, (uint8_t[]){0xF1}, 1); // Pre-charge Period
    esp_lcd_panel_io_tx_param(io_handle, 0xDB, (uint8_t[]){0x40}, 1); // VCOMH Deselect Level
    esp_lcd_panel_io_tx_param(io_handle, 0xA8, (uint8_t[]){0x27}, 1); // MUX Ratio: 39 (for 40 lines)
    esp_lcd_panel_io_tx_param(io_handle, 0x20, (uint8_t[]){0x00}, 1); // Horizontal Addressing Mode
    esp_lcd_panel_io_tx_param(io_handle, 0xDA, (uint8_t[]){0x12}, 1); // COM Pins Config
    esp_lcd_panel_io_tx_param(io_handle, 0x81, (uint8_t[]){0xFF}, 1); // Maximum Contrast (Max Brightness)
    
    esp_lcd_panel_invert_color(g_oled_panel, false); // Normal display
    esp_lcd_panel_mirror(g_oled_panel, false, false); // Reset hardware mirror, handle by rotation logic
    esp_lcd_panel_disp_on_off(g_oled_panel, true);
    
    ESP_LOGI("OLED", "SSD1306 72x40 Optimized & Brightened OK");
    oled_clear();
}

// ========== Init ==========

void display_init(void)
{
    gpio_config_t rst = {
        .pin_bit_mask = (1ULL << LCD_RST),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst);
    gpio_set_level(LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    spi_bus_config_t bus = {
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = LCD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * BUF_LINES * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = LCD_CS,
        .dc_gpio_num = LCD_DC,
        .spi_mode = 0,
        .pclk_hz = 20 * 1000 * 1000,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_cfg, &io));

    g_main_task = xTaskGetCurrentTaskHandle();
    esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = lcd_on_color_trans_done
    };
    esp_lcd_panel_io_register_event_callbacks(io, &cbs, NULL);

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pcfg, &g_panel));

    esp_lcd_panel_reset(g_panel);
    esp_lcd_panel_init(g_panel);
    esp_lcd_panel_invert_color(g_panel, true);
    esp_lcd_panel_mirror(g_panel, true, true);
    /* 전체 화면 백색 제거: 켜기 전에 검은색으로 채움 */
    display_clear(C_BLACK);
    esp_lcd_panel_disp_on_off(g_panel, true);
}
