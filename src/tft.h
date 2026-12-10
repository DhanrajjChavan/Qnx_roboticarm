/*
 * Minimal driver for a 2.8" 240x320 SPI TFT (ILI9341) on QNX io-spi.
 * Landscape 320x240, RGB565, text only (built-in 5x7 font).
 */
#ifndef TFT_DRIVER_H
#define TFT_DRIVER_H

#include <stddef.h>
#include <stdint.h>

#define TFT_WIDTH  320
#define TFT_HEIGHT 240

#define TFT_RGB(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

#define TFT_BLACK   TFT_RGB(0, 0, 0)
#define TFT_WHITE   TFT_RGB(255, 255, 255)
#define TFT_GRAY    TFT_RGB(150, 150, 150)
#define TFT_RED     TFT_RGB(255, 60, 60)
#define TFT_GREEN   TFT_RGB(60, 220, 90)
#define TFT_YELLOW  TFT_RGB(255, 210, 40)
#define TFT_ORANGE  TFT_RGB(255, 140, 30)
#define TFT_CYAN    TFT_RGB(60, 210, 240)
#define TFT_BLUE    TFT_RGB(20, 60, 160)

typedef enum { TFT_ILI9341, TFT_ST7789, TFT_ILI9325 } tft_chip_t;

/* dc/rst set the data-command and reset GPIO lines (level 0 or 1). */
typedef void (*tft_pin_fn)(int level);

/* Returns 0 on success, otherwise an errno value. */
int  tft_init(const char *spi_dev, uint32_t spi_hz, tft_pin_fn dc, tft_pin_fn rst, tft_chip_t chip);
void tft_close(void);

/* Replace the io-spi transfer with your own (used to bit-bang the bus for wiring tests). */
void tft_set_transport(int (*fn)(const uint8_t *, size_t));

void tft_fill_rect(int x, int y, int w, int h, uint16_t color);

/* Draws `cols` character cells (text padded with spaces) in one SPI burst. Each cell is
 * 6*scale x 8*scale pixels. Characters outside ASCII 32..126 are drawn as '?'. */
void tft_draw_line(int x, int y, const char *text, int cols, int scale,
                   uint16_t fg, uint16_t bg);

#endif /* TFT_DRIVER_H */
