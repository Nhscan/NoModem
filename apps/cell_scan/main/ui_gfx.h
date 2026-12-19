/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Small ST7789 graphics helpers for the T-Embed cell scanner UI. */
#ifndef UI_GFX_H_
#define UI_GFX_H_

#include <stdint.h>
#include <stdbool.h>

#define UI_W 320
#define UI_H 170

/* RGB565 in the byte order the ST7789 expects on SPI (high byte first). */
static inline uint16_t ui_rgb(uint8_t r, uint8_t g, uint8_t b) {
	uint16_t v = (uint16_t)((((uint16_t)(r & 0xF8)) << 8) | (((uint16_t)(g & 0xFC)) << 3) | (b >> 3));
	return (uint16_t)((v >> 8) | (v << 8));
}

bool ui_gfx_init(void);
void ui_gfx_fill(int x, int y, int w, int h, uint16_t color);
void ui_gfx_rect(int x, int y, int w, int h, uint16_t color);
void ui_gfx_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale);
int ui_gfx_text_w(const char *s, int scale);
void ui_gfx_blit(int x, int y, int w, int h, const uint16_t *px);
uint16_t *ui_gfx_scratch(void); /* 5120 uint16 pixels, reused by widgets */

#endif
