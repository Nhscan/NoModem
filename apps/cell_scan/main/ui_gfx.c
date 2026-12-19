/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Minimal ST7789 SPI display driver + text/rect primitives for the T-Embed
 * CC1101 (170x320 panel used in landscape 320x170, rotation 3). */
#include "ui_gfx.h"
#include "ui_font.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"

#define PIN_TFT_BL   21
#define PIN_TFT_MOSI 9
#define PIN_TFT_SCLK 11
#define PIN_TFT_CS   41
#define PIN_TFT_DC   16
#define PIN_TFT_RST  40
#define PIN_PWR_EN   15

#define SCRATCH_PIXELS (320 * 16)

static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t s_panel;
static SemaphoreHandle_t s_done;
static uint16_t s_buf[SCRATCH_PIXELS];

static bool IRAM_ATTR color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx) {
	(void)io;
	(void)edata;
	(void)ctx;
	BaseType_t woken = pdFALSE;
	xSemaphoreGiveFromISR(s_done, &woken);
	return woken == pdTRUE;
}

uint16_t *ui_gfx_scratch(void) { return s_buf; }

bool ui_gfx_init(void) {
	gpio_config_t out = {
		.pin_bit_mask = (1ULL << PIN_PWR_EN) | (1ULL << PIN_TFT_BL),
		.mode = GPIO_MODE_OUTPUT,
	};
	if (gpio_config(&out) != ESP_OK) return false;
	gpio_set_level(PIN_PWR_EN, 1); /* peripheral power rail (TFT, SD, CC1101) */
	gpio_set_level(PIN_TFT_BL, 0);
	vTaskDelay(pdMS_TO_TICKS(30));

	s_done = xSemaphoreCreateBinary();
	if (s_done == NULL) return false;

	spi_bus_config_t bus = {
		.mosi_io_num = PIN_TFT_MOSI,
		.miso_io_num = -1,
		.sclk_io_num = PIN_TFT_SCLK,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.max_transfer_sz = SCRATCH_PIXELS * 2,
	};
	if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

	esp_lcd_panel_io_spi_config_t io_cfg = {
		.cs_gpio_num = PIN_TFT_CS,
		.dc_gpio_num = PIN_TFT_DC,
		.spi_mode = 0,
		.pclk_hz = 40 * 1000 * 1000,
		.trans_queue_depth = 2,
		.on_color_trans_done = color_done,
		.user_ctx = NULL,
		.lcd_cmd_bits = 8,
		.lcd_param_bits = 8,
	};
	if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &s_io) != ESP_OK)
		return false;

	esp_lcd_panel_dev_config_t pcfg = {
		.reset_gpio_num = PIN_TFT_RST,
		.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
		.bits_per_pixel = 16,
	};
	if (esp_lcd_new_panel_st7789(s_io, &pcfg, &s_panel) != ESP_OK) return false;
	esp_lcd_panel_reset(s_panel);
	esp_lcd_panel_init(s_panel);
	esp_lcd_panel_invert_color(s_panel, true);
	esp_lcd_panel_swap_xy(s_panel, true);
	esp_lcd_panel_mirror(s_panel, false, true);
	esp_lcd_panel_set_gap(s_panel, 0, 35);
	esp_lcd_panel_disp_on_off(s_panel, true);

	ui_gfx_fill(0, 0, UI_W, UI_H, 0);
	gpio_set_level(PIN_TFT_BL, 1);
	return true;
}

void ui_gfx_blit(int x, int y, int w, int h, const uint16_t *px) {
	if (s_panel == NULL || w <= 0 || h <= 0) return;
	if (x < 0 || y < 0 || x + w > UI_W || y + h > UI_H) return;
	xSemaphoreTake(s_done, 0);
	if (esp_lcd_panel_draw_bitmap(s_panel, x, y, x + w, y + h, px) == ESP_OK)
		xSemaphoreTake(s_done, pdMS_TO_TICKS(200));
}

void ui_gfx_fill(int x, int y, int w, int h, uint16_t color) {
	if (x < 0) {
		w += x;
		x = 0;
	}
	if (y < 0) {
		h += y;
		y = 0;
	}
	if (x + w > UI_W) w = UI_W - x;
	if (y + h > UI_H) h = UI_H - y;
	if (w <= 0 || h <= 0) return;
	int rows = SCRATCH_PIXELS / w;
	if (rows > 16) rows = 16;
	if (rows < 1) rows = 1;
	for (int i = 0; i < w * rows; i++) s_buf[i] = color;
	for (int yy = 0; yy < h; yy += rows) {
		const int ch = (h - yy < rows) ? (h - yy) : rows;
		ui_gfx_blit(x, y + yy, w, ch, s_buf);
	}
}

void ui_gfx_rect(int x, int y, int w, int h, uint16_t color) {
	if (w <= 0 || h <= 0) return;
	ui_gfx_fill(x, y, w, 1, color);
	ui_gfx_fill(x, y + h - 1, w, 1, color);
	ui_gfx_fill(x, y, 1, h, color);
	ui_gfx_fill(x + w - 1, y, 1, h, color);
}

int ui_gfx_text_w(const char *s, int scale) { return (int)strlen(s) * 6 * scale; }

void ui_gfx_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale) {
	if (scale < 1) scale = 1;
	if (scale > 2) scale = 2;
	if (x < 0 || y < 0 || y + 8 * scale > UI_H) return;
	int len = (int)strlen(s);
	const int max_screen = (UI_W - x) / (6 * scale);
	const int max_buf = SCRATCH_PIXELS / (48 * scale * scale);
	if (len > max_screen) len = max_screen;
	if (len > max_buf) len = max_buf;
	if (len <= 0) return;
	const int w = len * 6 * scale, h = 8 * scale;
	for (int i = 0; i < w * h; i++) s_buf[i] = bg;
	for (int ci = 0; ci < len; ci++) {
		unsigned char c = (unsigned char)s[ci];
		if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 32);
		if (c < 32 || c > 126) c = '?';
		const uint8_t *g = font5x7[c - 32];
		for (int col = 0; col < 5; col++) {
			const uint8_t bits = g[col];
			for (int row = 0; row < 7; row++) {
				if (!(bits & (1 << row))) continue;
				for (int dy = 0; dy < scale; dy++) {
					const int base = (row * scale + dy) * w + (ci * 6 * scale + col * scale);
					for (int dx = 0; dx < scale; dx++) s_buf[base + dx] = fg;
				}
			}
		}
	}
	ui_gfx_blit(x, y, w, h, s_buf);
}
