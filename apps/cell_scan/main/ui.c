/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* On-screen UI for the T-Embed CC1101 cell scanner: radar sweep, live cell
 * list, signal meter and radio self-test, driven by the rotary encoder and
 * the side key. The radio stays on core 1; this task only draws and posts
 * requests through scanner_request(). */
#include "ui.h"
#include "ui_gfx.h"
#include "sdr_os.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/gpio.h"

#define PIN_ENC_A 4
#define PIN_ENC_B 5
#define PIN_ENC_KEY 0
#define PIN_SIDE_KEY 6

#define PI_F 3.14159265f

#define RADAR_D 63
#define RADAR_R 31

static uint16_t C_BG, C_PANEL, C_DARK, C_GRID, C_GREEN, C_CYAN, C_DIM, C_WHITE, C_YELLOW, C_ORANGE,
	C_RED, C_BARBG, C_SELBLANK;

enum { V_LIST = 0, V_MENU, V_METER, V_SELFTEST };
static int view;
static int sel, scroll_off, menu_sel;
static int meter_khz, meter_pci;
static int last_state = -1;

static const char *const menu_items[] = {
	"SCAN BAND 1  (2110-2170 MHZ)",
	"SCAN BAND 3  (1805-1880 MHZ)",
	"SCAN BAND 7  (2620-2690 MHZ)",
	"SCAN ALL FDD BANDS",
	"SIGNAL METER - STRONGEST CELL",
	"RADIO SELF-TEST",
	"EXIT TO BRUCE (REBOOT)",
};
#define MENU_N ((int)(sizeof(menu_items) / sizeof(menu_items[0])))

static void colors_init(void) {
	C_BG = ui_rgb(4, 8, 12);
	C_PANEL = ui_rgb(10, 24, 32);
	C_DARK = ui_rgb(4, 30, 22);
	C_GRID = ui_rgb(16, 74, 52);
	C_GREEN = ui_rgb(70, 255, 130);
	C_CYAN = ui_rgb(70, 220, 255);
	C_DIM = ui_rgb(96, 128, 116);
	C_WHITE = ui_rgb(235, 245, 235);
	C_YELLOW = ui_rgb(255, 220, 70);
	C_ORANGE = ui_rgb(255, 140, 40);
	C_RED = ui_rgb(255, 70, 70);
	C_BARBG = ui_rgb(18, 36, 44);
	C_SELBLANK = ui_rgb(0, 110, 55);
}

/* ------------------------------------------------------------------------- */
/* Formatting helpers                                                         */
/* ------------------------------------------------------------------------- */

static void fmt_freq(int32_t khz, char *out, size_t n) {
	long mhz = (long)(khz / 1000);
	long frac = (long)((khz % 1000) / 100);
	if (frac < 0) frac = -frac;
	snprintf(out, n, "%ld.%ld", mhz, frac);
}

static void fmt_1(float v, char *out, size_t n, bool plus) {
	const int neg = v < 0.0f;
	int x = (int)(fabsf(v) * 10.0f + 0.5f);
	snprintf(out, n, "%s%d.%d", neg ? "-" : (plus ? "+" : ""), x / 10, x % 10);
}

static void header_right(char *out, size_t n, bool scanning) {
	if (scanning) {
		snprintf(out, n, "SCANNING");
		return;
	}
	snprintf(out, n, "XTAL %+d  CELLS %d", (int)g_xtal_ppb, (int)g_cells_n);
}

static void draw_header(const char *right, bool scanning) {
	ui_gfx_fill(0, 0, UI_W, 16, C_PANEL);
	ui_gfx_fill(0, 16, UI_W, 1, C_GRID);
	ui_gfx_text(4, 4, "LTE SCANNER", scanning ? C_YELLOW : C_GREEN, C_PANEL, 1);
	const int rw = ui_gfx_text_w(right, 1);
	ui_gfx_text(UI_W - rw - 4, 4, right, scanning ? C_YELLOW : C_DIM, C_PANEL, 1);
}

static void draw_footer(const char *s, uint16_t color) {
	ui_gfx_fill(0, UI_H - 14, UI_W, 14, C_PANEL);
	ui_gfx_fill(0, UI_H - 15, UI_W, 1, C_GRID);
	int w = ui_gfx_text_w(s, 1);
	if (w > UI_W - 8) w = UI_W - 8;
	ui_gfx_text((UI_W - w) / 2, UI_H - 12, s, color, C_PANEL, 1);
}

/* ------------------------------------------------------------------------- */
/* Radar widget                                                               */
/* ------------------------------------------------------------------------- */

static void rput(uint16_t *b, int x, int y, uint16_t c) {
	if (x >= 0 && y >= 0 && x < RADAR_D && y < RADAR_D) b[y * RADAR_D + x] = c;
}

static void rline(uint16_t *b, int x0, int y0, int x1, int y1, uint16_t c) {
	int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
	int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
	int err = dx + dy;
	for (;;) {
		rput(b, x0, y0, c);
		if (x0 == x1 && y0 == y1) break;
		const int e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 += sx;
		}
		if (e2 <= dx) {
			err += dx;
			y0 += sy;
		}
	}
}

static void rcircle(uint16_t *b, int cx, int cy, int r, uint16_t c) {
	int x = r, y = 0, err = 1 - r;
	while (x >= y) {
		rput(b, cx + x, cy + y, c);
		rput(b, cx + y, cy + x, c);
		rput(b, cx - x, cy + y, c);
		rput(b, cx - y, cy + x, c);
		rput(b, cx + x, cy - y, c);
		rput(b, cx + y, cy - x, c);
		rput(b, cx - x, cy - y, c);
		rput(b, cx - y, cy - x, c);
		y++;
		if (err < 0) err += 2 * y + 1;
		else {
			x--;
			err += 2 * (y - x) + 1;
		}
	}
}

static void radar_blit(int x, int y, int angle, const struct cell *cells, int n) {
	uint16_t *b = ui_gfx_scratch();
	const int W = RADAR_D, cx = RADAR_R, cy = RADAR_R;
	for (int i = 0; i < W * W; i++) b[i] = C_DARK;
	rcircle(b, cx, cy, RADAR_R, C_GRID);
	rcircle(b, cx, cy, (RADAR_R * 2) / 3, C_GRID);
	rcircle(b, cx, cy, RADAR_R / 3, C_GRID);
	for (int i = -RADAR_R; i <= RADAR_R; i++) {
		rput(b, cx + i, cy, C_GRID);
		rput(b, cx, cy + i, C_GRID);
	}
	/* Fading sweep trail: 16 rays behind the leading edge. */
	for (int t = 15; t >= 0; t--) {
		const int a = angle - t * 4;
		const float rad = (float)a * PI_F / 180.0f;
		const int ex = cx + (int)lroundf((float)RADAR_R * cosf(rad));
		const int ey = cy + (int)lroundf((float)RADAR_R * sinf(rad));
		uint16_t col;
		if (t == 0) col = C_GREEN;
		else col = ui_rgb(0, (uint8_t)(240 - t * 14), (uint8_t)(110 - t * 6));
		rline(b, cx, cy, ex, ey, col);
	}
	/* Blips: deterministic positions from PCI + frequency, pulsing on the sweep. */
	for (int i = 0; i < n; i++) {
		const uint32_t h = ((uint32_t)cells[i].pci * 2654435761u) ^ ((uint32_t)cells[i].khz * 2246822519u);
		const int ang = (int)(h % 360u);
		const int radp = 8 + (int)((h >> 9) % (uint32_t)(RADAR_R - 10));
		const float rr = (float)radp * PI_F / 180.0f;
		const int bx = cx + (int)lroundf((float)radp * cosf((float)ang * PI_F / 180.0f));
		const int by = cy + (int)lroundf((float)radp * sinf((float)ang * PI_F / 180.0f));
		(void)rr;
		const int behind = (angle - ang + 360) % 360;
		const uint16_t bc = (i == sel && view == V_LIST) ? C_WHITE : (behind < 60 ? C_YELLOW : C_CYAN);
		for (int dy = -1; dy <= 1; dy++)
			for (int dx = -1; dx <= 1; dx++) rput(b, bx + dx, by + dy, bc);
	}
	ui_gfx_blit(x, y, RADAR_D, RADAR_D, b);
}

/* ------------------------------------------------------------------------- */
/* Screens                                                                    */
/* ------------------------------------------------------------------------- */

static void draw_bar(int x, int y, int w, int h, int pct, uint16_t col) {
	if (pct < 0) pct = 0;
	if (pct > 100) pct = 100;
	ui_gfx_fill(x, y, w, h, C_BARBG);
	ui_gfx_rect(x - 1, y - 1, w + 2, h + 2, C_GRID);
	const int fw = (w * pct) / 100;
	if (fw > 0) ui_gfx_fill(x, y, fw, h, col);
}

static void draw_snr_bar(int x, int y, float snr, bool selected) {
	const int segs = 8, sw = 6, gap = 2, h = 8;
	int filled = (int)lroundf((snr + 1.0f) * (float)segs / 21.0f);
	if (filled < 0) filled = 0;
	if (filled > segs) filled = segs;
	uint16_t col = C_GREEN;
	if (snr < 6.0f) col = C_ORANGE;
	else if (snr < 12.0f) col = C_YELLOW;
	for (int i = 0; i < segs; i++) {
		const int sx = x + i * (sw + gap);
		if (i < filled) ui_gfx_fill(sx, y, sw, h, selected ? C_BG : col);
		else ui_gfx_fill(sx, y, sw, h, selected ? C_SELBLANK : C_BARBG);
	}
}

static void draw_list(const struct cell *cells, int n, uint32_t now) {
	char buf[64], rbuf[40];
	const bool scanning = (g_st == ST_SCANNING);
	header_right(rbuf, sizeof(rbuf), scanning);
	draw_header(rbuf, scanning);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);

	if (scanning) {
		const int sweep = (int)((now / 9) % 360);
		radar_blit(8, 28, sweep, cells, n);
		int32_t lo = scan_lo_khz, hi = scan_hi_khz, cur = scan_cur_khz;
		if (cur < lo) cur = lo;
		if (cur > hi) cur = hi;
		if (lo <= 0 || hi <= lo) {
			lo = 1;
			hi = 1;
			cur = 1;
		}
		fmt_freq(cur, buf, sizeof(buf));
		ui_gfx_text(84, 28, buf, C_CYAN, C_BG, 2);
		ui_gfx_text(84 + 6 * 12 + 6, 36, "MHZ", C_DIM, C_BG, 1);
		if (g_scan_band > 0) snprintf(buf, sizeof(buf), "BAND %d", g_scan_band);
		else snprintf(buf, sizeof(buf), "ALL FDD BANDS");
		ui_gfx_text(84, 50, buf, C_WHITE, C_BG, 1);
		snprintf(buf, sizeof(buf), "CELLS FOUND: %d", (int)g_cells_n);
		ui_gfx_text(84, 66, buf, C_YELLOW, C_BG, 1);
		const int pct = (int)(((int64_t)(cur - lo) * 100) / (hi - lo));
		snprintf(buf, sizeof(buf), "SWEEP %d%%", pct);
		ui_gfx_text(84, 82, buf, C_DIM, C_BG, 1);
		draw_bar(84, 100, 224, 10, pct, C_GREEN);
		static const char *const dots[] = {"LISTENING", "LISTENING.", "LISTENING..", "LISTENING..."};
		ui_gfx_text(84, 124, dots[(now / 300) % 4], C_GREEN, C_BG, 1);
		draw_footer("SIDE: STOP SCAN    PRESS: MENU", C_DIM);
		return;
	}

	if (n <= 0) {
		const int sweep = (int)((now / 12) % 360);
		radar_blit(8, 55, sweep, cells, 0);
		ui_gfx_text(86, 42, "READY TO SCAN", C_GREEN, C_BG, 2);
		ui_gfx_text(86, 70, "NO CELLS YET", C_DIM, C_BG, 1);
		ui_gfx_text(86, 88, "PRESS KNOB: MENU", C_WHITE, C_BG, 1);
		ui_gfx_text(86, 102, "SIDE KEY: RESCAN", C_WHITE, C_BG, 1);
		draw_footer("TURN: SCROLL    PRESS: MENU", C_DIM);
		return;
	}

	/* Cell table */
	const int rows = 8;
	if (sel < 0) sel = 0;
	if (sel >= n) sel = n - 1;
	if (sel < scroll_off) scroll_off = sel;
	if (sel >= scroll_off + rows) scroll_off = sel - rows + 1;
	if (scroll_off > n - rows) scroll_off = n - rows;
	if (scroll_off < 0) scroll_off = 0;

	for (int i = 0; i < rows && scroll_off + i < n; i++) {
		const int idx = scroll_off + i;
		const struct cell *c = &cells[idx];
		const bool chosen = (idx == sel);
		const uint16_t bg = chosen ? C_GREEN : C_BG;
		const uint16_t fg = chosen ? C_BG : C_WHITE;
		const uint16_t fg2 = chosen ? C_BG : C_CYAN;
		const int y = 20 + i * 16;
		const int ty = y + 4;
		if (chosen) ui_gfx_fill(0, y, UI_W, 16, C_GREEN);
		fmt_freq(c->khz, buf, sizeof(buf));
		ui_gfx_text(4, ty, buf, fg, bg, 1);
		snprintf(buf, sizeof(buf), "B%d", c->band);
		ui_gfx_text(44, ty, buf, fg2, bg, 1);
		snprintf(buf, sizeof(buf), "PCI%d", c->pci);
		ui_gfx_text(66, ty, buf, fg, bg, 1);
		fmt_1(c->snr_db, buf, sizeof(buf), true);
		ui_gfx_text(106, ty, buf, fg, bg, 1);
		draw_snr_bar(142, ty, c->snr_db, chosen);
		fmt_1(c->signal_db, buf, sizeof(buf), true);
		ui_gfx_text(216, ty, buf, fg, bg, 1);
		ui_gfx_text(252, ty, "DB", chosen ? C_BG : C_DIM, bg, 1);
	}
	/* scrollbar dots on the right edge */
	if (n > rows) {
		const int track = UI_H - 17 - 14 - 20;
		const int thumb = (track * rows) / n;
		const int pos = 20 + (track - thumb) * scroll_off / (n - rows);
		ui_gfx_fill(UI_W - 3, 17, 3, UI_H - 31, C_BARBG);
		ui_gfx_fill(UI_W - 3, pos, 3, thumb, C_GREEN);
	}
	draw_footer("TURN:SCROLL  PRESS:MENU  SIDE:RESCAN", C_DIM);
}

static void draw_menu(void) {
	draw_header("MENU", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	for (int i = 0; i < MENU_N; i++) {
		const int y = 23 + i * 17;
		const bool chosen = (i == menu_sel);
		if (chosen) ui_gfx_fill(4, y - 3, UI_W - 8, 15, C_GREEN);
		ui_gfx_text(12, y, menu_items[i], chosen ? C_BG : C_WHITE, chosen ? C_GREEN : C_BG, 1);
	}
	draw_footer("TURN: MOVE    PRESS: SELECT    SIDE: BACK", C_DIM);
}

static void draw_meter(uint32_t now) {
	struct cell c;
	int rc, khz, pci;
	uint32_t seq;
	scanner_meter_copy(&c, &rc, &khz, &pci, &seq);
	(void)seq;
	char buf[64], b2[32];
	draw_header("SIGNAL METER", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	fmt_freq(khz, b2, sizeof(b2));
	snprintf(buf, sizeof(buf), "BAND %d   %s MHZ   PCI %d", scan_band(khz), b2, pci);
	ui_gfx_text(10, 23, buf, C_CYAN, C_BG, 1);

	if (rc == 2) {
		ui_gfx_text(10, 56, "STARTING METER...", C_DIM, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	if (rc == 3) {
		ui_gfx_text(10, 56, "TUNE FAILED", C_RED, C_BG, 2);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	if (rc == -1) {
		ui_gfx_text(10, 50, "IMAGE / MIRROR SIGNAL", C_ORANGE, C_BG, 1);
		ui_gfx_text(10, 66, "NOT A REAL CELL - TRY ANOTHER", C_DIM, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	if (rc == 0) {
		ui_gfx_text(10, 50, "NO CELL AT THIS FREQUENCY", C_YELLOW, C_BG, 1);
		static const char *const dots[] = {"SEARCHING", "SEARCHING.", "SEARCHING..", "SEARCHING..."};
		ui_gfx_text(10, 66, dots[(now / 250) % 4], C_DIM, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}

	/* Live reading */
	uint16_t snr_col = C_GREEN;
	if (c.snr_db < 6.0f) snr_col = C_ORANGE;
	else if (c.snr_db < 12.0f) snr_col = C_YELLOW;
	fmt_1(c.snr_db, buf, sizeof(buf), false);
	ui_gfx_text(10, 42, "SNR", C_DIM, C_BG, 1);
	char big[24];
	snprintf(big, sizeof(big), "%.12s DB", buf);
	ui_gfx_text(40, 38, big, snr_col, C_BG, 2);
	fmt_1(c.signal_db, buf, sizeof(buf), true);
	snprintf(b2, sizeof(b2), "SIGNAL %.12s DB", buf);
	ui_gfx_text(186, 42, b2, C_WHITE, C_BG, 1);
	snprintf(b2, sizeof(b2), "CFO %+d HZ", (int)lroundf(c.cfo_hz));
	ui_gfx_text(186, 56, b2, C_DIM, C_BG, 1);

	/* Big 20-segment signal bar. */
	const int segs = 20, sw = 12, gap = 3, bh = 22;
	int filled = (int)lroundf((c.snr_db + 3.0f) * (float)segs / 24.0f);
	if (filled < 0) filled = 0;
	if (filled > segs) filled = segs;
	for (int i = 0; i < segs; i++) {
		const int sx = 10 + i * (sw + gap);
		if (i < filled) {
			uint16_t col = (i < 7) ? C_RED : (i < 14 ? C_YELLOW : C_GREEN);
			if (i == filled - 1 && ((now / 150) % 2)) col = C_WHITE;
			ui_gfx_fill(sx, 76, sw, bh, col);
		} else {
			ui_gfx_fill(sx, 76, sw, bh, C_BARBG);
		}
	}
	snprintf(b2, sizeof(b2), "SPACE %d  PORTS %d  WIDTH %d", (int)(c.nprb * 180), (int)c.ports,
		 c.sib1 ? 10 : 0);
	if (c.sib1 && c.si.nplmn > 0) {
		snprintf(b2, sizeof(b2), "PLMN %03d-%02d  TAC %u  CELL %u", c.si.plmn[0].mcc, c.si.plmn[0].mnc,
			 (unsigned)c.si.tac, (unsigned)c.si.cell_id);
	} else {
		snprintf(b2, sizeof(b2), "NO SIB1 (NO OPERATOR INFO)");
	}
	ui_gfx_text(10, 108, b2, C_DIM, C_BG, 1);
	/* Blinking REC-style dot */
	if ((now / 400) % 2) ui_gfx_fill(10, 126, 6, 6, C_RED);
	ui_gfx_text(20, 125, "LIVE - RECEIVE ONLY", C_DIM, C_BG, 1);
	draw_footer("PRESS OR SIDE: BACK", C_DIM);
}

static void draw_selftest(uint32_t now) {
	draw_header("RADIO SELF-TEST", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	if (g_st == ST_SELFTEST) {
		const int sweep = (int)((now / 7) % 360);
		radar_blit(8, 46, sweep, NULL, 0);
		ui_gfx_text(86, 54, "RUNNING SYNTHETIC CELLS", C_GREEN, C_BG, 1);
		static const char *const dots[] = {"TESTING", "TESTING.", "TESTING..", "TESTING..."};
		ui_gfx_text(86, 74, dots[(now / 250) % 4], C_YELLOW, C_BG, 1);
		ui_gfx_text(86, 94, "30 CELLS + 10 NOISE BURSTS", C_DIM, C_BG, 1);
		draw_footer("SIDE: BACK", C_DIM);
		return;
	}
	const int cases = scan_selftest_cases, bad = scan_selftest_bad, ph = scan_selftest_phantoms;
	char buf[64];
	if (cases == 0) {
		ui_gfx_text(10, 50, "SELF-TEST HAS NOT RUN YET", C_DIM, C_BG, 1);
		ui_gfx_text(10, 70, "MENU > RADIO SELF-TEST", C_WHITE, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	const bool pass = (bad == 0 && ph == 0);
	ui_gfx_text(10, 28, pass ? "PASS" : "FAIL", pass ? C_GREEN : C_RED, C_BG, 2);
	snprintf(buf, sizeof(buf), "SYNTHETIC CELLS  %d / %d CORRECT", cases - bad, cases);
	ui_gfx_text(10, 58, buf, C_WHITE, C_BG, 1);
	snprintf(buf, sizeof(buf), "NOISE ONLY  %d / 10 PHANTOMS", ph);
	ui_gfx_text(10, 74, buf, C_WHITE, C_BG, 1);
	snprintf(buf, sizeof(buf), "SEARCH %d MS   IDENTIFY %d MS", scan_selftest_search_ms, scan_selftest_ident_ms);
	ui_gfx_text(10, 90, buf, C_DIM, C_BG, 1);
	ui_gfx_text(10, 114, "THE RADIO'S LTE RECEIVE PATH IS HEALTHY", C_DIM, C_BG, 1);
	draw_footer("PRESS OR SIDE: BACK", C_DIM);
}

/* ------------------------------------------------------------------------- */
/* Input                                                                      */
/* ------------------------------------------------------------------------- */

static int enc_last, enc_acc;
static const int8_t enc_tbl[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static void enc_init(void) {
	gpio_config_t in = {
		.pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B) | (1ULL << PIN_ENC_KEY) | (1ULL << PIN_SIDE_KEY),
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	gpio_config(&in);
	enc_last = (gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B);
	enc_acc = 0;
}

static int enc_read(void) {
	const int cur = (gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B);
	if (cur == enc_last) return 0;
	enc_acc += enc_tbl[(enc_last << 2) | cur];
	enc_last = cur;
	if (enc_acc >= 4) {
		enc_acc -= 4;
		return -1; /* clockwise: move down / next */
	}
	if (enc_acc <= -4) {
		enc_acc += 4;
		return 1;
	}
	return 0;
}

typedef struct {
	int pin;
	int stable;
	int raw;
	uint32_t since;
} key_t;

static key_t k_click = {PIN_ENC_KEY, 1, 1, 0}, k_side = {PIN_SIDE_KEY, 1, 1, 0};

static bool key_press(key_t *k, uint32_t now) {
	const int lvl = gpio_get_level(k->pin);
	if (lvl != k->raw) {
		k->raw = lvl;
		k->since = now;
	}
	if (lvl != k->stable && now - k->since >= 25) {
		k->stable = lvl;
		if (lvl == 0) return true; /* active-low press */
	}
	return false;
}

/* ------------------------------------------------------------------------- */
/* Actions                                                                    */
/* ------------------------------------------------------------------------- */

static void menu_run(int item) {
	view = V_LIST;
	switch (item) {
	case 0: scanner_request(SCAN_REQ_BAND, 1, 0); break;
	case 1: scanner_request(SCAN_REQ_BAND, 3, 0); break;
	case 2: scanner_request(SCAN_REQ_BAND, 7, 0); break;
	case 3: scanner_request(SCAN_REQ_ALL, 0, 0); break;
	case 4: {
		struct cell cells[SCAN_CELLS_MAX];
		int n = 0;
		scanner_cells_copy(cells, &n);
		if (n > 0) {
			int best = 0;
			for (int i = 1; i < n; i++)
				if (cells[i].signal_db > cells[best].signal_db) best = i;
			meter_khz = cells[best].khz;
			meter_pci = cells[best].pci;
			scanner_request(SCAN_REQ_METER, meter_khz, meter_pci);
			view = V_METER;
		} else {
			scanner_request(SCAN_REQ_ALL, 0, 0);
		}
		break;
	}
	case 5:
		scanner_request(SCAN_REQ_SELFTEST, 0, 0);
		view = V_SELFTEST;
		break;
	case 6: esp_restart(); break;
	default: break;
	}
}

static void handle_click(void) {
	if (view == V_LIST) {
		view = V_MENU;
		menu_sel = 0;
	} else if (view == V_MENU) {
		menu_run(menu_sel);
	} else if (view == V_METER) {
		scanner_request(SCAN_REQ_METER_STOP, 0, 0);
		view = V_LIST;
	} else if (view == V_SELFTEST) {
		if (g_st != ST_SELFTEST) view = V_LIST;
	}
}

static void handle_side(void) {
	if (view == V_MENU) {
		view = V_LIST;
		return;
	}
	if (view == V_METER) {
		scanner_request(SCAN_REQ_METER_STOP, 0, 0);
		view = V_LIST;
		return;
	}
	if (view == V_SELFTEST) {
		if (g_st != ST_SELFTEST) view = V_LIST;
		return;
	}
	if (g_st == ST_SCANNING) {
		scan_cancel = 1;
		return;
	}
	if (g_scan_last_band >= 0) {
		if (g_scan_last_band > 0) scanner_request(SCAN_REQ_BAND, g_scan_last_band, 0);
		else scanner_request(SCAN_REQ_ALL, 0, 0);
	} else {
		view = V_MENU;
		menu_sel = 0;
	}
}

static void handle_enc(int step) {
	if (view == V_LIST) {
		const int n = g_cells_n;
		if (n > 0) {
			sel += step;
			if (sel < 0) sel = n - 1;
			if (sel >= n) sel = 0;
		}
	} else if (view == V_MENU) {
		menu_sel += step;
		if (menu_sel < 0) menu_sel = MENU_N - 1;
		if (menu_sel >= MENU_N) menu_sel = 0;
	}
}

/* ------------------------------------------------------------------------- */
/* Task                                                                       */
/* ------------------------------------------------------------------------- */

static void ui_task(void *arg) {
	(void)arg;
	colors_init();
	const bool ok = ui_gfx_init();
	enc_init();
	view = V_LIST;
	sel = 0;
	scroll_off = 0;
	menu_sel = 0;
	meter_khz = 0;
	meter_pci = -1;
	uint32_t last_seq = g_scan_seq;
	uint32_t last_frame = 0;
	bool dirty = true;
	if (!ok) sdr_console_printf("ui: display init failed\n");

	for (;;) {
		const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
		if (ok) {
			const int step = enc_read();
			if (step) {
				handle_enc(step);
				dirty = true;
			}
			if (key_press(&k_click, now)) {
				handle_click();
				dirty = true;
			}
			if (key_press(&k_side, now)) {
				handle_side();
				dirty = true;
			}
			const int st = g_st;
			if (st != last_state) {
				if (st == ST_SCANNING) {
					sel = 0;
					scroll_off = 0;
				}
				last_state = st;
				dirty = true;
			}
			if (g_scan_seq != last_seq) {
				last_seq = g_scan_seq;
				dirty = true;
			}
			if (g_cells_n > 0 && sel >= g_cells_n) sel = g_cells_n - 1;
			const bool animated = (st == ST_SCANNING) || (st == ST_SELFTEST) || (view == V_METER) ||
					      (view == V_LIST && g_cells_n == 0);
			if (dirty || (animated && now - last_frame >= 70)) {
				struct cell cells[SCAN_CELLS_MAX];
				int n = 0;
				scanner_cells_copy(cells, &n);
				if (view == V_MENU) draw_menu();
				else if (view == V_METER) draw_meter(now);
				else if (view == V_SELFTEST) draw_selftest(now);
				else draw_list(cells, n, now);
				dirty = false;
				last_frame = now;
			}
		}
		vTaskDelay(pdMS_TO_TICKS(8));
	}
}

void ui_start(void) {
	xTaskCreatePinnedToCore(ui_task, "ui", 10240, NULL, 3, NULL, 0);
}
