/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* On-screen UI for the T-Embed CC1101 cell scanner: cell list, live scan
 * progress, cell details, custom range scan, lock/signal meter, crystal
 * calibration, radio self-test, diagnostics and info. Driven by the rotary
 * encoder (GPIO 4/5, press GPIO 0) and the side key (GPIO 6). The radio/scan
 * task runs on core 1; this task runs on core 0 and posts requests through
 * scanner_request().
 *
 * No animated graphics: the screen is redrawn only on input/state changes, and
 * while scanning or metering only the changing values are repainted in place.
 * This avoids the flashing a full-frame sweep animation caused on the panel. */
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
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "driver/gpio.h"

#define PIN_ENC_A 4
#define PIN_ENC_B 5
#define PIN_ENC_KEY 0
#define PIN_SIDE_KEY 6

#define SCAN_REDRAW_MS 250
#define METER_REDRAW_MS 250
#define MENU_ROWS 7
#define FREQ_MIN_KHZ 1840000
#define FREQ_MAX_KHZ 2780000

static uint16_t C_BG, C_PANEL, C_GRID, C_GREEN, C_CYAN, C_DIM, C_WHITE, C_YELLOW, C_ORANGE,
	C_RED, C_BARBG, C_SELBLANK;

enum { V_LIST = 0, V_MENU, V_METER, V_SELFTEST, V_DETAIL, V_RANGE, V_LOCK, V_XTAL, V_INFO };
static int view;
static int sel, scroll_off, menu_sel, menu_top;
static int meter_khz, meter_pci;
static bool meter_pending;
static uint32_t meter_pending_seq;
static int last_state = -1;
static int xtal_sel;

/* UI task's own copy of the last scan's cells (kept off the task stack). */
static struct cell ui_cells[SCAN_CELLS_MAX];
static int ui_n;
static struct cell detail_cell;
static bool detail_valid;

/* Frequency digit editors: 5 digits = thousands, hundreds, tens, ones, tenths
 * of MHz (0.1 MHz raster). Buttons follow the digits. */
static uint8_t range_lo[5], range_hi[5];
static int range_cur;
static char range_err[48];
static uint8_t lock_d[5];
static int lock_cur;
static char lock_err[48];

static char footer_toast[40];
static uint32_t toast_until;

enum {
	M_DETAIL = 0, M_BAND1, M_BAND3, M_BAND7, M_ALL, M_RANGE, M_METER, M_LOCK, M_XTAL,
	M_SELFTEST, M_DIAG, M_INFO, M_PRINT, M_EXIT, M_N
};

static const char *const menu_items[M_N] = {
	"CELL DETAILS (SELECTED CELL)",
	"SCAN BAND 1  (2110-2170 MHZ)",
	"SCAN BAND 3  (1840-1880 MHZ)",
	"SCAN BAND 7  (2620-2690 MHZ)",
	"SCAN ALL FDD BANDS",
	"SCAN CUSTOM RANGE...",
	"SIGNAL METER (SELECTED CELL)",
	"LOCK FREQUENCY...",
	"CRYSTAL CALIBRATION...",
	"RADIO SELF-TEST",
	"DIAGNOSE POINT (USB LOG)",
	"RADIO INFO",
	"PRINT LAST SCAN TO USB",
	"EXIT TO BRUCE (REBOOT)",
};

static void colors_init(void) {
	C_BG = ui_rgb(4, 8, 12);
	C_PANEL = ui_rgb(10, 24, 32);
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

static void reload_cells(void) { scanner_cells_copy(ui_cells, &ui_n); }

static void set_toast(const char *s, uint32_t now) {
	strncpy(footer_toast, s, sizeof(footer_toast) - 1);
	footer_toast[sizeof(footer_toast) - 1] = 0;
	toast_until = now + 2500;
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

/* Pad a string with spaces to a fixed width so repainting in place leaves no
 * stale characters behind (buf must have room for width + 1). */
static void pad_str(char *s, int width) {
	int len = (int)strlen(s);
	while (len < width) s[len++] = ' ';
	s[len] = 0;
}

static void plmns_str(const struct cell *c, char *out, size_t n) {
	size_t used = 0;
	bool more = false;
	int shown = 0;
	out[0] = 0;
	for (int i = 0; i < c->si.nplmn; i++) {
		char one[40];
		if (c->si.plmn[i].mnc_digits >= 3)
			snprintf(one, sizeof(one), "%03d-%03d", c->si.plmn[i].mcc, c->si.plmn[i].mnc);
		else
			snprintf(one, sizeof(one), "%03d-%02d", c->si.plmn[i].mcc, c->si.plmn[i].mnc);
		const size_t len = strlen(one);
		const size_t need = len + (shown ? 1 : 0);
		if (used + need + 2 > n) {
			more = true;
			break;
		}
		if (shown) out[used++] = ' ';
		memcpy(out + used, one, len + 1);
		used += len;
		shown++;
	}
	if (more && used + 2 <= n) {
		out[used++] = '+';
		out[used] = 0;
	}
}

static int32_t digits_to_khz(const uint8_t d[5]) {
	const int v = d[0] * 10000 + d[1] * 1000 + d[2] * 100 + d[3] * 10 + d[4];
	return (int32_t)v * 100;
}

static void khz_to_digits(int32_t khz, uint8_t d[5]) {
	int v = (int)(khz / 100);
	d[0] = (uint8_t)((v / 10000) % 10);
	d[1] = (uint8_t)((v / 1000) % 10);
	d[2] = (uint8_t)((v / 100) % 10);
	d[3] = (uint8_t)((v / 10) % 10);
	d[4] = (uint8_t)(v % 10);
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
	int rx = UI_W - rw - 4;
	if (rx < 80) rx = 80;
	ui_gfx_text(rx, 4, right, scanning ? C_YELLOW : C_DIM, C_PANEL, 1);
}

static void draw_footer(const char *s, uint16_t color) {
	ui_gfx_fill(0, UI_H - 14, UI_W, 14, C_PANEL);
	ui_gfx_fill(0, UI_H - 15, UI_W, 1, C_GRID);
	int w = ui_gfx_text_w(s, 1);
	if (w > UI_W - 8) w = UI_W - 8;
	ui_gfx_text((UI_W - w) / 2, UI_H - 12, s, color, C_PANEL, 1);
}

static void draw_centered(int y, const char *s, uint16_t fg, int scale) {
	int w = ui_gfx_text_w(s, scale);
	if (w > UI_W) w = UI_W;
	int x = (UI_W - w) / 2;
	if (x < 0) x = 0;
	ui_gfx_text(x, y, s, fg, C_BG, scale);
}

static void draw_option(int y, const char *label, bool chosen) {
	if (chosen) ui_gfx_fill(4, y - 3, UI_W - 8, 15, C_GREEN);
	ui_gfx_text(12, y, label, chosen ? C_BG : C_WHITE, chosen ? C_GREEN : C_BG, 1);
}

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

static void draw_digits(const uint8_t d[5], int active, int x, int y) {
	char s[7];
	s[0] = (char)('0' + d[0]);
	s[1] = (char)('0' + d[1]);
	s[2] = (char)('0' + d[2]);
	s[3] = (char)('0' + d[3]);
	s[4] = '.';
	s[5] = (char)('0' + d[4]);
	s[6] = 0;
	ui_gfx_text(x, y, s, C_CYAN, C_BG, 2);
	if (active >= 0 && active < 5) {
		static const int map[5] = {0, 1, 2, 3, 5};
		char c[2] = {s[map[active]], 0};
		ui_gfx_text(x + map[active] * 12, y, c, C_BG, C_GREEN, 2);
	}
}

/* ------------------------------------------------------------------------- */
/* List / scan screens                                                        */
/* ------------------------------------------------------------------------- */

/* Repaint only the parts that change during a scan (no full-screen clear). */
static void draw_scan_progress(void) {
	if (view != V_LIST || g_st != ST_SCANNING) return;
	int32_t lo = scan_lo_khz, hi = scan_hi_khz, cur = scan_cur_khz;
	int pct = 0;
	char buf[32];
	if (lo > 0 && hi >= lo) {
		if (cur < lo) cur = lo;
		if (cur > hi) cur = hi;
		if (hi > lo) pct = (int)(((int64_t)(cur - lo) * 100) / (hi - lo));
		else pct = 100;
		fmt_freq(cur, buf, sizeof(buf));
		ui_gfx_text(16, 38, buf, C_CYAN, C_BG, 2);
	} else {
		ui_gfx_text(16, 38, "----.-", C_DIM, C_BG, 2);
	}
	if (pct < 0) pct = 0;
	if (pct > 100) pct = 100;
	snprintf(buf, sizeof(buf), "CELLS FOUND: %-3d", (int)g_cells_n);
	ui_gfx_text(16, 66, buf, C_YELLOW, C_BG, 1);
	snprintf(buf, sizeof(buf), "SWEEP %3d%%", pct);
	ui_gfx_text(16, 82, buf, C_DIM, C_BG, 1);
	draw_bar(16, 102, 288, 12, pct, C_GREEN);
}

static void draw_list(uint32_t now) {
	reload_cells();
	const int n = ui_n;
	char buf[96], rbuf[40];
	const bool scanning = (g_st == ST_SCANNING);
	header_right(rbuf, sizeof(rbuf), scanning);
	draw_header(rbuf, scanning);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);

	if (scanning) {
		if (g_scan_diag) snprintf(buf, sizeof(buf), "DIAGNOSTIC POINT");
		else if (g_scan_band > 0) snprintf(buf, sizeof(buf), "BAND %d", (int)g_scan_band);
		else if (g_scan_band < 0) snprintf(buf, sizeof(buf), "CUSTOM RANGE");
		else snprintf(buf, sizeof(buf), "ALL FDD BANDS");
		ui_gfx_text(16, 24, buf, C_WHITE, C_BG, 1);
		ui_gfx_text(96, 46, "MHZ", C_DIM, C_BG, 1);
		ui_gfx_text(16, 124, "RECEIVE ONLY - LISTENING", C_GREEN, C_BG, 1);
		if (g_scan_diag) draw_footer("SIDE: STOP SCAN   LOG: USB SERIAL", C_DIM);
		else draw_footer("SIDE: STOP SCAN", C_DIM);
		draw_scan_progress();
		return;
	}

	if (n <= 0) {
		draw_centered(46, "READY TO SCAN", C_GREEN, 2);
		draw_centered(74, "NO CELLS YET", C_DIM, 1);
		draw_centered(94, "PRESS KNOB: MENU", C_WHITE, 1);
		draw_centered(108, "SIDE KEY: RESCAN", C_WHITE, 1);
		if (toast_until) draw_footer(footer_toast, C_GREEN);
		else draw_footer("TURN: SCROLL    PRESS: MENU", C_DIM);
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
		const struct cell *c = &ui_cells[idx];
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
	if (n > rows) {
		const int track = UI_H - 17 - 14 - 20;
		const int thumb = (track * rows) / n;
		const int pos = 20 + (track - thumb) * scroll_off / (n - rows);
		ui_gfx_fill(UI_W - 3, 17, 3, UI_H - 31, C_BARBG);
		ui_gfx_fill(UI_W - 3, pos, 3, thumb, C_GREEN);
	}
	if (toast_until) draw_footer(footer_toast, C_GREEN);
	else draw_footer("TURN:SCROLL  PRESS:MENU  SIDE:RESCAN", C_DIM);
}

static void draw_menu(void) {
	if (menu_sel < 0) menu_sel = 0;
	if (menu_sel >= M_N) menu_sel = M_N - 1;
	if (menu_sel < menu_top) menu_top = menu_sel;
	if (menu_sel >= menu_top + MENU_ROWS) menu_top = menu_sel - MENU_ROWS + 1;
	if (menu_top > M_N - MENU_ROWS) menu_top = M_N - MENU_ROWS;
	if (menu_top < 0) menu_top = 0;

	draw_header("MENU", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	for (int r = 0; r < MENU_ROWS && menu_top + r < M_N; r++) {
		const int i = menu_top + r;
		draw_option(23 + r * 17, menu_items[i], i == menu_sel);
	}
	if (M_N > MENU_ROWS) {
		const int track = UI_H - 17 - 14 - 20;
		const int thumb = (track * MENU_ROWS) / M_N;
		const int pos = 20 + (track - thumb) * menu_top / (M_N - MENU_ROWS);
		ui_gfx_fill(UI_W - 3, 17, 3, UI_H - 31, C_BARBG);
		ui_gfx_fill(UI_W - 3, pos, 3, thumb, C_GREEN);
	}
	draw_footer("TURN: MOVE    PRESS: SELECT    SIDE: BACK", C_DIM);
}

/* ------------------------------------------------------------------------- */
/* Cell details                                                               */
/* ------------------------------------------------------------------------- */

static void draw_detail(void) {
	draw_header("CELL DETAILS", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	if (!detail_valid) {
		draw_centered(60, "NO CELL SELECTED", C_YELLOW, 1);
		draw_centered(80, "RUN A SCAN FIRST", C_DIM, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	const struct cell *c = &detail_cell;
	char buf[128], b2[32], width[24] = "-", ports[4] = "-";
	if (c->nprb) {
		if (c->nprb == 6) snprintf(width, sizeof(width), "1.4 MHZ");
		else snprintf(width, sizeof(width), "%g MHZ", c->nprb / 5.0);
		snprintf(ports, sizeof(ports), "%d", c->ports);
	}
	fmt_freq(c->khz, b2, sizeof(b2));
	snprintf(buf, sizeof(buf), "%.12s MHZ  BAND %d  PCI %d", b2, c->band, c->pci);
	ui_gfx_text(6, 21, buf, C_CYAN, C_BG, 1);

	const char *type = c->layout >= CS_TDD_NORMAL ? "TDD" : "FDD";
	const char *cp = (c->layout % 2) ? "EXT" : "NORMAL";
	snprintf(buf, sizeof(buf), "%s %s CP   %.12s   %.3s PORTS", type, cp, width, ports);
	ui_gfx_text(6, 34, buf, C_WHITE, C_BG, 1);

	fmt_1(c->signal_db, b2, sizeof(b2), true);
	char b3[32];
	fmt_1(c->snr_db, b3, sizeof(b3), true);
	snprintf(buf, sizeof(buf), "SIGNAL %.12s DB    SNR %.12s DB", b2, b3);
	ui_gfx_text(6, 47, buf, C_WHITE, C_BG, 1);

	if (c->nprb) snprintf(buf, sizeof(buf), "OFFSET %+d HZ    XTAL %d PPB", (int)lroundf(c->cfo_hz), (int)c->ppb);
	else snprintf(buf, sizeof(buf), "OFFSET %+d HZ    NO MIB (NO XTAL)", (int)lroundf(c->cfo_hz));
	ui_gfx_text(6, 60, buf, C_DIM, C_BG, 1);

	snprintf(buf, sizeof(buf), "SYNC %s   SIB1 %s   WEAK %s", c->xtal_ok ? "CRS" : "PSS", c->sib1 ? "YES" : "NO",
		 c->weak ? "YES" : "NO");
	ui_gfx_text(6, 73, buf, C_DIM, C_BG, 1);

	ui_gfx_fill(6, 85, UI_W - 12, 1, C_GRID);

	int y = 92;
	if (c->layout >= CS_TDD_NORMAL) {
		ui_gfx_text(6, y, "TDD CELLS ARE NOT SUPPORTED", C_ORANGE, C_BG, 1);
		y += 12;
	} else if (c->layout == CS_FDD_EXT) {
		ui_gfx_text(6, y, "EXTENDED CP IS NOT SUPPORTED", C_ORANGE, C_BG, 1);
		y += 12;
	}
	if (c->sib1) {
		char op[48];
		plmns_str(c, op, sizeof(op));
		snprintf(buf, sizeof(buf), "PLMN %.44s", op[0] ? op : "-");
		ui_gfx_text(6, y, buf, C_GREEN, C_BG, 1);
		y += 13;
		snprintf(buf, sizeof(buf), "TAC %u   CELL ID %u   BARRED %s", c->si.tac, c->si.cell_id,
			 c->si.barred ? "YES" : "NO");
		ui_gfx_text(6, y, buf, C_WHITE, C_BG, 1);
		y += 13;
	} else if (c->layout < CS_TDD_NORMAL && c->layout != CS_FDD_EXT) {
		if (!c->nprb) {
			ui_gfx_text(6, y, "NO MIB DECODED (WEAK OR NO IMAGE?)", C_YELLOW, C_BG, 1);
			y += 13;
		} else if (c->nprb != 50) {
			ui_gfx_text(6, y, "DETAILS: 10 MHZ CELLS ONLY FOR NOW", C_DIM, C_BG, 1);
			y += 13;
		} else if (c->ports != 2) {
			ui_gfx_text(6, y, "DETAILS: 2-PORT CELLS ONLY FOR NOW", C_DIM, C_BG, 1);
			y += 13;
		} else {
			ui_gfx_text(6, y, "NO SIB1 DECODED (WEAK OR NO IMAGE?)", C_YELLOW, C_BG, 1);
			y += 13;
		}
	}
	if (c->nprb) snprintf(buf, sizeof(buf), "PRB %d   SFN %d   SSS METRIC %.2f", c->nprb, c->sfn, (double)c->sss);
	else snprintf(buf, sizeof(buf), "SSS METRIC %.2f   LAYOUT %d", (double)c->sss, (int)c->layout);
	if (y <= 138) ui_gfx_text(6, y, buf, C_DIM, C_BG, 1);
	draw_footer("PRESS OR SIDE: BACK", C_DIM);
}

/* ------------------------------------------------------------------------- */
/* Signal meter                                                               */
/* ------------------------------------------------------------------------- */

static void draw_meter(bool force) {
	struct cell c;
	int rc, khz, pci;
	uint32_t seq;
	scanner_meter_copy(&c, &rc, &khz, &pci, &seq);
	(void)khz;
	const bool waiting = meter_pending && seq == meter_pending_seq;
	if (!waiting && meter_pending) meter_pending = false;
	const int show_pci = (rc == 1) ? c.pci : meter_pci;
	static int m_rc = -99, m_khz = -1, m_pci = -2;
	static bool m_wait = false;
	const int shown_khz = meter_khz;
	const bool full = force || waiting != m_wait || rc != m_rc || shown_khz != m_khz || show_pci != m_pci;
	m_wait = waiting;
	m_rc = rc;
	m_khz = shown_khz;
	m_pci = show_pci;

	char buf[128], b2[48], big[24];
	if (full) {
		draw_header("SIGNAL METER", false);
		ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
		fmt_freq(shown_khz, b2, sizeof(b2));
		const int band = scan_band(shown_khz);
		if (show_pci >= 0)
			snprintf(buf, sizeof(buf), "BAND %d   %.12s MHZ   PCI %d", band, b2, show_pci);
		else
			snprintf(buf, sizeof(buf), "BAND %d   %.12s MHZ   PCI AUTO", band, b2);
		ui_gfx_text(10, 23, buf, C_CYAN, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		if (waiting || rc == 2) {
			ui_gfx_text(10, 56, "STARTING METER...", C_DIM, C_BG, 1);
			return;
		}
		if (rc == 3) {
			ui_gfx_text(10, 56, "TUNE FAILED", C_RED, C_BG, 2);
			return;
		}
		if (rc == -1) {
			ui_gfx_text(10, 50, "IMAGE / MIRROR SIGNAL", C_ORANGE, C_BG, 1);
			ui_gfx_text(10, 66, "NOT A REAL CELL - TRY ANOTHER", C_DIM, C_BG, 1);
			return;
		}
		if (rc == 0) {
			ui_gfx_text(10, 50, "NO CELL AT THIS FREQUENCY", C_YELLOW, C_BG, 1);
			ui_gfx_text(10, 66, "SEARCHING...", C_DIM, C_BG, 1);
			return;
		}
		ui_gfx_text(10, 42, "SNR", C_DIM, C_BG, 1);
		ui_gfx_text(10, 134, "LIVE - RECEIVE ONLY", C_DIM, C_BG, 1);
	}
	if (waiting || rc != 1) return;

	/* Live reading: repaint only these values (padded to fixed widths). */
	uint16_t snr_col = C_GREEN;
	if (c.snr_db < 6.0f) snr_col = C_ORANGE;
	else if (c.snr_db < 12.0f) snr_col = C_YELLOW;
	fmt_1(c.snr_db, buf, sizeof(buf), false);
	snprintf(big, sizeof(big), "%.8s DB", buf);
	pad_str(big, 10);
	ui_gfx_text(40, 38, big, snr_col, C_BG, 2);
	fmt_1(c.signal_db, buf, sizeof(buf), true);
	snprintf(b2, sizeof(b2), "SIGNAL %.8s DB", buf);
	pad_str(b2, 20);
	ui_gfx_text(186, 42, b2, C_WHITE, C_BG, 1);
	snprintf(b2, sizeof(b2), "CFO %+d HZ", (int)lroundf(c.cfo_hz));
	pad_str(b2, 20);
	ui_gfx_text(186, 56, b2, C_DIM, C_BG, 1);

	/* 20-segment signal bar. */
	const int segs = 20, sw = 12, gap = 3, bh = 22;
	int filled = (int)lroundf((c.snr_db + 3.0f) * (float)segs / 24.0f);
	if (filled < 0) filled = 0;
	if (filled > segs) filled = segs;
	for (int i = 0; i < segs; i++) {
		const int sx = 10 + i * (sw + gap);
		if (i < filled) {
			const uint16_t col = (i < 7) ? C_RED : (i < 14 ? C_YELLOW : C_GREEN);
			ui_gfx_fill(sx, 76, sw, bh, col);
		} else {
			ui_gfx_fill(sx, 76, sw, bh, C_BARBG);
		}
	}

	if (c.sib1) {
		char op[48];
		plmns_str(&c, op, sizeof(op));
		snprintf(buf, sizeof(buf), "PLMN %.44s", op[0] ? op : "-");
		pad_str(buf, 48);
		snprintf(b2, sizeof(b2), "TAC %u  CELL %u  BARRED %s", c.si.tac, c.si.cell_id, c.si.barred ? "YES" : "NO");
		pad_str(b2, 48);
	} else {
		snprintf(buf, sizeof(buf), "NO SIB1 (NO OPERATOR INFO)");
		pad_str(buf, 48);
		snprintf(b2, sizeof(b2), "TAC -  CELL -  BARRED -");
		pad_str(b2, 48);
	}
	ui_gfx_text(10, 106, buf, C_DIM, C_BG, 1);
	ui_gfx_text(10, 120, b2, C_DIM, C_BG, 1);
}

/* ------------------------------------------------------------------------- */
/* Radio self-test                                                            */
/* ------------------------------------------------------------------------- */

static void draw_selftest(void) {
	draw_header("RADIO SELF-TEST", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	char buf[64];
	if (g_st == ST_SELFTEST) {
		ui_gfx_text(10, 46, "RUNNING SYNTHETIC CELLS", C_GREEN, C_BG, 1);
		ui_gfx_text(10, 66, "30 CELLS + 10 NOISE BURSTS", C_DIM, C_BG, 1);
		ui_gfx_text(10, 82, "THE RADIO IS TESTING ITSELF...", C_DIM, C_BG, 1);
		draw_footer("TEST IN PROGRESS - PLEASE WAIT", C_DIM);
		return;
	}
	const int cases = scan_selftest_cases, bad = scan_selftest_bad, ph = scan_selftest_phantoms;
	if (cases == 0) {
		ui_gfx_text(10, 50, "SELF-TEST HAS NOT RUN YET", C_DIM, C_BG, 1);
		ui_gfx_text(10, 70, "MENU > RADIO SELF-TEST", C_WHITE, C_BG, 1);
		draw_footer("PRESS OR SIDE: BACK", C_DIM);
		return;
	}
	const bool pass = (bad == 0 && ph == 0);
	ui_gfx_text(10, 24, pass ? "PASS" : "FAIL", pass ? C_GREEN : C_RED, C_BG, 2);
	snprintf(buf, sizeof(buf), "SYNTHETIC CELLS  %d / %d CORRECT", cases - bad, cases);
	ui_gfx_text(10, 54, buf, C_WHITE, C_BG, 1);
	snprintf(buf, sizeof(buf), "NOISE ONLY  %d / 10 PHANTOMS", ph);
	ui_gfx_text(10, 70, buf, C_WHITE, C_BG, 1);
	snprintf(buf, sizeof(buf), "SEARCH %d MS   IDENTIFY %d MS", scan_selftest_search_ms, scan_selftest_ident_ms);
	ui_gfx_text(10, 86, buf, C_DIM, C_BG, 1);
	ui_gfx_text(10, 110, "THE RADIO'S LTE RECEIVE PATH IS HEALTHY", C_DIM, C_BG, 1);
	draw_footer("PRESS OR SIDE: BACK", C_DIM);
}

/* ------------------------------------------------------------------------- */
/* Custom range editor / frequency lock editor                                */
/* ------------------------------------------------------------------------- */

static void draw_range(void) {
	draw_header("SCAN CUSTOM RANGE", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	ui_gfx_text(6, 40, "FROM", (range_cur >= 0 && range_cur <= 4) ? C_CYAN : C_DIM, C_BG, 1);
	draw_digits(range_lo, range_cur <= 4 ? range_cur : -1, 62, 36);
	ui_gfx_text(6, 68, "TO", (range_cur >= 5 && range_cur <= 9) ? C_CYAN : C_DIM, C_BG, 1);
	draw_digits(range_hi, (range_cur >= 5 && range_cur <= 9) ? range_cur - 5 : -1, 62, 64);
	draw_option(96, "START RANGE SCAN", range_cur == 10);
	draw_option(112, "CANCEL", range_cur == 11);
	if (range_err[0]) ui_gfx_text(6, 132, range_err, C_RED, C_BG, 1);
	else ui_gfx_text(6, 132, "1840.0 - 2780.0 MHZ  0.1 MHZ STEPS", C_DIM, C_BG, 1);
	draw_footer("TURN: CHANGE  PRESS: NEXT  SIDE: BACK", C_DIM);
}

static void draw_lock(void) {
	draw_header("LOCK FREQUENCY", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	char buf[32];
	const int32_t khz = digits_to_khz(lock_d);
	ui_gfx_text(6, 28, "FREQUENCY (MHZ)", C_DIM, C_BG, 1);
	if (khz >= FREQ_MIN_KHZ && khz <= FREQ_MAX_KHZ) {
		const int band = scan_band(khz);
		if (band > 0) {
			snprintf(buf, sizeof(buf), "BAND %d", band);
			ui_gfx_text(UI_W - ui_gfx_text_w(buf, 1) - 6, 28, buf, C_CYAN, C_BG, 1);
		}
	}
	draw_digits(lock_d, lock_cur < 5 ? lock_cur : -1, 124, 42);
	draw_option(78, "START SIGNAL METER", lock_cur == 5);
	draw_option(94, "DIAGNOSE THIS POINT (USB)", lock_cur == 6);
	draw_option(110, "CANCEL", lock_cur == 7);
	if (lock_err[0]) ui_gfx_text(6, 132, lock_err, C_RED, C_BG, 1);
	else ui_gfx_text(6, 132, "METER: LIVE SNR + CFO, AUTO PCI", C_DIM, C_BG, 1);
	draw_footer("TURN: CHANGE  PRESS: NEXT  SIDE: BACK", C_DIM);
}

/* ------------------------------------------------------------------------- */
/* Crystal calibration / radio info                                           */
/* ------------------------------------------------------------------------- */

static void draw_xtal(void) {
	draw_header("CRYSTAL CALIBRATION", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	char buf[64];
	if (g_xtal_stored) snprintf(buf, sizeof(buf), "MEASURED: %+d PPB  STORED IN NVS", (int)g_xtal_ppb);
	else if (g_xtal_ppb != 0) snprintf(buf, sizeof(buf), "MEASURED: %+d PPB  NOT STORED", (int)g_xtal_ppb);
	else snprintf(buf, sizeof(buf), "NO CRYSTAL VALUE MEASURED YET");
	ui_gfx_text(8, 22, buf, C_CYAN, C_BG, 1);
	ui_gfx_text(8, 36, "EACH SCAN MEASURES IT ON THE STRONGEST CELL", C_DIM, C_BG, 1);
	ui_gfx_text(8, 46, "AND STORES IT IF OFF BY MORE THAN 1 PPM.", C_DIM, C_BG, 1);
	draw_option(80, "SCAN ALL BANDS + CALIBRATE", xtal_sel == 0);
	draw_option(96, "CLEAR STORED CRYSTAL VALUE", xtal_sel == 1);
	draw_option(112, "BACK", xtal_sel == 2);
	if (g_xtal_stored) snprintf(buf, sizeof(buf), "STORED: %+d PPB", (int)g_xtal_ppb);
	else snprintf(buf, sizeof(buf), "STORED: NONE");
	ui_gfx_text(8, 132, buf, g_xtal_stored ? C_GREEN : C_DIM, C_BG, 1);
	draw_footer("TURN: MOVE  PRESS: SELECT  SIDE: BACK", C_DIM);
}

static void draw_info(void) {
	draw_header("RADIO INFO", false);
	ui_gfx_fill(0, 17, UI_W, UI_H - 17 - 14, C_BG);
	char buf[128];
	snprintf(buf, sizeof(buf), "FIRMWARE: %.28s", scanner_stamp());
	ui_gfx_text(6, 21, buf, C_CYAN, C_BG, 1);
	snprintf(buf, sizeof(buf), "IDF: %.24s   RESET: %d", IDF_VER, (int)esp_reset_reason());
	ui_gfx_text(6, 33, buf, C_DIM, C_BG, 1);
	if (g_xtal_stored) snprintf(buf, sizeof(buf), "CRYSTAL: %+d PPB (STORED)", (int)g_xtal_ppb);
	else snprintf(buf, sizeof(buf), "CRYSTAL: %s", g_xtal_ppb ? "NOT STORED" : "NOT MEASURED");
	ui_gfx_text(6, 45, buf, C_WHITE, C_BG, 1);
	const unsigned long hf = (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
	const unsigned long hm = (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
	snprintf(buf, sizeof(buf), "HEAP: %lu FREE   %lu MIN FREE", hf, hm);
	ui_gfx_text(6, 57, buf, C_WHITE, C_BG, 1);
	ui_gfx_text(6, 69, "GAIN: 40 DB   LPF: DEFAULT   RX ONLY", C_WHITE, C_BG, 1);
	ui_gfx_text(6, 81, "NO TRANSMIT OR CONNECT CODE IN THIS BUILD", C_GREEN, C_BG, 1);
	ui_gfx_text(6, 93, "SCANNER: Nhscan/NoModem cell_scan fork", C_DIM, C_BG, 1);
	ui_gfx_text(6, 105, "SCAN OUTPUT (TABLE + JSON): USB SERIAL 115200", C_DIM, C_BG, 1);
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

static void start_meter(int khz, int pci) {
	struct cell tmp;
	int rc, k, p;
	uint32_t seq;
	scanner_meter_copy(&tmp, &rc, &k, &p, &seq);
	meter_pending = true;
	meter_pending_seq = seq;
	meter_khz = khz;
	meter_pci = pci;
	scanner_request(SCAN_REQ_METER, khz, pci);
	view = V_METER;
}

static void init_range(void) {
	int32_t lo = 2110000, hi = 2170000;
	if (g_scan_last_cmd == SCAN_REQ_RANGE && g_scan_last_a >= FREQ_MIN_KHZ && g_scan_last_b <= FREQ_MAX_KHZ &&
	    g_scan_last_a <= g_scan_last_b) {
		lo = g_scan_last_a;
		hi = g_scan_last_b;
	}
	khz_to_digits(lo, range_lo);
	khz_to_digits(hi, range_hi);
	range_cur = 0;
	range_err[0] = 0;
}

static void init_lock(void) {
	int32_t khz = 2140000;
	reload_cells();
	if (meter_khz >= FREQ_MIN_KHZ && meter_khz <= FREQ_MAX_KHZ) {
		khz = meter_khz;
	} else if (ui_n > 0) {
		int idx = sel;
		if (idx < 0) idx = 0;
		if (idx >= ui_n) idx = ui_n - 1;
		if (ui_cells[idx].khz >= FREQ_MIN_KHZ && ui_cells[idx].khz <= FREQ_MAX_KHZ) khz = ui_cells[idx].khz;
	}
	khz_to_digits(khz, lock_d);
	lock_cur = 0;
	lock_err[0] = 0;
}

static void lock_start_meter(void) {
	const int32_t khz = digits_to_khz(lock_d);
	if (khz < FREQ_MIN_KHZ || khz > FREQ_MAX_KHZ) {
		snprintf(lock_err, sizeof(lock_err), "OUT OF RANGE: 1840.0 - 2780.0 MHZ");
		return;
	}
	lock_err[0] = 0;
	start_meter(khz, -1);
}

static void lock_start_diag(void) {
	const int32_t khz = digits_to_khz(lock_d);
	if (khz < FREQ_MIN_KHZ || khz > FREQ_MAX_KHZ) {
		snprintf(lock_err, sizeof(lock_err), "OUT OF RANGE: 1840.0 - 2780.0 MHZ");
		return;
	}
	lock_err[0] = 0;
	sel = 0;
	scroll_off = 0;
	scanner_request(SCAN_REQ_DIAG, khz, 0);
	view = V_LIST;
}

static void range_start(void) {
	const int32_t lo = digits_to_khz(range_lo), hi = digits_to_khz(range_hi);
	if (lo < FREQ_MIN_KHZ || lo > FREQ_MAX_KHZ || hi < FREQ_MIN_KHZ || hi > FREQ_MAX_KHZ) {
		snprintf(range_err, sizeof(range_err), "OUT OF RANGE: 1840.0 - 2780.0 MHZ");
		return;
	}
	if (lo > hi) {
		snprintf(range_err, sizeof(range_err), "FROM MUST NOT BE ABOVE TO");
		return;
	}
	range_err[0] = 0;
	sel = 0;
	scroll_off = 0;
	scanner_request(SCAN_REQ_RANGE, lo, hi);
	view = V_LIST;
}

static void menu_run(int item, uint32_t now) {
	switch (item) {
	case M_DETAIL:
		reload_cells();
		if (ui_n > 0) {
			int idx = sel;
			if (idx < 0) idx = 0;
			if (idx >= ui_n) idx = ui_n - 1;
			detail_cell = ui_cells[idx];
			detail_valid = true;
		} else {
			detail_valid = false;
		}
		view = V_DETAIL;
		break;
	case M_BAND1:
		sel = 0;
		scroll_off = 0;
		view = V_LIST;
		scanner_request(SCAN_REQ_BAND, 1, 0);
		break;
	case M_BAND3:
		sel = 0;
		scroll_off = 0;
		view = V_LIST;
		scanner_request(SCAN_REQ_BAND, 3, 0);
		break;
	case M_BAND7:
		sel = 0;
		scroll_off = 0;
		view = V_LIST;
		scanner_request(SCAN_REQ_BAND, 7, 0);
		break;
	case M_ALL:
		sel = 0;
		scroll_off = 0;
		view = V_LIST;
		scanner_request(SCAN_REQ_ALL, 0, 0);
		break;
	case M_RANGE:
		init_range();
		view = V_RANGE;
		break;
	case M_METER:
		reload_cells();
		if (ui_n > 0) {
			int idx = sel;
			if (idx < 0) idx = 0;
			if (idx >= ui_n) idx = ui_n - 1;
			start_meter(ui_cells[idx].khz, ui_cells[idx].pci);
		} else {
			view = V_LIST;
			set_toast("NO CELLS YET - RUN A SCAN", now);
		}
		break;
	case M_LOCK:
		init_lock();
		view = V_LOCK;
		break;
	case M_XTAL:
		xtal_sel = 0;
		view = V_XTAL;
		break;
	case M_SELFTEST:
		view = V_SELFTEST;
		scanner_request(SCAN_REQ_SELFTEST, 0, 0);
		break;
	case M_DIAG: {
		reload_cells();
		int32_t khz = 2140000;
		if (ui_n > 0) {
			int idx = sel;
			if (idx < 0) idx = 0;
			if (idx >= ui_n) idx = ui_n - 1;
			khz = ui_cells[idx].khz;
		} else if (meter_khz >= FREQ_MIN_KHZ && meter_khz <= FREQ_MAX_KHZ) {
			khz = meter_khz;
		}
		sel = 0;
		scroll_off = 0;
		view = V_LIST;
		scanner_request(SCAN_REQ_DIAG, khz, 0);
		break;
	}
	case M_INFO:
		view = V_INFO;
		break;
	case M_PRINT:
		reload_cells();
		view = V_LIST;
		if (ui_n > 0) {
			scanner_request(SCAN_REQ_PRINT, 0, 0);
			set_toast("SCAN TABLE + JSON SENT TO USB", now);
		} else {
			set_toast("NO SCAN RESULT TO PRINT", now);
		}
		break;
	case M_EXIT:
		esp_restart();
		break;
	default:
		break;
	}
}

static void handle_enc(int step, uint32_t now) {
	(void)now;
	switch (view) {
	case V_LIST:
		if (g_st == ST_SCANNING) return;
		reload_cells();
		if (ui_n > 0) {
			sel += step;
			if (sel < 0) sel = ui_n - 1;
			if (sel >= ui_n) sel = 0;
		}
		break;
	case V_MENU:
		menu_sel += step;
		if (menu_sel < 0) menu_sel = M_N - 1;
		if (menu_sel >= M_N) menu_sel = 0;
		break;
	case V_RANGE:
		if (range_cur < 5) {
			range_lo[range_cur] = (uint8_t)((range_lo[range_cur] + 10 + step) % 10);
			range_err[0] = 0;
		} else if (range_cur < 10) {
			const int i = range_cur - 5;
			range_hi[i] = (uint8_t)((range_hi[i] + 10 + step) % 10);
			range_err[0] = 0;
		} else {
			range_cur = (range_cur == 10) ? 11 : 10;
		}
		break;
	case V_LOCK:
		if (lock_cur < 5) {
			lock_d[lock_cur] = (uint8_t)((lock_d[lock_cur] + 10 + step) % 10);
			lock_err[0] = 0;
		} else {
			lock_cur = 5 + ((lock_cur - 5 + step + 3) % 3);
		}
		break;
	case V_XTAL:
		xtal_sel = (xtal_sel + step + 3) % 3;
		break;
	default:
		break;
	}
}

static void handle_click(uint32_t now) {
	switch (view) {
	case V_LIST:
		if (g_st == ST_SCANNING) return;
		menu_sel = 0;
		menu_top = 0;
		view = V_MENU;
		break;
	case V_MENU:
		menu_run(menu_sel, now);
		break;
	case V_METER:
		meter_pending = false;
		scanner_request(SCAN_REQ_METER_STOP, 0, 0);
		view = V_LIST;
		break;
	case V_SELFTEST:
		if (g_st != ST_SELFTEST) view = V_MENU;
		break;
	case V_DETAIL:
	case V_INFO:
		view = V_MENU;
		break;
	case V_XTAL:
		if (xtal_sel == 0) {
			sel = 0;
			scroll_off = 0;
			view = V_LIST;
			scanner_request(SCAN_REQ_ALL, 0, 0);
		} else if (xtal_sel == 1) {
			scanner_request(SCAN_REQ_XTAL_CLEAR, 0, 0);
		} else {
			view = V_MENU;
		}
		break;
	case V_RANGE:
		if (range_cur < 9) range_cur++;
		else if (range_cur == 9) range_cur = 10;
		else if (range_cur == 10) range_start();
		else view = V_MENU;
		break;
	case V_LOCK:
		if (lock_cur < 4) lock_cur++;
		else if (lock_cur == 4) lock_cur = 5;
		else if (lock_cur == 5) lock_start_meter();
		else if (lock_cur == 6) lock_start_diag();
		else view = V_MENU;
		break;
	default:
		break;
	}
}

static void handle_side(void) {
	switch (view) {
	case V_LIST:
		if (g_st == ST_SCANNING) {
			scan_cancel = 1;
			return;
		}
		if (g_st != ST_DONE && g_st != ST_IDLE) return;
		if (g_scan_last_cmd) {
			sel = 0;
			scroll_off = 0;
			scanner_request(g_scan_last_cmd, g_scan_last_a, g_scan_last_b);
		} else {
			menu_sel = 0;
			menu_top = 0;
			view = V_MENU;
		}
		break;
	case V_MENU:
		view = V_LIST;
		break;
	case V_METER:
		meter_pending = false;
		scanner_request(SCAN_REQ_METER_STOP, 0, 0);
		view = V_LIST;
		break;
	case V_SELFTEST:
		if (g_st != ST_SELFTEST) view = V_MENU;
		break;
	case V_DETAIL:
	case V_INFO:
	case V_XTAL:
	case V_RANGE:
	case V_LOCK:
		view = V_MENU;
		break;
	default:
		break;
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
	menu_top = 0;
	meter_khz = 2140000;
	meter_pci = -1;
	meter_pending = false;
	meter_pending_seq = 0;
	xtal_sel = 0;
	detail_valid = false;
	range_cur = 0;
	lock_cur = 0;
	range_err[0] = 0;
	lock_err[0] = 0;
	toast_until = 0;
	uint32_t last_seq = g_scan_seq;
	uint32_t last_redraw = 0;
	bool dirty = true;
	if (!ok) sdr_console_printf("ui: display init failed\n");

	for (;;) {
		const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
		if (!ok) {
			vTaskDelay(pdMS_TO_TICKS(100));
			continue;
		}
		if (toast_until && now >= toast_until) {
			toast_until = 0;
			dirty = true;
		}
		const int step = enc_read();
		if (step) {
			handle_enc(step, now);
			dirty = true;
		}
		if (key_press(&k_click, now)) {
			handle_click(now);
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

		if (dirty) {
			if (view == V_MENU) draw_menu();
			else if (view == V_METER) draw_meter(true);
			else if (view == V_SELFTEST) draw_selftest();
			else if (view == V_DETAIL) draw_detail();
			else if (view == V_RANGE) draw_range();
			else if (view == V_LOCK) draw_lock();
			else if (view == V_XTAL) draw_xtal();
			else if (view == V_INFO) draw_info();
			else draw_list(now);
			dirty = false;
			last_redraw = now;
		} else if (view == V_LIST && st == ST_SCANNING && now - last_redraw >= SCAN_REDRAW_MS) {
			draw_scan_progress();
			last_redraw = now;
		} else if (view == V_METER && now - last_redraw >= METER_REDRAW_MS) {
			draw_meter(false);
			last_redraw = now;
		}
		vTaskDelay(pdMS_TO_TICKS(8));
	}
}

void ui_start(void) { xTaskCreatePinnedToCore(ui_task, "ui", 10240, NULL, 3, NULL, 0); }
