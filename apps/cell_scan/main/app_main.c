/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them. The radio/scan task runs on core 1 and serves a request queue; the on-screen UI task (ui.c) runs on core 0
 * and posts requests through scanner_request(). The serial log/JSON output of the original console is still printed
 * on USB serial. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <esp_sdr/esp_sdr.h>

#include "board_xtal.h"
#include "scan.h"
#include "sdr_os.h"
#include "ui.h"

#define SCAN_CORE 1
#define P sdr_console_printf

static const char build_stamp[] = LTE_BUILD_STAMP;
static struct cell g_cells[SCAN_CELLS_MAX];
static int g_n = -1; /* cells of the last scan, -1: none yet */
static bool g_stored; /* the crystal value came from NVS */
static QueueHandle_t req_q;
static portMUX_TYPE cells_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE meter_mux = portMUX_INITIALIZER_UNLOCKED;

volatile int g_st = ST_IDLE;
volatile int g_scan_band = 0;
volatile int g_scan_last_cmd = 0, g_scan_last_a = 0, g_scan_last_b = 0;
volatile int g_scan_diag = 0;
volatile uint32_t g_scan_seq = 0;
volatile int g_cells_n = 0;
volatile int g_meter_rc = 2;
static volatile int g_meter_khz = 0;
static volatile int g_meter_pci = -1;
static volatile uint32_t g_meter_seq = 0;
volatile int g_xtal_ppb = 0;
volatile int g_xtal_stored = 0;
static struct cell g_cells_pub[SCAN_CELLS_MAX];
static struct cell g_meter_cell;

/* Every FDD band the radio reaches (1840-2780 MHz), as kHz ranges. */
static const int32_t all_ranges[][2] = {
	{1840000, 1880000}, {1930000, 2020000}, {2110000, 2200000}, {2350000, 2360000}, {2620000, 2690000},
};

const char *scanner_stamp(void) { return build_stamp; }

void scanner_request(int cmd, int a, int b)
{
	if (req_q == NULL) return;
	struct scan_req r = {cmd, a, b};
	(void)xQueueSend(req_q, &r, 0);
}

/* Called from the scan task (core 1) whenever the result list changes. */
void scan_ui_publish(const struct cell *cells, int n)
{
	if (n < 0) n = 0;
	if (n > SCAN_CELLS_MAX) n = SCAN_CELLS_MAX;
	taskENTER_CRITICAL(&cells_mux);
	if (n > 0) memcpy(g_cells_pub, cells, sizeof(struct cell) * (size_t)n);
	g_cells_n = n;
	taskEXIT_CRITICAL(&cells_mux);
}

void scanner_cells_copy(struct cell *out, int *n)
{
	taskENTER_CRITICAL(&cells_mux);
	int k = g_cells_n;
	if (k > SCAN_CELLS_MAX) k = SCAN_CELLS_MAX;
	if (k > 0) memcpy(out, g_cells_pub, sizeof(struct cell) * (size_t)k);
	*n = k;
	taskEXIT_CRITICAL(&cells_mux);
}

void scanner_meter_copy(struct cell *out, int *rc, int *khz, int *pci, uint32_t *seq)
{
	taskENTER_CRITICAL(&meter_mux);
	*rc = g_meter_rc;
	*out = g_meter_cell;
	*khz = g_meter_khz;
	*pci = g_meter_pci;
	*seq = g_meter_seq;
	taskEXIT_CRITICAL(&meter_mux);
}

/* After a scan: the crystal measured again on the strongest cell; stored when new or off by more than the tolerance
 * (cells drift a little). Flash is written here, with the radio idle. */
static void calibrate(void)
{
	enum { tolerance_ppb = 1000 };
	int32_t ppb, stored;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	if (labs(ppb) > SCAN_XTAL_MAX_PPB) {
		P("crystal: %ld ppb is beyond +-%d ppm: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	const bool have = board_xtal_load(&stored) == 0;
	const bool store = !have || labs(stored - ppb) > tolerance_ppb;
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci);
	if (!store) {
		P(", stored %ld ppb is within %d ppb: kept\n", (long)stored, tolerance_ppb);
		ppb = stored;
		g_stored = true;
	} else {
		g_stored = board_xtal_store(ppb) == 0;
		P("%s\n", g_stored ? ", stored" : ", NOT stored (NVS error)");
	}
	g_xtal_ppb = ppb;
	g_xtal_stored = g_stored ? 1 : 0;
	(void)esp_sdr_set_freq_corr_ppb(ppb);
}

static void start_scan_common(void)
{
	scan_cancel = 0;
	scan_diag = 0;
	g_st = ST_SCANNING;
	scan_ui_publish(g_cells, 0);
	scan_live_cells = 0;
}

static void finish_scan(void)
{
	const int cnt = g_n > 0 ? g_n : 0;
	scan_ui_publish(g_cells, cnt);
	scan_print(g_cells, cnt);
	calibrate();
	g_scan_seq++;
	g_st = ST_DONE;
}

/* scan <band> */
static void do_scan_band(int band)
{
	int32_t r[1][2] = {{0, 0}};
	for (int32_t k = 1840000; k <= 2780000; k += 100)
		if (scan_band(k) == band) {
			if (!r[0][0]) r[0][0] = k;
			r[0][1] = k;
		}
	g_scan_band = band;
	g_scan_last_cmd = SCAN_REQ_BAND;
	g_scan_last_a = band;
	g_scan_last_b = 0;
	g_scan_diag = 0;
	if (!r[0][0]) {
		g_scan_seq++;
		g_st = ST_DONE;
		return;
	}
	start_scan_common();
	g_n = scan_run((const int32_t (*)[2])r, 1, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	finish_scan();
}

/* scan (every FDD band the radio reaches) */
static void do_scan_all(void)
{
	g_scan_band = 0;
	g_scan_last_cmd = SCAN_REQ_ALL;
	g_scan_last_a = 0;
	g_scan_last_b = 0;
	g_scan_diag = 0;
	start_scan_common();
	g_n = scan_run(all_ranges, (int)(sizeof(all_ranges) / sizeof(all_ranges[0])), g_stored ? 3 : CS_SHIFTS_WIDE,
		       g_cells, SCAN_CELLS_MAX);
	finish_scan();
}

/* scan <from MHz> <to MHz> */
static void do_scan_range(int32_t lo, int32_t hi)
{
	if (hi < lo) {
		const int32_t t = lo;
		lo = hi;
		hi = t;
	}
	int32_t r[1][2] = {{lo, hi}};
	g_scan_band = -1; /* custom range */
	g_scan_last_cmd = SCAN_REQ_RANGE;
	g_scan_last_a = lo;
	g_scan_last_b = hi;
	g_scan_diag = 0;
	start_scan_common();
	g_n = scan_run((const int32_t (*)[2])r, 1, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	finish_scan();
}

/* diag <MHz>: one raster point, every step printed to USB serial; the crystal is not stored. */
static void do_diag(int32_t khz)
{
	int32_t r[1][2] = {{khz, khz}};
	g_scan_band = scan_band(khz);
	g_scan_diag = 1;
	start_scan_common();
	scan_diag = 1;
	P("diag: ppb %ld\n", (long)esp_sdr_get_freq_corr_ppb());
	g_n = scan_run((const int32_t (*)[2])r, 1, CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	scan_diag = 0;
	scan_print(g_cells, g_n > 0 ? g_n : 0);
	scan_cur_khz = scan_hi_khz;
	scan_running = 0;
	g_scan_seq++;
	g_st = ST_DONE;
}

/* xtal clear: forget the stored crystal value; the next scan measures again. */
static void do_xtal_clear(void)
{
	const int rc = board_xtal_clear();
	if (rc == 0) {
		g_stored = false;
		g_xtal_ppb = 0;
		g_xtal_stored = 0;
		(void)esp_sdr_set_freq_corr_ppb(0);
		P("xtal: cleared; the next scan measures it again\n");
	} else {
		P("xtal: clear failed\n");
	}
	g_scan_seq++;
	g_st = ST_DONE;
}

/* Live signal meter for one cell (pci -1: strongest at that frequency). */
static void do_meter(int32_t khz, int pci)
{
	const int32_t shifts = g_stored ? 3 : CS_SHIFTS_WIDE;
	g_scan_band = scan_band(khz);
	taskENTER_CRITICAL(&meter_mux);
	g_meter_rc = 2;
	g_meter_khz = khz;
	g_meter_pci = pci;
	g_meter_seq++;
	taskEXIT_CRITICAL(&meter_mux);
	g_st = ST_METER;
	if (scan_meter_tune(khz) != 0) {
		taskENTER_CRITICAL(&meter_mux);
		g_meter_rc = 3;
		g_meter_seq++;
		taskEXIT_CRITICAL(&meter_mux);
		g_st = ST_DONE;
		return;
	}
	for (;;) {
		struct cell c;
		const int rc = scan_meter_once(khz, pci, shifts, &c);
		taskENTER_CRITICAL(&meter_mux);
		g_meter_rc = rc;
		if (rc > 0) g_meter_cell = c;
		g_meter_seq++;
		taskEXIT_CRITICAL(&meter_mux);

		struct scan_req r;
		if (xQueueReceive(req_q, &r, pdMS_TO_TICKS(250)) == pdTRUE) {
			if (r.cmd == SCAN_REQ_METER_STOP) break;
			g_st = ST_DONE;
			if (r.cmd == SCAN_REQ_REBOOT) esp_restart();
			if (r.cmd == SCAN_REQ_BAND) do_scan_band(r.a);
			else if (r.cmd == SCAN_REQ_ALL) do_scan_all();
			else if (r.cmd == SCAN_REQ_RANGE) do_scan_range(r.a, r.b);
			else if (r.cmd == SCAN_REQ_DIAG) do_diag(r.a);
			return;
		}
	}
	g_st = ST_DONE;
}

static void scan_task(void *arg)
{
	(void)arg;
	P("cell_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	int rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(40);
	if (rc == 0) rc = scan_init();
	if (rc != 0) {
		P("cell_scan: start failed (%d)\n", rc);
	} else {
		g_xtal_ppb = ppb;
		g_xtal_stored = g_stored ? 1 : 0;
		P("cell_scan: ready; crystal %ld ppb (%s); heap %u\n", (long)ppb, g_stored ? "stored" : "not measured yet",
		  (unsigned)esp_get_free_heap_size());
	}
	/* The radio and its PSS/FFT buffers (internal RAM) are allocated before the display task starts, otherwise
	 * the LCD driver's allocations can leave too little contiguous internal RAM for scan_init(). */
	ui_start();

	for (;;) {
		struct scan_req req;
		if (xQueueReceive(req_q, &req, portMAX_DELAY) != pdTRUE) continue;
		if (rc != 0) {
			g_scan_seq++;
			g_st = ST_DONE;
			continue;
		}
		switch (req.cmd) {
		case SCAN_REQ_BAND: do_scan_band(req.a); break;
		case SCAN_REQ_ALL: do_scan_all(); break;
		case SCAN_REQ_RANGE: do_scan_range(req.a, req.b); break;
		case SCAN_REQ_METER: do_meter(req.a, req.b); break;
		case SCAN_REQ_METER_STOP: break;
		case SCAN_REQ_SELFTEST:
			g_st = ST_SELFTEST;
			scan_selftest();
			g_scan_seq++;
			g_st = ST_DONE;
			break;
		case SCAN_REQ_DIAG: do_diag(req.a); break;
		case SCAN_REQ_XTAL_CLEAR: do_xtal_clear(); break;
		case SCAN_REQ_PRINT:
			if (g_n > 0) scan_print(g_cells, g_n);
			else P("scan: no cells to print\n");
			break;
		case SCAN_REQ_REBOOT: esp_restart(); break;
		default: break;
		}
	}
}

void app_main(void)
{
	/* Dual-boot companion patch: when running from an OTA slot, clear the OTA
	 * selection so the next reset returns to the other slot (Bruce). On a plain
	 * standalone build there is no otadata partition and this is a no-op. */
	const esp_partition_t *otadata =
		esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
	if (otadata != NULL) (void)esp_partition_erase_range(otadata, 0, otadata->size);

	req_q = xQueueCreate(4, sizeof(struct scan_req));
	if (req_q == NULL) {
		/* Without the queue there is nothing useful to do; still allow the console-less build to boot. */
	}
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(scan_task, "scan", 16384, NULL, 5, NULL, SCAN_CORE) != pdPASS)
		P("cell_scan: no memory for the task\n");
}
