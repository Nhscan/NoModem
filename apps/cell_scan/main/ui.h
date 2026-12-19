/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef UI_H_
#define UI_H_

#include <stdint.h>
#include <stdbool.h>
#include "scan.h"

/* Requests posted by the UI task (core 0) to the radio/scan task (core 1). */
enum {
	SCAN_REQ_NONE = 0,
	SCAN_REQ_BAND,
	SCAN_REQ_ALL,
	SCAN_REQ_RANGE,
	SCAN_REQ_METER,
	SCAN_REQ_METER_STOP,
	SCAN_REQ_SELFTEST,
	SCAN_REQ_REBOOT,
	SCAN_REQ_DIAG,
	SCAN_REQ_XTAL_CLEAR,
	SCAN_REQ_PRINT,
};

struct scan_req {
	int cmd;
	int a;
	int b;
};

enum { ST_IDLE = 0, ST_SCANNING = 1, ST_METER = 2, ST_DONE = 3, ST_SELFTEST = 4 };

void scanner_request(int cmd, int a, int b);
void scanner_cells_copy(struct cell *out, int *n);
void scanner_meter_copy(struct cell *out, int *rc, int *khz, int *pci, uint32_t *seq);
const char *scanner_stamp(void);

extern volatile int g_st;
extern volatile int g_scan_band;
extern volatile int g_scan_last_cmd, g_scan_last_a, g_scan_last_b;
extern volatile int g_scan_diag;
extern volatile uint32_t g_scan_seq;
extern volatile int g_cells_n;
extern volatile int g_meter_rc;
extern volatile int g_xtal_ppb;
extern volatile int g_xtal_stored;

void ui_start(void);

#endif
