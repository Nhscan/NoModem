/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scan: per 100 kHz raster point PSS rounds (cell_search.h), SSS for the cell id, then per new FDD cell the MIB
 * (width, ports, SFN) and for 10 MHz cells SIB1 (PLMNs, TAC, cell identity, band). Receive only. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte_phy_internal.h"
#include "scan.h"
#include "sdr_os.h"

#define P sdr_console_printf

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of the whole-MHz tune */

enum { burst_n = ESP_SDR_SAMPLES_MAX, bursts = 6, raw_per_cs = CS_DEC, cyc_per_raw = 15 };
static const uint32_t cyc_ms = 240000U;
static const double cyc_per_dl = 240.0 / 15.36;	/* cycles per 15.36 MS/s sample (the decoder's grid) */
static const uint32_t pss_in_sf = 104000U;	/* the PSS's useful part 433.3 us into its subframe (FDD, normal CP) */
static float *g_x0, *g_x1;			/* a burst at 1 MS/s, both phases */
static const float raster_half_hz = 50000.0f;

/* FDD downlink bands the S3 tunes (1840-2780 MHz): band, first and last MHz x 10. */
static const struct { uint8_t band; uint16_t lo, hi; } bands[] = {
	{3, 18050, 18800}, {2, 19300, 19900}, {25, 19300, 19950}, {70, 19950, 20200}, {1, 21100, 21700},
	{4, 21100, 21550}, {66, 21100, 22000}, {23, 21800, 22000}, {30, 23500, 23600}, {7, 26200, 26900},
};

int scan_band(int32_t khz)
{
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (khz >= bands[i].lo * 100 && khz <= bands[i].hi * 100) return bands[i].band;
	return 0;
}

int scan_init(void)
{
	g_x0 = malloc(sizeof(float) * 4 * 1024);
	g_x1 = g_x0 ? g_x0 + 2 * 1024 : NULL;
	if (!g_x0 || pss_init() != 0) return -ENOMEM;
	return sdr_phy_worker_start_on(0); /* the SIB1 decoder hands FFTs to the other core */
}

int scan_diag;
volatile int scan_running, scan_cancel, scan_live_cells;
volatile int32_t scan_lo_khz, scan_hi_khz, scan_cur_khz;
volatile int scan_selftest_cases, scan_selftest_bad, scan_selftest_phantoms;
volatile int scan_selftest_search_ms, scan_selftest_ident_ms;

static int tune_khz(int32_t khz)
{
	const int32_t mhz = (khz + 500) / 1000;
	esp_sdr_fofs_khz = khz - mhz * 1000;
	const int rc = esp_sdr_set_freq((uint32_t)mhz);
	sdr_sleep_ms(2);
	return rc;
}

static float hz_of(int32_t khz) { return (float)khz * 1000.0f; }

/* Offset (cell - LO, Hz) into the crystal value that nulls it. */
static int32_t ppb_for(int32_t ppb, float cfo_hz, int32_t khz)
{
	return ppb - (int32_t)lroundf(cfo_hz * 1e9f / hz_of(khz));
}

/* The cells of one burst (each root over CS_PSS_MIN, identified by its SSS) into found (by PCI, the best kept). */
static int burst_cells(const struct esp_sdr_rx_burst *b, uint64_t t0, int shifts, struct cell *found, int n,
		       int max)
{
	struct pss_hit h;
	const int n0 = cs_decimate(b->words, (int)b->count, 0, g_x0);
	int n1 = 0;
	pss_search(g_x0, n0, shifts, &h);
	if (scan_diag) { /* power as the probe's (dBFS, DC removed), the best candidate of each root */
		float s = 0;
		for (int k = 0; k < n0; k++) s += g_x0[2 * k] * g_x0[2 * k] + g_x0[2 * k + 1] * g_x0[2 * k + 1];
		int64_t si = 0, sq = 0, ss = 0;
		for (size_t k = 0; k < b->count; k++) {
			const int i = esp_sdr_rx_i(b->words[k]), q = esp_sdr_rx_q(b->words[k]);
			si += i, sq += q, ss += i * i + q * q;
		}
		const float nn = (float)b->count, mi = (float)si / nn, mq = (float)sq / nn;
		P("diag burst: power %.1f dBFS (1 MHz part %.1f) floor %.3f", 10.0f * log10f(((float)ss / nn - mi * mi - mq * mq) / 262144.0f + 1e-12f),
		  10.0f * log10f(s / (float)n0 / 262144.0f + 1e-12f), h.floor);
		for (int r = 0; r < 3; r++) P(" | nid2 %d %.3f %+.0f Hz", r, h.cand[r][0].metric, h.cand[r][0].cfo_hz);
		P("\n");
	}
	for (int r = 0; r < 3; r++) {
		if (h.cand[r][0].metric < CS_PSS_MIN) continue;
		if (!n1) n1 = cs_decimate(b->words, (int)b->count, CS_DEC / 2, g_x1);
		struct cs_ident id;
		/* Beyond +-50 kHz the cell belongs to the next raster point (100 kHz away), where it is nearer 0. */
		const int sure = cs_identify(g_x0, n0, g_x1, n1, h.cand[r], &id);
		if (scan_diag)
			P("diag   nid2 %d: pss %.3f %+.0f Hz -> sss %.3f (second %.3f) PCI %d sf %d layout %d half %d: %s\n", r,
			  id.pss.metric, id.pss.cfo_hz, id.sss.metric, id.sss.second, id.pci, id.sss.sf, id.sss.layout,
			  id.half, !sure ? "rejected" : fabsf(id.pss.cfo_hz) > raster_half_hz ? "other raster point" :
			  sure == 2 ? "cell" : "weak (needs a MIB)");
		if (!sure || fabsf(id.pss.cfo_hz) > raster_half_hz) continue;
		const float *x = id.half ? g_x1 : g_x0;
		float e = 0;
		for (int m = 0; m < CS_PSS_LEN; m++) e += x[2 * (id.pss.pos + m)] * x[2 * (id.pss.pos + m)] +
							 x[2 * (id.pss.pos + m) + 1] * x[2 * (id.pss.pos + m) + 1];
		const float pss_power = id.pss.metric * e / CS_PSS_LEN, m = fminf(id.pss.metric, 0.999f);
		const int raw = (id.half ? CS_DEC / 2 : 0) + raw_per_cs * id.pss.pos + raw_per_cs - 1;
		struct cell c = {.pci = id.pci, .sf = id.sss.sf, .layout = id.sss.layout, .sss = id.sss.metric,
				 .signal_db = 10.0f * log10f(pss_power / 262144.0f + 1e-12f),
				 .snr_db = 10.0f * log10f(m / (1.0f - m)), .cfo_hz = id.pss.cfo_hz,
				 .t_pss = t0 + (uint64_t)raw * cyc_per_raw, .weak = sure == 1};
		int i = 0;
		while (i < n && found[i].pci != c.pci) i++;
		if (i < n && found[i].sss >= c.sss) continue;
		if (i == n && n == max) continue;
		found[i] = c;
		if (i == n) n++;
	}
	return n;
}

/* One round: 6 bursts (1.02 ms) 0.85 ms apart, modulo the PSS's 5 ms: every PSS lands with its SSS (138 us
 * together) whole in one burst. */
static int pss_round(int shifts, struct cell *found, int max)
{
	const uint64_t t_ref = sdr_cycles64();
	int n = 0, fails = 0;
	for (int k = 0; k < bursts; k++) {
		uint64_t at = t_ref + (uint64_t)k * 17U * cyc_ms / 20U;
		while (at < sdr_cycles64() + 2U * cyc_ms) at += 5U * cyc_ms;
		const int64_t lead_us = (int64_t)(at - sdr_cycles64()) / 240 - 1000;
		if (lead_us > 0) sdr_sleep_us((uint32_t)lead_us);
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, burst_n, &b, at, 3000, &t0);
		if (rc != 0) {
			if (scan_diag) P("diag capture failed %d\n", rc);
			if (++fails > 3) return -EIO;
			k--; /* this phase again, 5 ms later */
			continue;
		}
		n = burst_cells(&b, t0, shifts, found, n, max);
	}
	return n;
}

/* A capture holding the subframe that starts at cycle `expected` (from 20 us before, as phy10's capture_si); *start:
 * its start on the decoder's grid. */
static int capture_sf(uint64_t expected, struct esp_sdr_rx_burst *b, int *start)
{
	const uint64_t at = expected - 20U * 240U;
	const int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / 240;
	if (wait_us > 1800) sdr_sleep_us((uint32_t)(wait_us - 1200));
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed;
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, burst_n, b, at, 5000, &observed);
	if (rc == 0) {
		const int nominal = (int)lround(((double)((int64_t)expected - (int64_t)observed) - 2100.0) / cyc_per_dl);
		*start = esp_sdr_dl_refine_cp(b->words, (int)b->count, nominal);
	}
	return rc;
}

/* The next start of subframe `phase` of a `period` ms pattern from frame_start, at least 2 ms ahead. */
static uint64_t next_sf(uint64_t frame_start, unsigned period, unsigned phase)
{
	const uint64_t earliest = sdr_cycles64() + 2U * cyc_ms;
	uint64_t k = earliest > frame_start ? (earliest - frame_start + cyc_ms - 1) / cyc_ms : 0;
	k += (period + phase - k % period) % period;
	return frame_start + k * cyc_ms;
}

/* Subframe 0 of the cell: the MIB, and the offset left (*cfo) when the CRS sync is sure of it (*precise: 50 PRB of
 * CRS, coherence >= 0.8 as phy10's read_mib; else the PSS's estimate stands). 1, 0 (none), or -errno. */
static int read_mib(struct cell *c, uint64_t *frame_start, struct esp_sdr_rx_burst *b, float *cfo, bool *precise)
{
	for (int attempt = 0; attempt < 6; attempt++) {
		int start, fst, sf;
		float coh;
		const uint64_t at = next_sf(*frame_start, 10, 0);
		if (capture_sf(at, b, &start) != 0) continue;
		esp_sdr_dl_set_cfo(0.0f);
		*precise = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0 && sf == 0 &&
			   coh >= 0.8f && abs(fst - start) < 40;
		if (*precise) start = fst;
		else esp_sdr_dl_set_cfo(0.0f);
		struct esp_sdr_mib mib;
		const int mrc = esp_sdr_mib_decode(b->words, (int)b->count, start, &mib);
		if (scan_diag)
			P("diag   MIB try %d: sync %s (sf %d coherence %.2f, start %d vs %d), cfo %+.0f Hz, decode %d\n", attempt,
			  *precise ? "precise" : "not used", sf, coh, fst, start, esp_sdr_dl_get_cfo(), mrc);
		if (mrc != 1) continue;
		*frame_start = at;
		*cfo = esp_sdr_dl_get_cfo();
		c->nprb = mib.nprb;
		c->ports = mib.ports;
		c->sfn = mib.sfn;
		if (mib.nprb == 50 && mib.ports == 2 && esp_sdr_cell_regs_build(c->pci, mib.phich_res, mib.phich_ext) != 0)
			return -EINVAL;
		return 1;
	}
	return 0;
}

/* SIB1: subframe 5 of even frames. */
static void read_sib1(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	const unsigned phase = (unsigned)(c->sfn % 2) * 10U + 5U;
	for (int attempt = 0; attempt < 8 && !c->sib1; attempt++) {
		int start;
		if (capture_sf(next_sf(frame_start, 20, phase), b, &start) != 0) continue;
		uint8_t payload[128];
		const int len = esp_sdr_si_from_capture(b->words, (int)b->count, start, 5, payload, sizeof(payload));
		c->sib1 = len > 0 && sib1_cell(payload, len, &c->si) == 0;
	}
}

/* The capture at 16 MS/s folds everything k * 16 MHz from the LO onto it: a strong cell 16, 32 or 48 MHz away shows
 * here with its own PCI (the front end's filter is wider). At 40 MS/s that cell folds to -16, -8 or +8 MHz instead:
 * a short 40 MS/s capture on the cell's PSS keeps the real cell and drops the image. */
static bool real_cell(const struct cell *c)
{
	for (int k = 0; k < 2; k++) {
		uint64_t at = c->t_pss - 150U * cyc_ms / 1000U; /* the PSS 150 us into the 409 us capture */
		while (at < sdr_cycles64() + 2U * cyc_ms) at += 5U * cyc_ms;
		const int64_t lead_us = (int64_t)(at - sdr_cycles64()) / 240 - 1000;
		if (lead_us > 0) sdr_sleep_us((uint32_t)lead_us);
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, burst_n, &b, at, 3000, &t0);
		const float m = rc ? 0.0f : cs_pss_peak(g_x0, cs_decimate_by(b.words, (int)b.count, 40, 0, g_x0),
							c->pci % 3, c->cfo_hz);
		if (scan_diag) P("diag   PCI %d at 40 MS/s: capture %d, pss %.3f\n", c->pci, rc, m);
		if (m >= 0.25f) return true;
		static bool warned;
		if (rc && !warned) warned = true, P("scan: no 40 MS/s capture (%d): images 16-48 MHz away are not removed\n", rc);
		if (rc) return true;
	}
	return false;
}

/* A new cell found at the tuned point: null its offset (crystal), MIB, then SIB1 (10 MHz, 2 ports). */
static void details(struct cell *c)
{
	if (c->layout != CS_FDD_NORMAL) return;
	const int32_t ppb_was = esp_sdr_get_freq_corr_ppb(), ppb = ppb_for(ppb_was, c->cfo_hz, c->khz);
	if (esp_sdr_set_freq_corr_ppb(ppb) != 0) goto out;
	sdr_sleep_ms(2);
	esp_sdr_dl_set_pci(c->pci);
	uint64_t frame_start = c->t_pss - pss_in_sf - (uint64_t)c->sf * cyc_ms;
	struct esp_sdr_rx_burst b;
	float cfo = 0;
	if (read_mib(c, &frame_start, &b, &cfo, &c->xtal_ok) == 1) {
		c->ppb = ppb_for(ppb, cfo, c->khz);
		c->cfo_hz = (float)(ppb_was - c->ppb) * hz_of(c->khz) * 1e-9f; /* the precise offset at the scan's value */
		if (c->nprb == 50 && c->ports == 2) read_sib1(c, frame_start, &b);
	}
out:
	(void)esp_sdr_set_freq_corr_ppb(ppb_was);
}

static int by_khz(const void *a, const void *b)
{
	const struct cell *x = a, *y = b;
	return x->khz != y->khz ? (x->khz > y->khz) - (x->khz < y->khz) : x->pci - y->pci;
}

int scan_run(const int32_t (*ranges)[2], int nranges, int shifts, struct cell *out, int max)
{
	const int64_t t = esp_timer_get_time();
	int n = 0, points = 0, unreachable = 0;
	scan_running = 1;
	scan_live_cells = 0;
	if (nranges > 0) {
		scan_lo_khz = ranges[0][0];
		scan_hi_khz = ranges[nranges - 1][1];
		scan_cur_khz = scan_lo_khz;
	}
	for (int r = 0; r < nranges; r++) {
		P("scan: %ld.%ld - %ld.%ld MHz\n", (long)(ranges[r][0] / 1000), (long)(ranges[r][0] % 1000 / 100),
		  (long)(ranges[r][1] / 1000), (long)(ranges[r][1] % 1000 / 100));
		for (int32_t khz = ranges[r][0]; khz <= ranges[r][1] && n < max && !scan_cancel; khz += 100, points++) {
			scan_cur_khz = khz;
			if (tune_khz(khz) != 0) {
				unreachable++;
				continue;
			}
			struct cell found[6];
			const int k = pss_round(shifts, found, 6);
			for (int i = 0; i < k && n < max; i++) {
				/* A cell far off the LO shows at two raster points: the one nearer its offset 0 stays. */
				int j = 0;
				while (j < n && !(out[j].pci == found[i].pci && labs(out[j].khz - khz) <= 300)) j++;
				if (j < n && fabsf(out[j].cfo_hz) <= fabsf(found[i].cfo_hz)) continue;
				found[i].khz = khz;
				found[i].band = scan_band(khz);
				if (!real_cell(&found[i])) continue; /* an image of a cell 16, 32 or 48 MHz away */
				details(&found[i]);
				if (found[i].weak && !found[i].nprb) continue; /* not confirmed by a MIB */
				const bool again = j < n;
				out[j] = found[i];
				P("scan: cell at %ld.%ld MHz PCI %d%s\n", (long)(khz / 1000), (long)(khz % 1000 / 100),
				  found[i].pci, found[i].nprb ? "" : " (no MIB)");
				if (found[i].xtal_ok && labs(found[i].ppb) <= SCAN_XTAL_MAX_PPB && shifts > 3) { /* the crystal is known now: a narrower search */
					(void)esp_sdr_set_freq_corr_ppb(found[i].ppb);
					shifts = 3;
					P("scan: crystal %ld ppb from this cell; offset search now +-15 kHz\n", (long)found[i].ppb);
				}
				n += !again;
				scan_live_cells = n;
				scan_ui_publish(out, n);
			}
			if (points % 100 == 99) P("scan: %ld.%ld MHz, %d cells\n", (long)(khz / 1000), (long)(khz % 1000 / 100), n);
		}
	}
	qsort(out, (size_t)n, sizeof(*out), by_khz);
	P("scan: %d points (%d not tunable), %d cells, %.0f s\n", points, unreachable, n,
	  (double)(esp_timer_get_time() - t) / 1e6);
	scan_cur_khz = scan_hi_khz;
	scan_running = 0;
	scan_live_cells = n;
	scan_ui_publish(out, n);
	return n;
}

int scan_meter_tune(int32_t khz) { return tune_khz(khz); }

/* One live signal-meter sample for the UI (the same maths as scan_lock's loop). */
int scan_meter_once(int32_t khz, int pci, int shifts, struct cell *out)
{
	struct cell f[6];
	const int n = pss_round(shifts, f, 6);
	int b = -1;
	for (int i = 0; i < n; i++)
		if ((pci < 0 || f[i].pci == pci) && (b < 0 || f[i].signal_db > f[b].signal_db)) b = i;
	if (b < 0) return 0;
	if (!real_cell(&f[b])) return -1;
	f[b].khz = khz;
	f[b].band = scan_band(khz);
	*out = f[b];
	return 1;
}

int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which)
{
	int best = -1;
	for (int i = 0; i < n; i++)
		if (cells[i].xtal_ok && (best < 0 || cells[i].signal_db > cells[best].signal_db)) best = i;
	if (best < 0) return -1;
	*which = best;
	struct cell c = cells[best];
	if (tune_khz(c.khz) != 0) return -1;
	int32_t v[4];
	int got = 0;
	for (int k = 0; k < 6 && got < 4; k++) {
		struct cell f[6];
		const int m = pss_round(3, f, 6);
		for (int i = 0; i < m; i++) {
			if (f[i].pci != c.pci) continue;
			f[i].khz = c.khz;
			details(&f[i]);
			if (f[i].xtal_ok) v[got++] = f[i].ppb;
		}
	}
	if (got == 0) return -1;
	for (int i = 1; i < got; i++) /* the median */
		for (int j = i; j > 0 && v[j] < v[j - 1]; j--) {
			const int32_t s = v[j];
			v[j] = v[j - 1];
			v[j - 1] = s;
		}
	*ppb = v[got / 2];
	return 0;
}

void scan_lock(int32_t khz, int pci, int shifts)
{
	if (tune_khz(khz) != 0) {
		P("lock: %ld kHz is out of the radio's range\n", (long)khz);
		return;
	}
	P("lock: %ld.%ld MHz, a line about every second; any key stops\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
	while (sdr_console_getc() >= 0) {
	}
	for (int s = 0; s < 600 && sdr_console_getc() < 0; s++) {
		const int64_t t = esp_timer_get_time();
		struct cell f[6];
		const int n = pss_round(shifts, f, 6);
		int b = -1;
		for (int i = 0; i < n; i++)
			if ((pci < 0 || f[i].pci == pci) && (b < 0 || f[i].signal_db > f[b].signal_db)) b = i;
		if (b < 0) {
			P("lock: no cell%s\n", pci < 0 ? "" : " with this PCI");
		} else if (!real_cell(&f[b])) {
			P("lock: PCI %3d here is an image of a cell 16, 32 or 48 MHz away\n", f[b].pci);
		} else {
			char bar[21];
			const int k = (int)fmaxf(0.0f, fminf(20.0f, f[b].snr_db));
			memset(bar, '#', (size_t)k);
			memset(bar + k, '.', (size_t)(20 - k));
			bar[20] = 0;
			P("lock: PCI %3d signal %6.1f dB (relative) SNR %5.1f dB [%s] offset %+6.0f Hz\n", f[b].pci,
			  f[b].signal_db, f[b].snr_db, bar, f[b].cfo_hz);
		}
		const int64_t left = 1000000 - (esp_timer_get_time() - t);
		if (left > 0) sdr_sleep_us((uint32_t)left);
	}
	P("lock: stopped\n");
}

/* SIB1's band, or the frequency's (no SIB1, or SIB1's 64: a band above 64). */
static int band_of(const struct cell *c) { return c->sib1 && c->si.band < 64 ? c->si.band : c->band; }

static void plmns(const struct cell *c, char *s, size_t size)
{
	size_t at = 0;
	s[0] = 0;
	for (int i = 0; i < c->si.nplmn && at + 12 < size; i++)
		at += (size_t)snprintf(s + at, size - at, "%s%03d/%0*d", i ? " " : "", c->si.plmn[i].mcc,
				       c->si.plmn[i].mnc_digits, c->si.plmn[i].mnc);
}

void scan_print(const struct cell *c, int n)
{
	const struct cell *const base = c;
	P("\n   MHz   band  PCI  type  width   ports  signal (dB, relative)  SNR (dB)  details\n");
	for (int i = 0; i < n; i++, c++) {
		char details[96] = "";
		if (c->layout >= CS_TDD_NORMAL) snprintf(details, sizeof(details), "TDD: not supported");
		else if (c->layout == CS_FDD_EXT) snprintf(details, sizeof(details), "extended CP: not supported");
		else if (!c->nprb) snprintf(details, sizeof(details), "no MIB (weak?)");
		else if (c->sib1) {
			char p[64];
			plmns(c, p, sizeof(p));
			snprintf(details, sizeof(details), "PLMN %s TAC %u cell %u%s", p, c->si.tac, c->si.cell_id,
				 c->si.barred ? " barred" : "");
		} else if (c->nprb != 50) {
			snprintf(details, sizeof(details), "details: 10 MHz cells only for now");
		} else if (c->ports != 2) {
			snprintf(details, sizeof(details), "details: 2-port cells only for now");
		} else {
			snprintf(details, sizeof(details), "no SIB1 (weak?)");
		}
		char width[24] = "-";
		if (c->nprb) snprintf(width, sizeof(width), "%g MHz", c->nprb == 6 ? 1.4 : c->nprb / 5.0);
		P("%6ld.%ld %4d  %3d  %-4s  %-7s %5s  %21.1f  %8.1f  %s\n", (long)(c->khz / 1000),
		  (long)(c->khz % 1000 / 100), band_of(c), c->pci, c->layout >= CS_TDD_NORMAL ? "TDD" : "FDD",
		  width, c->nprb ? (char[2]){(char)('0' + c->ports), 0} : "-", c->signal_db, c->snr_db, details);
	}
	P("\n");
	for (int i = 0; i < n; i++) { /* one JSON line per cell */
		const struct cell *x = base + i;
		char p[96] = "";
		size_t at = 0;
		for (int j = 0; x->sib1 && j < x->si.nplmn; j++)
			at += (size_t)snprintf(p + at, sizeof(p) - at, "%s\"%03d-%0*d\"", j ? "," : "", x->si.plmn[j].mcc,
					       x->si.plmn[j].mnc_digits, x->si.plmn[j].mnc);
		P("JSON {\"mhz\":%ld.%ld,\"band\":%d,\"pci\":%d,\"duplex\":\"%s\",\"cp\":\"%s\",\"signal_db\":%.1f,"
		  "\"snr_db\":%.1f", (long)(x->khz / 1000), (long)(x->khz % 1000 / 100), band_of(x),
		  x->pci, x->layout >= CS_TDD_NORMAL ? "TDD" : "FDD", x->layout % 2 ? "extended" : "normal",
		  x->signal_db, x->snr_db);
		if (x->nprb) P(",\"prb\":%d,\"ports\":%d,\"offset_hz\":%.0f,\"xtal_ppb\":%ld", x->nprb, x->ports, x->cfo_hz,
			       (long)x->ppb);
		if (x->sib1) P(",\"plmn\":[%s],\"tac\":%u,\"cell_id\":%u,\"barred\":%s", p, x->si.tac, x->si.cell_id,
			       x->si.barred ? "true" : "false");
		P("}\n");
	}
}

void scan_selftest(void)
{
	uint32_t *w = esp_sdr_rx_burst_words(); /* the capture bank: no 64 KB from the heap */
	static const float cfos[5] = {-45000, -12300, 0, 17400, 45000}, snrs[2] = {10, -3};
	uint32_t seed = 7;
	int bad = 0, cases = 0;
	int64_t search_us = 0, ident_us = 0;
	for (int s = 0; s < 2; s++) {
		for (int i = 0; i < 15; i++, cases++) {
			const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504, sf = i % 2 ? 5 : 0;
			const int at = 2000 + (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 13000;
			const float cfo = cfos[i % 5], noise = 150.0f / sqrtf(2.0f) * powf(10.0f, -snrs[s] / 20.0f);
			cs_synth_words(w, burst_n, at, pci, sf, cfo, 150.0f, noise, &seed);
			const int64_t t0 = esp_timer_get_time();
			struct pss_hit h;
			const int n0 = cs_decimate(w, burst_n, 0, g_x0);
			pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
			const int64_t t1 = esp_timer_get_time();
			const int n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
			struct cs_ident id;
			const int ok = cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id);
			search_us += t1 - t0;
			ident_us += esp_timer_get_time() - t1;
			const bool good = ok && id.pci == pci && id.sss.sf == sf && fabsf(id.pss.cfo_hz - cfo) < 1500.0f;
			bad += !good;
			if (!good)
				P("selftest: SNR %+.0f dB PCI %d sf %d offset %+.0f -> PCI %d sf %d offset %+.0f pss %.2f sss %.2f BAD\n",
				  snrs[s], pci, sf, cfo, id.pci, id.sss.sf, id.pss.cfo_hz, id.pss.metric, id.sss.metric);
		}
	}
	int phantoms = 0;
	for (int i = 0; i < 10; i++) {
		cs_synth_words(w, burst_n, 0, 0, 0, 0, 0, 80.0f, &seed);
		struct pss_hit h;
		struct cs_ident id;
		const int n0 = cs_decimate(w, burst_n, 0, g_x0), n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
		pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
		phantoms += cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id) != 0;
	}
	scan_selftest_cases = cases;
	scan_selftest_bad = bad;
	scan_selftest_phantoms = phantoms;
	scan_selftest_search_ms = (int)(search_us / cases / 1000);
	scan_selftest_ident_ms = (int)(ident_us / cases / 1000);
	P("selftest: %d cells, %d wrong; noise only: %d phantoms of 10; per burst: search %lld ms, identify %lld ms\n",
	  cases, bad, phantoms, (long long)(search_us / cases / 1000), (long long)(ident_us / cases / 1000));
}
