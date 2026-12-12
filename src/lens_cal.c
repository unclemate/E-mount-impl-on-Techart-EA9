/* lens_cal.c -- the exit-pupil calibration sweep (lens_cal.h).
 *
 * Pure integer logic; the only I/O is the cfg records, so the host tests
 * run this file unmodified against the shim's RAM flash.
 */
#include "lens_cal.h"
#include "cfg.h"
#include "emount.h"
#include "lens_cfg.h"
#include "lens_table.h"

#define WINDOW_MS    10000u
#define MIN_MOVES    3u          /* fewer: INVALID, the candidate is retried.  Was 6: an
                                   * A7M3 half-press pan turns in only ~5 absolute
                                   * targets per 10 s window, and every window read
                                   * INVALID (measured, dumps/cal.bin 2026-12-07). */
#define MAX_RETRIES  3u          /* INVALID x3 advances the candidate unscored */
#define IDLE_BOOTS   20u         /* boots with no scored window: sweep dies */
#define STAGE1_N     7u
#define SCHEDULE_N   9u          /* stage 1 + two refinements */
#define SCORE_CAP    0xFFFFu
#define SENTINEL     0x7FFFu

/* The stage-1 schedule, nearest the physical anchor first: ties in score
 * go to the earliest candidate, so the most plausible value wins them. */
/* Wider than the first sweep: the 35 mm round converged to 650 but the
 * off-centre tracking stayed mediocre, so the optimum may sit outside
 * the old bracket -- 300 counts is ~19 mm (a very short exit pupil),
 * 2200 ~ 137 mm. */
static const uint16_t stage1[STAGE1_N] = { 650, 500, 900, 1200, 1600, 300, 2200 };

static uint8_t  sweep;          /* a sweep is in flight */
static uint16_t s_focal;        /* the focal the sweep is bound to, mm */
static uint16_t s_key;          /* the journal key: the slot's select_av */
static uint8_t  s_idx;          /* 0..SCHEDULE_N-1: the candidate being served */
static uint8_t  s_retries;      /* consecutive INVALID windows */
static uint8_t  s_idle;         /* consecutive boots with no scored window */
static uint16_t s_best;         /* the best value so far */
static uint16_t s_best_score;
static uint16_t s2[2];          /* the stage-2 refinements, frozen at entry */

/* Flash writes are deferred to lens_cal_flush(): close_window runs in the
 * chip-select interrupt (emount.c on_cs_edge -> em_rx_drain), and an erase
 * there stalls the CPU for milliseconds -- frames are lost, exactly in the
 * AF-C session being scored.  The main loop's restart path flushes before
 * raising XDETECT (main.c lens_restart), where flash writes are already
 * sanctioned. */
static uint8_t  s_flush_state;  /* the sweep row changed: cfg_write2 due */
static uint8_t  s_flush_fin;    /* the sweep finished: journal + clear due */
static uint8_t  s_jrnl_full;    /* the journal row had no room */
static uint8_t  s_rep_pending;  /* a window closed: report due */
static uint8_t  s_rep_status;
static uint16_t s_rep_cand;     /* the candidate the closed window served */

/* The window. */
static uint8_t  win_open;
static uint8_t  win_timed;      /* the first tick after opening starts it */
static uint32_t win_start_ms;
static uint16_t moves, aborts, retargets, flips, stops;
static uint16_t last_target;    /* last accepted target */
static uint8_t  have_target;
static int8_t   last_dir;       /* -1 down, +1 up */

volatile uint8_t lens_cal_restart;
void (*lens_cal_report_cb)(const struct lens_cal_report *r);

static uint16_t candidate(uint8_t idx);

/* Emit the closed window to the debug trail -- called from flush(), in
 * main context, like every other page write. */
static void report_emit(void)
{
	if (s_rep_pending && lens_cal_report_cb) {
		struct lens_cal_report r;

		r.focal      = s_focal;
		r.candidate  = s_rep_cand;
		r.score      = s_best_score;
		r.moves      = moves;
		r.aborts     = aborts;
		r.retargets  = retargets;
		r.flips      = flips;
		r.stops      = stops;
		r.status     = s_jrnl_full ? 3u : s_rep_status;
		lens_cal_report_cb(&r);
	}
	s_rep_pending = 0;
}

static uint16_t candidate(uint8_t idx)
{
	if (idx >= SCHEDULE_N) {
		return s_best;          /* finished: keep serving the best */
	}
	if (idx < STAGE1_N) {
		return stage1[idx];
	}
	return s2[idx - STAGE1_N];
}

/* v1 = focal | idx<<9 | retries<<12 | idle<<14 | best<<19, v2 = score. */
static void persist(void)
{
	uint32_t v1 = (uint32_t)s_focal
	            | (uint32_t)s_idx << 9
	            | (uint32_t)s_retries << 13
	            | (uint32_t)s_idle << 15
	            | (uint32_t)s_best << 20;

	cfg_write2(CFG_TYPE_CAL, v1, s_best_score);
}

static void unpack(uint32_t v1, uint32_t v2)
{
	s_focal      = (uint16_t)(v1 & 0x1FFu);
	s_idx        = (uint8_t)((v1 >> 9) & 0xFu);
	s_retries    = (uint8_t)((v1 >> 13) & 3u);
	s_idle       = (uint8_t)((v1 >> 15) & 31u);
	s_best       = (uint16_t)((v1 >> 20) & 0x7FFu);
	s_best_score = (uint16_t)v2;
}

static void freeze_stage2(void)
{
	s2[0] = (uint16_t)(s_best >= 100u ? s_best - 100u : 200u);
	s2[1] = (uint16_t)(s_best + 100u <= 4095u ? s_best + 100u : 4095u);
}

/* The schedule is exhausted: flag the journal write (flush does it), clear
 * the in-flight row, stop.  A sweep that never scored a window journals
 * nothing -- its s_best is still the entry default, a guess. */
static void finish(void)
{
	s_flush_fin = 1;
	sweep = 0;
	lens_cal_restart = 1;
}

/* Advance to the next candidate; 1 if the sweep went on, 0 if it ended. */
static int advance(void)
{
	s_retries = 0;
	if (++s_idx >= SCHEDULE_N) {
		return 0;
	}
	if (s_idx == STAGE1_N) {
		freeze_stage2();
	}
	return 1;
}

/* The window closed: score it and move the sweep on. */
static void close_window(void)
{
	uint32_t score;
	uint16_t cand = candidate(s_idx);

	win_open = 0;
	s_rep_cand = cand;
	s_rep_pending = 1;
	if (moves < MIN_MOVES) {
		/* INVALID: the same candidate is served again; three of
		 * these in a row advance unscored, so a focal the user
		 * never shoots cannot wedge the sweep. */
		if (++s_retries >= MAX_RETRIES && advance()) {
			persist();
			lens_cal_restart = 1;
		} else if (s_retries >= MAX_RETRIES) {
			finish();
		} else {
			/* same candidate: no restart is needed */
		}
		s_flush_state = 1;
		s_rep_status = s_retries == 0 ? 2u : 1u;
		return;
	}

	/* retargets are NOT in the score: two sweeps on the 35 mm scored
	 * 650 at 211 and 900 at 207, and retargets (164 in one window)
	 * dominate the faults while tracking the body's rhythm, not the
	 * candidate -- they made the winner noise.  Oscillation (flips)
	 * and Stop-cut aborts are what a wrong pupil declaration causes. */
	score = (4u * (uint32_t)aborts
	         + 2u * (uint32_t)flips + (uint32_t)stops) * 100u / moves;
	if (moves > 200u) {
		score += moves - 200u;
	}
	if (score > SCORE_CAP) {
		score = SCORE_CAP;
	}
	if (score < s_best_score) {
		/* strictly lower wins: ties keep the earlier candidate. */
		s_best = cand;
		s_best_score = (uint16_t)score;
	}
	/* s_idle is deliberately NOT reset here: a scored window is not
	 * evidence of a deliberate sweep.  While a forgotten sweep is being
	 * shot with, every window close would restart the lens otherwise,
	 * and the reset would make the sweep immortal -- measured as the
	 * AFS black screen (a resumed 75 mm sweep restarting the lens
	 * session every WINDOW_MS). */
	if (!advance()) {
		finish();
		s_rep_status = 0u;
		return;
	}
	s_flush_state = 1;
	s_rep_status = 0u;
	lens_cal_restart = 1;
}

void lens_cal_boot(void)
{
	uint32_t v1, v2;

	win_open = 0;
	win_timed = 0;
	moves = aborts = retargets = flips = stops = 0;
	have_target = 0;
	if (!cfg_read2(CFG_TYPE_CAL, &v1, &v2)) {
		sweep = 0;
		return;
	}
	unpack(v1, v2);
	/* the journal key must be the SWEPT slot's, not whichever slot is
	 * selected now: the dial may have moved while powered off.  Bind it
	 * through the persisted s_focal; if that focal was since patched
	 * away, the sweep's identity is unrecoverable -- retire it. */
	s_key = 0;
	for (unsigned i = 0; i < LENS_TABLE_N; i++) {
		if (lens_table[i].focal_mm == s_focal) {
			s_key = lens_table[i].select_av;
			break;
		}
	}
	{
		uint16_t v;

		/* a winner already journaled for this key: the resumed
		 * sweep has nothing left to find, and its window-close
		 * lens restarts would hijack ordinary shooting (measured:
		 * the AFS black screen).  Retire it. */
		if (s_key == 0 || cfg_cal_get(s_key, &v)) {
			cfg_clear(CFG_TYPE_CAL);
			sweep = 0;
			return;
		}
	}
	sweep = 1;
	lens_cal_restart = 0;
	if (s_idx >= STAGE1_N) {
		/* the refinements are RAM-only; a boot that resumes the
		 * sweep mid-stage-2 recomputes them from the best so far
		 * -- without this the candidates served were 0, and a
		 * finish journaled 0 as the winner (measured). */
		freeze_stage2();
	}
	if (++s_idle > IDLE_BOOTS) {
		/* left alone for too long: keep the best so far, if any
		 * window ever scored, and stop. */
		if (s_best_score != SCORE_CAP) {
			cfg_cal_put(s_key, s_best);
		}
		cfg_clear(CFG_TYPE_CAL);
		sweep = 0;
		return;
	}
	persist();
}

/* The deferred flash writes, called from main context: the restart path
 * (main.c lens_restart) before raising XDETECT, so a finished sweep is
 * in flash before the body cuts the power. */
void lens_cal_flush(void)
{
	if (s_flush_state) {
		s_flush_state = 0;
		persist();
	}
	if (s_flush_fin) {
		s_flush_fin = 0;
		if (s_best_score != SCORE_CAP) {
			if (!cfg_cal_put(s_key, s_best)) {
				s_jrnl_full = 1;
			}
		}
		cfg_clear(CFG_TYPE_CAL);
	}
	report_emit();
}

int lens_cal_entry(uint16_t av)
{
	if (av != EM_CAL_AV || sweep) {
		return 0;
	}
	/* the gesture must not also flip the hardware version (main.c
	 * commits both through the same restart path). */
	lens_hw_toggle = 0;
	s_focal = lens_cfg_selected_focal_mm();
	s_key = lens_cfg_selected_select_av();
	s_idx = 0;
	s_retries = 0;
	s_idle = 0;
	s_best = stage1[0];
	s_best_score = SCORE_CAP;       /* any scored window beats "none" */
	sweep = 1;
	win_open = 0;
	win_timed = 0;
	moves = aborts = retargets = flips = stops = 0;
	have_target = 0;
	s_flush_state = 1;
	return 1;
}

uint16_t lens_cal_effective_type0(uint16_t key)
{
	uint16_t v;

	if (sweep && key == s_key) {
		return candidate(s_idx);
	}
	if (cfg_cal_get(key, &v)) {
		return v;
	}
	return 0;
}

int lens_cal_window_open(void)
{
	return win_open;
}

void lens_cal_tick(uint32_t ms)
{
	if (!win_open) {
		return;
	}
	if (!win_timed) {
		win_start_ms = ms;
		win_timed = 1;
		return;
	}
	if (ms - win_start_ms >= WINDOW_MS) {
		close_window();
	}
}

void lens_cal_note_move(uint16_t target)
{
	int16_t d;

	if (!sweep || target == SENTINEL) {
		return;
	}
	win_open = 1;
	if (moves < 0xFFFF) {
		moves++;
	}
	if (have_target) {
		d = (int16_t)(target - last_target);
		if (d > 8 || d < -8) {
			int8_t dir = (d > 0) ? 1 : -1;

			if (dir != last_dir) {
				/* the first direction sets the baseline;
				 * only changes after it are flips. */
				if (last_dir != 0 && flips < 0xFFFF) {
					flips++;
				}
				last_dir = dir;
			}
		}
	} else {
		last_dir = 0;
	}
	have_target = 1;
	last_target = target;
}

void lens_cal_note_abort(void)
{
	if (win_open && aborts < 0xFFFF) {
		aborts++;
	}
}

void lens_cal_note_retarget(void)
{
	if (win_open && retargets < 0xFFFF) {
		retargets++;
	}
}

void lens_cal_note_stop(void)
{
	if (win_open && stops < 0xFFFF) {
		stops++;
	}
}

void lens_cal_note_scan(void)
{
	/* scans are not in the score: an AF-C session escalates to Scan on
	 * every loss, and the flip/abort terms already carry that. */
}
