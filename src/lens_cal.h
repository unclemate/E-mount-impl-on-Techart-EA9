/* lens_cal.h -- the exit-pupil calibration sweep.
 *
 * The optical file's type 0 rows (exit-pupil distance) decide which
 * phase-detect pupil calibration the body picks; the right values are
 * quantized by the body's internal table and can only be found on the
 * camera.  This module sweeps one candidate value per boot across a
 * fixed 10 s scoring window, keeps the best, and journals the winner
 * per dial slot (cfg.h CFG_TYPE_CAL / CFG_TYPE_CALRES, keyed by the
 * slot's select_av).
 *
 * THE GESTURE: dial f/32 (EM_CAL_AV) and take one picture -- after
 * having shot normally on the lens's preset, so the sweep binds to the
 * preset that was active just before entry.  f/32 is not a lens preset
 * (lens_table.h).  The entry clears a pending hardware-version toggle
 * so one restart never does both.
 *
 * THE SWEEP: stage 1 serves 650, 500, 900, 1200, 1600 (counts, about
 * exit pupil 40/31/56/75/100 mm at ~16 counts/mm); stage 2 refines
 * around the stage-1 winner with best-100 and best+100.  Each window
 * scores the body's focus traffic (see lens_cal.c for the formula);
 * the winner is the lowest score, ties going to the earliest candidate
 * -- the schedule runs nearest the physical anchor first for exactly
 * that reason.  A window with fewer than 6 absolute moves is INVALID
 * and burns a retry; three retries advance unscored.  A sweep left
 * alone resolves itself after 20 idle boots.
 *
 * WHILE A SWEEP IS ACTIVE for the mounted focal, lens_cal_effective_type0()
 * serves the current candidate; afterwards, the journaled winner; else 0
 * -- "no override", the caller uses the table value.
 */
#ifndef LENS_CAL_H
#define LENS_CAL_H
#include <stdint.h>

/* Reads the in-flight sweep, if any.  After lens_cfg_boot. */
void lens_cal_boot(void);

/* The f/32 entry gesture: 1 if this started a sweep for the currently
 * selected preset's focal length. */
int lens_cal_entry(uint16_t av);

/* The type 0 value to serve for `focal_mm`, or 0 for "use the table". */
uint16_t lens_cal_effective_type0(uint16_t key);

/* The scoring window, fed by emount.c beside its existing record
 * accounting.  Absolute mode-0 targets only (0x7FFF never reaches here);
 * note_abort is a servo segment the body's Stop cut short.  Everything is
 * a no-op unless a sweep is active and the window is open. */
void lens_cal_note_move(uint16_t target);
void lens_cal_note_abort(void);
void lens_cal_note_retarget(void);
void lens_cal_note_stop(void);
void lens_cal_note_scan(void);
void lens_cal_tick(uint32_t ms);

/* 1 from the first note_move of a boot until the window closes 10 s
 * later. */
int lens_cal_window_open(void);

/* Set when a window closed and its result is persisted in RAM: main's
 * loop sees it through em_restart_due and runs lens_restart, which
 * flushes (below) and then raises XDETECT. */
extern volatile uint8_t lens_cal_restart;

/* The deferred flash writes (see lens_cal.c: the close runs in the
 * chip-select interrupt and must not erase there).  Call from main
 * context -- lens_restart does, before raising XDETECT; it also emits
 * the debug-trail page. */
void lens_cal_flush(void);

/* What one scoring window saw, for the debug trail (main.c writes the CAL
 * page); NULL in every configuration that does not want it. */
struct lens_cal_report {
	uint16_t focal, candidate, score;
	uint16_t moves, aborts, retargets, flips, stops;
	uint8_t  status;        /* 0 scored, 1 INVALID, 2 retries exhausted, 3 journal full */
};
extern void (*lens_cal_report_cb)(const struct lens_cal_report *r);

#endif /* LENS_CAL_H */
