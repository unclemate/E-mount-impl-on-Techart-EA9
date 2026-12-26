/* cfg.h -- persistent configuration in flash, one erase row per type.
 *
 * Row layout (at NVM_CFG_BASE + slot * 256):
 *
 *   +0  type    four ASCII characters, e.g. "HOME"
 *   +4  value
 *   +8  value   the same again
 *
 * A record is valid only when the type matches and both copies agree, so a
 * blank row (all 0xFF), a write cut off by power loss, or a row of another
 * type all read as "not set".  Read it back with
 *
 *   ea9flash.py --dump 0x1c000:0x1000   (the whole 16-row region, incl. CAL/CALR)
 *
 * Rows: 0 unused (an old HOME), 1 LENS, 2 HOME, 3 HW, 4 CAL (the exit-pupil
 * sweep in flight), 5 CALR (the per-focal results journal), 6..14 the host's
 * NAM2 name table, 15 the host's DFS2 defocus-scale table.
 */
#ifndef CFG_H
#define CFG_H
#include <stdint.h>

#define CFG_FOURCC(a, b, c, d) ((uint32_t)(a) | (uint32_t)(b) << 8 \
                                | (uint32_t)(c) << 16 | (uint32_t)(d) << 24)

/* Raw 14-bit encoder reading at the infinity end stop. */
#define CFG_TYPE_HOME   CFG_FOURCC('H', 'O', 'M', 'E')

/* The lens preset in use, an index into lens_table[] (lens_cfg.h).  Was
 * 'LENS' over the old 8-entry updater block; rekeyed so a field device's
 * old row -- an index into a different table -- is never reinterpreted. */
#define CFG_TYPE_LENS   CFG_FOURCC('L', 'E', 'N', '2')

/* The hardware version the user chose, 1 or 2 (lens_cfg.h).  Absent reads
 * as 2.  Bit 8 is the gesture seen latch, bits 9-10 the manual mode (1 =
 * macro/near, 2 = infinity; lens_cfg.c).  Bits 11-13 are the host-written
 * per-gesture disable flags (1 = off, absent/0 = enabled):
 *   bit 11  f/1.1 manual focus (infinity)
 *   bit 12  f/1.3 manual macro focus
 *   bit 13  f/1.4 identity toggle (native <-> stock)
 * A host-written row carries the version and these flags alone -- all
 * latches clear; the firmware keeps the flags when it rewrites the row. */
#define CFG_TYPE_HW     CFG_FOURCC('H', 'W', 'V', '2')
#define HW_GESTURE_INF_OFF       (1u << 11)
#define HW_GESTURE_MACRO_OFF     (1u << 12)
#define HW_GESTURE_IDENTITY_OFF  (1u << 13)
#define HW_GESTURE_OFF_MASK      (HW_GESTURE_INF_OFF | HW_GESTURE_MACRO_OFF \
                                  | HW_GESTURE_IDENTITY_OFF)

/* The exit-pupil sweep in flight (lens_cal.h): v1 packs the sweep state,
 * v2 the best score so far. */
#define CFG_TYPE_CAL    CFG_FOURCC('C', 'A', 'L', '2')

/* Per-slot calibration winners, an append-only journal: entries of two
 * words, {key u16, value u16}, keyed by the slot's dial select_av (>4095)
 * -- a slot keeps its calibration when the host patches its focal.  Old
 * entries keyed by focal (<1000) can never collide and read as absent.
 * No type word -- the entries describe themselves, from word 0.  The row
 * is erased once and then only appended to -- NOR programming clears
 * bits, so an append needs no erase and a torn entry reads as blank. */
#define CFG_TYPE_CALRES CFG_FOURCC('C', 'A', 'L', 'R')

/* Per-focal lens names, written and read by the ea9up host tool -- the
 * firmware never interprets this record, it only leaves the rows alone.
 * Rows 6..14, each `[NAM2, entry...]` with up to three entries of 17 words:
 * the focal as u32, then 64 name bytes, NUL-padded (see core/src/cfg.rs in
 * the ea9up repository, the format's home).  cfg_slot refuses these types,
 * so no firmware write can ever collide with a host-written name table. */
#define CFG_TYPE_NAME   CFG_FOURCC('N', 'A', 'M', '2')

/* Per-focal one-shot defocus scales, written and read by the ea9up host
 * tool, mirroring the NAM2 table: row 15, `[DFS2, entry...]` with 27
 * entries of two words -- the focal as u32, then the scale as u32; a
 * scale of 0 (or an absent entry, or the row blank) reads as "use the
 * compiled-in EM_DEFOCUS_SCALE_TABLE".  cfg_slot refuses the type, so no
 * firmware write can clobber it (see core/src/cfg.rs, the format's home). */
#define CFG_TYPE_SCALE  CFG_FOURCC('D', 'F', 'S', '2')

/* 1 and *value set if a valid record exists, else 0. */
int  cfg_read(uint32_t type, uint32_t *value);

/* The identity toggle's boot record (lens_cfg.c): 1 native, 0 stock.
 * It lives in slot 0 -- the row cfg_slot() refuses to every other type,
 * whose stale pre-replace HOME value is never read -- under its own type
 * word, so it costs no row of the 16 and no host record can collide.
 * Absent reads as 1: a fresh flash serves the native surface. */
#define CFG_TYPE_IDENTITY CFG_FOURCC('I', 'D', 'E', '1')
int  cfg_identity_read(void);
void cfg_identity_write(int native);

/* Erases and rewrites the type's row -- unless it already holds this value,
 * so calling it with an unchanged value costs no erase cycle. */
void cfg_write(uint32_t type, uint32_t value);

/* Makes the type's record read as "not set", by programming its type word to
 * 0 -- no erase.  Nothing if it is not set already. */
void cfg_clear(uint32_t type);

/* Two-value form of the record above, for the sweep state: layout
 * type, v1, v1, v2, v2; valid only when both pairs agree, so a write cut
 * off between them reads as "not set". */
int  cfg_read2(uint32_t type, uint32_t *v1, uint32_t *v2);
void cfg_write2(uint32_t type, uint32_t v1, uint32_t v2);

/* The CALR journal.  put appends {key, value} to the row (latest wins)
 * and returns 1; 0 = the row is full -- the caller must surface that,
 * not swallow it.  get scans for the last entry of `key`, 0 = none. */
int  cfg_cal_put(uint16_t key, uint16_t value);
int  cfg_cal_get(uint16_t key, uint16_t *value);

/* The host's NAM2 name table (CFG_TYPE_NAME, rows 6..14): copies the name
 * recorded for the dial code `key` into `out` (NUL-terminated, at most
 * 63 chars + NUL; `out` needs 64 bytes) and returns 1; 0 = no name for
 * that entry.  The table is host-written; the firmware only reads it. */
int  cfg_name_get(uint16_t key, char *out);

/* The host's DFS2 scale table (CFG_TYPE_SCALE, row 15): the one-shot
 * defocus scale recorded for the dial code `key` and returns 1; 0 = none
 * recorded (the caller falls back to its compiled-in table).  Host-written;
 * the firmware only reads it. */
int  cfg_scale_get(uint16_t key, uint16_t *value);

/* One-boot migration of the NAM2/DFS2 keys: rows still keyed by focal
 * length (ea9up up to v0.2) are rewritten keyed by the entry's dial code.
 * Call once at boot, before anything reads the tables. */
void cfg_migrate_focal_keys(void);

/* ---- the hardware port (nvm.c on the chip, shim.c on the host) ----
 *
 * cfg.c holds the record logic and only these three calls touch flash, so
 * the logic compiles and tests unmodified on the host. */
#define CFG_ROW_WORDS 64u                  /* one 256-byte row of u32 */

/* The row's words: blank words read 0xFFFFFFFF. */
const volatile uint32_t *cfgp_row(unsigned slot);
/* Erases the row back to blank. */
void cfgp_erase(unsigned slot);
/* Programs `n` words at `word_off`.  Only 1 -> 0 transitions are real in
 * NOR flash; the caller never relies on 0 -> 1. */
void cfgp_write(unsigned slot, unsigned word_off, const uint32_t *w, unsigned n);

#endif
