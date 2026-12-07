/* optical_patch.h -- the served optical file and slot B rows, patched.
 *
 * At boot the selected preset's optical file is copied into RAM and, when
 * an exit-pupil calibration value exists for its focal length (lens_cal.h),
 * every type 0 row is overwritten with the effective value and the file's
 * check word recomputed.  The same value moves the slot B row (0x05
 * pl[38..43], 0x28 pl[17..22], 0x35 pl[20..25] -- the same splice in all
 * three, and 0x28/0x35 overwrite 0x05 at every capture) so the two
 * declarations never contradict each other.
 *
 * lens_table[] and the em_msg_* templates' .data images are never written;
 * only the RAM copies are.
 */
#ifndef OPTICAL_PATCH_H
#define OPTICAL_PATCH_H
#include <stdint.h>

/* Type 0 row offsets inside the 296-byte file, measured on the
 * generator's output: ED data at 26, an 8-byte header, then six 34-byte
 * blocks -- a 4-word pre, then 12 value words (closest row, then
 * infinity).  Block 0 is the type 0 pair, block 3 the end-marker's.
 * Measured, not derived: the first derivation was off by two bytes and
 * every word it checked matched, because the writes and the assertions
 * shared the same error -- near[0] stayed stale and the type 1 block's
 * header took the patch. */
#define OPT_T0_NEAR      42u    /* closest row, 6 words */
#define OPT_T0_INF       54u    /* infinity row, 6 words */
#define OPT_T0_END_NEAR 144u
#define OPT_T0_END_INF  156u

/* Slot B row offsets: the row's first byte (the type/exponent byte) in
 * each message's payload (emount_packets.c header, lines 10-12). */
#define EM05_SLOT_B  44u  /* pl[38] -- the arrays carry a 6-byte frame header */
#define EM28_SLOT_B  23u  /* pl[17] */
#define EM35_SLOT_B  26u  /* pl[20] */

/* Copies preset `idx` into the RAM image, patches it with the focal's
 * effective type 0 (lens_cal_effective_type0; 0 = no override, the table
 * value stands), recomputes the check word, points em_optical_file at the
 * image, and patches the three slot B rows.  After lens_cfg_apply. */
void optical_patch_build(uint8_t idx);

/* The image 0x3B pages are served from. */
const uint8_t *optical_patch_file(void);

/* The slot B row's first byte for an effective type 0 of `t0` counts at
 * `focal` mm: a flat type 0 row, v0 zero, exponent nibble = round(p*4)
 * with p = t0*16/focal/256 clamped to 1..7 -- the zero-value encoding the
 * protocol docs verified on real bodies (0x22/0x24/0x26 = p 0.5/1.0/1.5).
 * t0 == 0 gives 0x24 (p 1.0), the template's existing value. */
uint8_t optical_patch_slot_b(uint16_t focal, uint16_t t0);

#endif /* OPTICAL_PATCH_H */
