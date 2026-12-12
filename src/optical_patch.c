/* optical_patch.c -- the served optical file and slot B rows, patched
 * (optical_patch.h).
 *
 * Everything here writes RAM copies only: the generated table and the
 * lifted message templates stay untouched.
 */
#include "optical_patch.h"
#include "lens_cal.h"
#include "lens_cfg.h"
#include "lens_table.h"
#include "emount.h"
#include "emount_packets.h"
#include <string.h>

#define OPTICAL_FILE_LEN 296u

static uint8_t served[OPTICAL_FILE_LEN];

/* The 6 words of one type 0 row, little-endian. */
static void patch_row(unsigned off, uint16_t v)
{
	unsigned w;

	for (w = 0; w < 6; w++) {
		served[off + 2u * w]     = (uint8_t)v;
		served[off + 2u * w + 1u] = (uint8_t)(v >> 8);
	}
}

uint8_t optical_patch_slot_b(uint16_t focal, uint16_t t0)
{
	unsigned nib;

	if (t0 == 0) {
		return 0x24;            /* p 1.0, the template's value */
	}
	/* round(p*4) = round(t0 / (focal*4)), half up, then clamp 1..7. */
	nib = (2u * t0 + 4u * focal) / (8u * focal);
	if (nib < 1u) {
		nib = 1u;
	}
	if (nib > 7u) {
		nib = 7u;
	}
	return (uint8_t)(0x20u | nib);
}

void optical_patch_build(uint8_t idx)
{
	uint16_t focal = lens_table[idx].focal_mm;
	uint16_t t0 = lens_cal_effective_type0(lens_table[idx].select_av);

	memcpy(served, lens_table[idx].optical, sizeof served);
	if (t0 != 0) {
		/* the closest row keeps the generated gap to the infinity
		 * row: extension 4.5 mm x 15 counts. */
		uint16_t near0 = (uint16_t)(t0 + 67u);
		unsigned w;
		uint32_t cw = 0;

		patch_row(OPT_T0_NEAR, near0);
		patch_row(OPT_T0_INF, t0);
		patch_row(OPT_T0_END_NEAR, near0);
		patch_row(OPT_T0_END_INF, t0);
		for (w = 0; w + 4 <= OPTICAL_FILE_LEN - 4u; w += 4) {
			cw ^= (uint32_t)served[w]
			    | (uint32_t)served[w + 1] << 8
			    | (uint32_t)served[w + 2] << 16
			    | (uint32_t)served[w + 3] << 24;
		}
		served[OPTICAL_FILE_LEN - 4] = (uint8_t)cw;
		served[OPTICAL_FILE_LEN - 3] = (uint8_t)(cw >> 8);
		served[OPTICAL_FILE_LEN - 2] = (uint8_t)(cw >> 16);
		served[OPTICAL_FILE_LEN - 1] = (uint8_t)(cw >> 24);

		{
			uint8_t b = optical_patch_slot_b(focal, t0);

			em_msg_05[EM05_SLOT_B] = b;
			em_msg_28[EM28_SLOT_B] = b;
			em_msg_35[EM35_SLOT_B] = b;
		}
	}
	em_optical_file = served;
}

const uint8_t *optical_patch_file(void)
{
	return served;
}
