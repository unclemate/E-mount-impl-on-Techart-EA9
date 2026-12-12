#include "lens_cfg.h"
#include "cfg.h"
#include "emount.h"
#include "emount_packets.h"
#include "lens_table.h"
#include "optical_file.h"

/* Message 0x3F's name field: pl[1..63], frame offsets 7..69; pl[64] stays NUL. */
#define EM3F_NAME     7u
#define EM3F_NAME_LEN 64u

/* Message 0x07's lens ID, pl[9..10] = frame offsets 15..16, u16 LE. */
#define EM07_LENS_ID 15u

static uint8_t          g_boot_idx;     /* the entry booted with */
static volatile uint8_t g_sel_idx;      /* the entry last chosen */
static uint8_t          g_hw_version = 2;
static uint8_t          g_hw_seen;      /* the last 0x1B was the switch code */
static uint8_t          g_hw_used;      /* the switch already fired this boot: further shots
                                         * at f/1.2 do nothing until the next power-on, so a
                                         * stray dial touch cannot flip the hardware version */
volatile uint8_t        lens_changed;
volatile uint8_t        lens_hw_toggle;

uint8_t lens_cfg_hw_version(void)
{
	return g_hw_version;
}

uint16_t lens_cfg_selected_focal_mm(void)
{
	return lens_table[g_sel_idx].focal_mm;
}

uint16_t lens_cfg_selected_select_av(void)
{
	return lens_table[g_sel_idx].select_av;
}

uint8_t lens_cfg_booted_idx(void)
{
	return g_boot_idx;
}

void lens_cfg_boot(void)
{
	uint32_t idx = LENS_DEFAULT_IDX;
	uint32_t hw;

	/* Bit 8 is the switch latch: the dial was last seen at f/1.2.  Saved
	 * with the version because the flip restarts the adapter (XDETECT
	 * up, body cuts power) -- a RAM-only latch would die there, and
	 * every shot at f/1.2 would toggle once more. */
	g_hw_used = 0;                       /* every power-on re-arms the switch */
	if (cfg_read(CFG_TYPE_HW, &hw) && ((hw & 0xFFu) == 1u
	                                   || (hw & 0xFFu) == 2u)) {
		g_hw_version = (uint8_t)(hw & 0xFFu);
		g_hw_seen    = (uint8_t)((hw >> 8) & 1u);
	} else {
		g_hw_version = 2u;
		g_hw_seen    = 0u;
	}
	if (!cfg_read(CFG_TYPE_LENS, &idx) || idx >= LENS_TABLE_N) {
		idx = LENS_DEFAULT_IDX;
		lens_cfg_select((uint8_t)idx);
	}
	g_boot_idx = (uint8_t)idx;
	g_sel_idx  = (uint8_t)idx;
	lens_cfg_apply((uint8_t)idx);
}

void lens_cfg_request(uint16_t av)
{
	uint8_t i;

	/* THE HARDWARE SWITCH, f/1.2.  The boot's first shot at f/1.2 toggles
	 * v1 <-> v2; the seen latch makes holding the dial arm once, not
	 * once per frame, and g_hw_used keeps every later shot this boot
	 * from doing anything -- to switch again, power off and on, then
	 * dial f/1.2 and shoot. */
	if (av == EM_HW_SWITCH_AV) {
		if (!g_hw_seen && !g_hw_used) {
			g_hw_seen      = 1;
			lens_hw_toggle = 1;
		}
		return;
	}
	g_hw_seen = 0;

	for (i = 0; i < LENS_TABLE_N; i++) {
		if (av == lens_table[i].select_av) {
			break;
		}
	}
	if (i >= LENS_TABLE_N || i == g_sel_idx) {
		return;
	}
	g_sel_idx    = i;
	lens_changed = (i != g_boot_idx);
}

void lens_cfg_commit(void)
{
	if (lens_hw_toggle) {
		g_hw_version = (uint8_t)(g_hw_version == 1u ? 2u : 1u);
		g_hw_seen    = 1;
		g_hw_used    = 1;
		cfg_write(CFG_TYPE_HW, (uint32_t)g_hw_version | 0x100u);
		lens_hw_toggle = 0;
	}
	lens_cfg_select(g_sel_idx);
}

void lens_cfg_select(uint8_t idx)
{
	cfg_write(CFG_TYPE_LENS, idx);
}

void lens_cfg_apply(uint8_t idx)
{
	const struct lens_entry *l = &lens_table[idx];
	unsigned i;
	char c = 1;

	uint16_t id = (uint16_t)(em_msg_07[EM07_LENS_ID]
	                         | (em_msg_07[EM07_LENS_ID + 1u] << 8)) + idx;

	em_msg_07[EM07_LENS_ID]      = (uint8_t)id;
	em_msg_07[EM07_LENS_ID + 1u] = (uint8_t)(id >> 8);
	em_focal_mm10  = (uint16_t)(l->focal_mm * 10u);
	em_optical_file = l->optical;
	for (i = 0; i < EM3F_NAME_LEN; i++) {
		if (c) {
			c = l->name[i];
		}
		em_msg_3F[EM3F_NAME + i] = (uint8_t)c;
	}
	/* A host-written name for this focal (the ea9up NAM2 table) is what
	 * the user chose -- it wins over the compiled-in entry, and the body
	 * reports it as the lens name, i.e. what EXIF LensModel records. */
	{
		char host[64];              /* EM3F_NAME_LEN */

		if (cfg_name_get(l->focal_mm, host)) {
			for (i = 0; i < EM3F_NAME_LEN; i++) {
				em_msg_3F[EM3F_NAME + i] = (uint8_t)host[i];
			}
		}
	}
}
