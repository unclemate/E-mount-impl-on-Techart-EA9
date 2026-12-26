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
static uint16_t         g_applied_av;   /* the applied entry's dial code: the
                                         * cfg tables' key -- g_sel_idx moves
                                         * at the dial request, before the
                                         * restart applies the new entry, so
                                         * readers mid-switch must not use it */
static uint8_t          g_hw_version = 2;
static uint8_t          g_gesture_off;  /* HW bits 11-13: 1 = gesture disabled */
static uint8_t          g_mode;         /* 0 none, 1 macro/near, 2 infinity (HW bits 9-10) */
static uint8_t          g_armed_mode;   /* the gesture code the dial armed */
static uint8_t          g_hw_seen;      /* the last 0x1B was the switch code */
static uint8_t          g_identity = 1u; /* 1 native, 0 stock (cfg_identity_read) */
static uint8_t          g_ring_seen;    /* the dial was seen away from f/1.4 this
                                         * power session: the arrival edge that
                                         * arms the identity toggle */
volatile uint8_t        lens_changed;
volatile uint8_t        lens_hw_toggle;
volatile uint8_t        lens_identity_toggle;

uint8_t lens_cfg_hw_version(void)
{
	return g_hw_version;
}

uint8_t lens_cfg_identity(void)
{
	return g_identity;
}

uint8_t lens_cfg_macro_enabled(void)
{
	return (g_gesture_off & (HW_GESTURE_MACRO_OFF >> 11)) == 0u;
}

uint8_t lens_cfg_infinity_enabled(void)
{
	return (g_gesture_off & (HW_GESTURE_INF_OFF >> 11)) == 0u;
}

uint8_t lens_cfg_identity_enabled(void)
{
	return (g_gesture_off & (HW_GESTURE_IDENTITY_OFF >> 11)) == 0u;
}

uint8_t lens_cfg_macro(void)
{
	return g_mode != 0u;                /* any manual mode gates the motor */
}

uint8_t lens_cfg_mode(void)
{
	return g_mode;
}

uint16_t lens_cfg_selected_focal_mm(void)
{
	return lens_table[g_sel_idx].focal_mm;
}

uint16_t lens_cfg_selected_select_av(void)
{
	return lens_table[g_sel_idx].select_av;
}

uint16_t lens_cfg_applied_select_av(void)
{
	return g_applied_av;
}

uint8_t lens_cfg_booted_idx(void)
{
	return g_boot_idx;
}

void lens_cfg_boot(void)
{
	uint32_t idx = LENS_DEFAULT_IDX;
	uint32_t hw;

	cfg_migrate_focal_keys();            /* NAM2/DFS2: focal keys -> dial codes */

	/* Bit 8 is the seen latch: the dial was last seen at a gesture code
	 * (f/1.3 macro, f/1.1 infinity).  Bits 9-10 are the mode latch.
	 * Both are saved with the version because the armed commit restarts
	 * the adapter (XDETECT up, body cuts power) -- a RAM-only latch
	 * would die there, and every shot at the gesture would re-arm once
	 * more. */
	g_mode = 0;
	g_gesture_off = 0;
	/* A boot IS a power cut: the arrival latch and an armed toggle are
	 * RAM state and start cold (on the host this is what makes repeated
	 * lens_cfg_boot calls behave like repeated power cycles). */
	g_ring_seen          = 0;
	lens_identity_toggle = 0;
	if (cfg_read(CFG_TYPE_HW, &hw) && ((hw & 0xFFu) == 1u
	                                   || (hw & 0xFFu) == 2u)) {
		g_hw_version  = (uint8_t)(hw & 0xFFu);
		g_hw_seen     = (uint8_t)((hw >> 8) & 1u);
		g_mode        = (uint8_t)((hw >> 9) & 3u);
		g_gesture_off = (uint8_t)((hw >> 11) & 7u);
	} else {
		g_hw_version = 2u;
		g_hw_seen    = 0u;
	}
	/* A disabled gesture cannot stay latched: clear a mode its switch
	 * turned off (the host write already clears the latches). */
	if ((g_mode == 1u && !lens_cfg_macro_enabled())
	    || (g_mode == 2u && !lens_cfg_infinity_enabled())) {
		g_mode = 0u;
	}
	if (!cfg_read(CFG_TYPE_LENS, &idx) || idx >= LENS_TABLE_N) {
		idx = LENS_DEFAULT_IDX;
		lens_cfg_select((uint8_t)idx);
	}
	g_boot_idx = (uint8_t)idx;
	g_sel_idx  = (uint8_t)idx;
	/* The identity surface is served before the entry's patches, so
	 * lens_cfg_apply writes its per-lens id over the surface's own base
	 * (0xC563 native, 0x00EA stock), never over a patched frame. */
	g_identity = (uint8_t)cfg_identity_read();
	em_identity_apply(g_identity);
	lens_cfg_apply((uint8_t)idx);
}

/* The identity toggle's latch, fed from every iris channel (lens_cfg.h).
 * Any other stop is "elsewhere": it arms the next f/1.4 arrival and
 * cancels an armed toggle -- dialing away after arming cancels, like
 * every gesture. */
void lens_cfg_note_av(uint16_t av)
{
	if (av == EM_ID_SWITCH_AV && lens_cfg_identity_enabled()) {
		if (g_ring_seen) {
			lens_identity_toggle = 1;
		}
		return;
	}
	g_ring_seen          = 1;
	lens_identity_toggle = 0;
}

void lens_cfg_request(uint16_t av)
{
	uint8_t i;

	/* The ring-seen latch and the toggle cancel run ahead of everything,
	 * gesture codes included: the stops f/1.1 and f/1.3 count as
	 * "elsewhere" too. */
	lens_cfg_note_av(av);

	/* THE GESTURE CODES, f/1.3 (macro/near) and f/1.1 (infinity).  The
	 * boot's first shot at either enters its mode: the seen latch makes
	 * holding the dial arm once, not once per frame; the armed commit
	 * sets the mode (lens_cfg_commit) and the restart's cold boot reads
	 * it back.  Dialing away disarms, and the next commit clears a set
	 * mode -- leaving the gesture restores normal autofocus. */
	if (av == EM_HW_SWITCH_AV && lens_cfg_macro_enabled()) {
		if (!g_hw_seen || g_mode != 1u) {
			g_hw_seen      = 1;
			lens_hw_toggle = 1;
			g_armed_mode   = 1;
		}
		return;
	}
	if (av == EM_INF_SWITCH_AV && lens_cfg_infinity_enabled()) {
		if (!g_hw_seen || g_mode != 2u) {
			g_hw_seen      = 1;
			lens_hw_toggle = 1;
			g_armed_mode   = 2;
		}
		return;
	}
	g_hw_seen      = 0;
	lens_hw_toggle = 0;                  /* dial away: never fire armed */
	g_armed_mode   = 0;
	if (g_mode) {
		/* Leaving a gesture code while latched must reach the
		 * clearing commit even when the dial returns to the slot it
		 * came from -- the same-slot early return below would
		 * swallow the restart (and the commit) otherwise. */
		lens_changed = 1;
	}

	if (av == EM_ID_SWITCH_AV && lens_cfg_identity_enabled()) {
		/* The toggle stop selects no lens entry: the 14 mm preset
		 * under this code is shadowed by the toggle, whose arm is
		 * lens_cfg_note_av's above and whose commit -- in
		 * lens_cfg_commit, with the restart armed by emount.c's
		 * capture-end condition -- flips the identity.  The mode
		 * exit above ran first: shooting f/1.4 from a latched
		 * macro/infinity mode leaves it through the normal path. */
		return;
	}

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
	if (lens_identity_toggle) {
		/* THE IDENTITY TOGGLE'S COMMIT: flip and keep, then the
		 * restart serves the other surface from cfg at cold boot.
		 * The toggle is this branch's only writer, so a burst with
		 * the ring parked at f/1.4 cannot flap it -- without an
		 * arrival the arm never sets. */
		g_identity ^= 1u;
		cfg_identity_write(g_identity);
		lens_identity_toggle = 0;
	}
	if (lens_hw_toggle && g_armed_mode) {
		g_mode    = g_armed_mode;
		g_hw_seen = 1;
		cfg_write(CFG_TYPE_HW,
			  (uint32_t)g_hw_version | 0x100u
			  | ((uint32_t)g_mode << 9)
			  | ((uint32_t)g_gesture_off << 11));
		lens_hw_toggle = 0;
		g_armed_mode   = 0;
	} else if (g_mode && !g_hw_seen) {   /* the dial left the gesture: AF */
		g_mode = 0;
		cfg_write(CFG_TYPE_HW,
			  (uint32_t)g_hw_version
			  | ((uint32_t)g_gesture_off << 11));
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
	g_applied_av   = l->select_av;
	for (i = 0; i < EM3F_NAME_LEN; i++) {
		if (c) {
			c = l->name[i];
		}
		em_msg_3F[EM3F_NAME + i] = (uint8_t)c;
	}
	/* A host-written name for this entry (the ea9up NAM2 table, keyed by
	 * the entry's dial code) is what the user chose -- it wins over the
	 * compiled-in entry, and the body reports it as the lens name, i.e.
	 * what EXIF LensModel records. */
	{
		char host[64];              /* EM3F_NAME_LEN */

		if (cfg_name_get(l->select_av, host)) {
			for (i = 0; i < EM3F_NAME_LEN; i++) {
				em_msg_3F[EM3F_NAME + i] = (uint8_t)host[i];
			}
		}
	}
}
