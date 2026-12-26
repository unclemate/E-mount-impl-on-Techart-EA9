#include "cfg.h"
#include "lens_table.h"

/* Each type owns one row slot; a new type takes the next.  Keeping types in
 * separate rows means rewriting one never risks another. */
static unsigned cfg_slot(uint32_t type)
{
	switch (type) {
	/* Slot 0 held HOME as the builds of 2026-11-11/12 wrote it, by a reset
	 * since replaced; it is left unread so that value is never taken. */
	case CFG_TYPE_HOME:
		return 2u;
	case CFG_TYPE_LENS:
		return 1u;
	case CFG_TYPE_HW:
		return 3u;
	case CFG_TYPE_CAL:
		return 4u;
	case CFG_TYPE_CALRES:
		return 5u;
	/* Rows 6..14 are the host's NAM2 name table (cfg.h) -- cfg_slot never
	 * returns them, so cfg_write/cfg_erase cannot clobber a name row. */
	case CFG_TYPE_NAME:
		return 0u;
	default:
		return 0u;
	}
}

int cfg_read(uint32_t type, uint32_t *value)
{
	unsigned slot = cfg_slot(type);
	const volatile uint32_t *r = cfgp_row(slot);

	if (slot == 0 || r[0] != type || r[1] != r[2]) {
		return 0;
	}
	*value = r[1];
	return 1;
}

/* The identity toggle's boot record, in slot 0 under its own type word
 * (cfg.h).  The single-value shape of cfg_read/cfg_write, pointed at the
 * row every typed accessor refuses: 1 native, 0 stock, absent = native.
 * Written at the f/1.4 toggle's commit, read at every cold boot. */
int cfg_identity_read(void)
{
	const volatile uint32_t *r = cfgp_row(0u);

	if (r[0] != CFG_TYPE_IDENTITY || r[1] != r[2]) {
		return 1;
	}
	return (int)(r[1] & 1u);
}

void cfg_identity_write(int native)
{
	uint32_t w[3];

	w[0] = CFG_TYPE_IDENTITY;
	w[1] = native ? 1u : 0u;
	w[2] = w[1];
	cfgp_erase(0u);
	cfgp_write(0u, 0, w, 3);
}

void cfg_clear(uint32_t type)
{
	uint32_t old;

	if (cfg_slot(type) != 0 && cfg_read(type, &old)) {
		uint32_t zero = 0;
		cfgp_write(cfg_slot(type), 0, &zero, 1);
	}
}

void cfg_write(uint32_t type, uint32_t value)
{
	unsigned slot = cfg_slot(type);
	uint32_t old;
	uint32_t w[3];

	if (slot == 0 || (cfg_read(type, &old) && old == value)) {
		return;
	}
	w[0] = type;
	w[1] = value;
	w[2] = value;
	cfgp_erase(slot);
	cfgp_write(slot, 0, w, 3);
}

/* The five-word form: type, v1, v1, v2, v2.  Both pairs must agree, so a
 * power cut between them leaves a record that reads as not set. */
int cfg_read2(uint32_t type, uint32_t *v1, uint32_t *v2)
{
	unsigned slot = cfg_slot(type);
	const volatile uint32_t *r = cfgp_row(slot);

	if (slot == 0 || r[0] != type || r[1] != r[2] || r[3] != r[4]) {
		return 0;
	}
	*v1 = r[1];
	*v2 = r[3];
	return 1;
}

void cfg_write2(uint32_t type, uint32_t v1, uint32_t v2)
{
	unsigned slot = cfg_slot(type);
	uint32_t w[5];

	if (slot == 0) {
		return;
	}
	w[0] = type;
	w[1] = v1;
	w[2] = v1;
	w[3] = v2;
	w[4] = v2;
	cfgp_erase(slot);
	cfgp_write(slot, 0, w, 5);
}

/* The journal: entries of two words appended into slot 5's row, latest
 * entry for a key winning.  An entry is present when both words are not
 * blank, so a write cut off after the key reads as absent. */
int cfg_cal_put(uint16_t key, uint16_t value)
{
	unsigned slot = cfg_slot(CFG_TYPE_CALRES);
	const volatile uint32_t *r = cfgp_row(slot);
	unsigned w;
	uint32_t e[2];

	if (slot == 0) {
		return 0;
	}
	for (w = 0; w + 2 <= CFG_ROW_WORDS; w += 2) {
		if (r[w] == 0xFFFFFFFFu) {
			break;
		}
	}
	if (w + 2 <= CFG_ROW_WORDS) {
		e[0] = key;
		e[1] = value;
		cfgp_write(slot, w, e, 2);
		return 1;
	}

	/* FULL.  The row is append-only by design, but a full row makes
	 * every later calibration save fail silently -- measured as the
	 * 2026-12-12 35 mm sweep whose winner never reached the journal.
	 * Compact in place: erase, then rewrite the latest entry per key,
	 * preserving the host's reset tombstone (a key-0 pair marks where
	 * a host reset happened; dropping it would re-expose the entries
	 * the reset had buried).  A power cut mid-rewrite degrades to "no
	 * journal" or "the previous value" -- never to a wrong value for
	 * the key being written, because that pair is written last and
	 * verified by read-back. */
	{
		uint16_t k[CFG_ROW_WORDS / 2], v[CFG_ROW_WORDS / 2];
		unsigned n = 0, i;
		int tomb = 0;

		for (w = 0; w + 2 <= CFG_ROW_WORDS; w += 2) {
			uint16_t rk = (uint16_t)r[w];
			uint16_t rv = (uint16_t)r[w + 1];

			if (r[w] == 0xFFFFFFFFu) {
				break;          /* end of the append region */
			}
			if (r[w + 1] == 0xFFFFFFFFu) {
				continue;       /* torn: like cfg_cal_get, skip */
			}
			if (rk == 0) {
				tomb = 1;
				continue;
			}
			for (i = 0; i < n; i++) {
				if (k[i] == rk) {
					v[i] = rv;
					break;
				}
			}
			if (i == n) {
				k[n] = rk;
				v[n] = rv;
				n++;
			}
		}
		for (i = 0; i < n; i++) {
			if (k[i] == key) {
				v[i] = value;
				break;
			}
		}
		if (i == n) {
			/* the tombstone, when present, holds one pair too */
			unsigned cap = CFG_ROW_WORDS / 2 - (unsigned)tomb;

			if (n >= cap) {
				return 0;   /* more distinct keys than the row holds */
			}
			k[n] = key;
			v[n] = value;
			n++;
		}

		cfgp_erase(slot);
		if (tomb) {
			uint32_t t[2] = { 0u, 0u };

			cfgp_write(slot, 0, t, 2);
		}
		for (i = 0; i < n; i++) {
			uint32_t pair[2];

			pair[0] = k[i];
			pair[1] = v[i];
			cfgp_write(slot, tomb * 2 + i * 2, pair, 2);
		}
		/* read-back: never claim success on a row we cannot read */
		{
			uint16_t chk;

			if (!cfg_cal_get(key, &chk) || chk != value) {
				return 0;
			}
		}
		return 1;
	}
}

int cfg_cal_get(uint16_t key, uint16_t *value)
{
	unsigned slot = cfg_slot(CFG_TYPE_CALRES);
	const volatile uint32_t *r = cfgp_row(slot);
	unsigned w;
	int found = 0;
	uint16_t best = 0;

	if (slot == 0) {
		return 0;
	}
	for (w = 0; w + 2 <= CFG_ROW_WORDS; w += 2) {
		if (r[w] == 0xFFFFFFFFu) {
			break;
		}
		if (r[w + 1] == 0xFFFFFFFFu) {
			continue;           /* torn: focal down, value never */
		}
		if ((uint16_t)r[w] == key) {
			best = (uint16_t)r[w + 1];
			found = 1;
		}
	}
	if (found) {
		*value = best;
	}
	return found;
}

/* The host's name table: rows 6..14, each [NAM2, entry...] with up to three
 * entries of 17 words -- the dial code (select_av) as u32, then 64 name
 * bytes NUL-padded (the format's home is core/src/cfg.rs in the ea9up
 * repository).  Entries are present when the key word is not blank; the
 * name runs to the first NUL or blank byte. */
#define CFG_NAME_ROWS   9u
#define CFG_NAME_ENTRY  17u
#define CFG_NAME_PERROW 3u

int cfg_name_get(uint16_t key, char *out)
{
	unsigned slot;
	unsigned e;

	for (slot = 6u; slot < 6u + CFG_NAME_ROWS; slot++) {
		const volatile uint32_t *r = cfgp_row(slot);

		if (r[0] != CFG_TYPE_NAME) {
			continue;
		}
		for (e = 0; e < CFG_NAME_PERROW; e++) {
			unsigned base = 1u + e * CFG_NAME_ENTRY;
			unsigned i;

			if (base + CFG_NAME_ENTRY > CFG_ROW_WORDS) {
				break;
			}
			if ((uint16_t)r[base] != key) {
				continue;
			}
			for (i = 0; i < CFG_NAME_ENTRY * 4u - 4u; i++) {
				char c = (char)(r[base + 1u + i / 4u]
				                >> (8u * (i % 4u)));
				if (c == '\0' || c == '\xff') {
					break;
				}
				out[i] = c;
			}
			/* an entry with no name bytes (a host write torn before
			 * the name went down) must not hide a later row's real
			 * entry for the focal -- keep scanning */
			if (i > 0u) {
				out[i] = '\0';
				return 1;
			}
		}
	}
	return 0;
}

/* The host's scale table: row 15, [DFS2, {key u32, scale u32} ...],
 * latest entry for a key winning -- the host rewrites the row, so in
 * practice each key appears once, but scanning to the end costs nothing
 * and keeps a torn rewrite honest.  A scale of 0 reads as not recorded. */
int cfg_scale_get(uint16_t key, uint16_t *value)
{
	const volatile uint32_t *r = cfgp_row(15u);
	unsigned w;
	int found = 0;
	uint16_t best = 0;

	if (r[0] != CFG_TYPE_SCALE) {
		return 0;
	}
	for (w = 1u; w + 2 <= CFG_ROW_WORDS; w += 2) {
		if (r[w] == 0xFFFFFFFFu) {
			break;
		}
		if (r[w + 1] == 0xFFFFFFFFu) {
			continue;           /* torn: focal down, scale never */
		}
		if ((uint16_t)r[w] == key && (uint16_t)r[w + 1] != 0u) {
			best = (uint16_t)r[w + 1];
			found = 1;
		}
	}
	if (found) {
		*value = best;
	}
	return found;
}

/* ONE-BOOT KEY MIGRATION.  ea9up up to v0.2 keyed NAM2/DFS2 by the table
 * entry's focal length, so two presets patched to the same focal shared
 * (and lost) records.  The tables are keyed by the entry's dial code now
 * (select_av, unique across the table by the host's validation); only the
 * key's meaning changed, the layout did not.  Rewrites every host row
 * still carrying a focal key, translating each through lens_table (the
 * entry with that focal_mm lends its select_av); a key no entry claims is
 * an orphaned record and stays as-is -- it can never match an AV.  Called
 * from lens_cfg_boot, before anything reads the tables.  Idempotent: AV
 * keys are >= 4096 and never match a focal (< 1000).  A power cut between
 * the erase and the rewrite degrades that row to blank, like cfg_write. */
static uint16_t cfg_av_for_focal(uint16_t focal)
{
	unsigned i;

	for (i = 0; i < LENS_TABLE_N; i++) {
		if (lens_table[i].focal_mm == focal) {
			return lens_table[i].select_av;
		}
	}
	return focal;
}

static void cfg_migrate_row(unsigned slot, uint32_t type, unsigned stride)
{
	uint32_t w[CFG_ROW_WORDS];
	unsigned off;
	int dirty = 0;
	const volatile uint32_t *r = cfgp_row(slot);

	if (r[0] != type) {
		return;
	}
	for (off = 0u; off < CFG_ROW_WORDS; off++) {
		w[off] = r[off];
	}
	for (off = 1u; off + stride <= CFG_ROW_WORDS; off += stride) {
		uint16_t k = (uint16_t)w[off];
		uint16_t av;

		if (k == 0u || k >= 4096u) {
			continue;       /* blank, torn, or already an AV key */
		}
		av = cfg_av_for_focal(k);
		if (av == k) {
			continue;       /* no preset declares this focal */
		}
		w[off] = av;
		dirty = 1;
	}
	if (dirty) {
		cfgp_erase(slot);
		/* one page (16 words) per cfgp_write: the flash port programs
		 * within a single 64-byte page only, and drops larger asks
		 * silently (nvm.c) */
		for (off = 0u; off < CFG_ROW_WORDS; off += CFG_ROW_WORDS / 4u) {
			cfgp_write(slot, off, &w[off], CFG_ROW_WORDS / 4u);
		}
	}
}

void cfg_migrate_focal_keys(void)
{
	unsigned slot;

	for (slot = 6u; slot < 6u + CFG_NAME_ROWS; slot++) {
		cfg_migrate_row(slot, CFG_TYPE_NAME, CFG_NAME_ENTRY);
	}
	cfg_migrate_row(15u, CFG_TYPE_SCALE, 2u);
}
