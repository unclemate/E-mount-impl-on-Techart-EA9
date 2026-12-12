#include "cfg.h"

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
 * entry for a focal winning.  An entry is present when both words are not
 * blank, so a write cut off after the focal reads as absent. */
int cfg_cal_put(uint16_t focal, uint16_t value)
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
	if (w + 2 > CFG_ROW_WORDS) {
		return 0;                   /* full -- the caller must say so */
	}
	e[0] = focal;
	e[1] = value;
	cfgp_write(slot, w, e, 2);
	return 1;
}

int cfg_cal_get(uint16_t focal, uint16_t *value)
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
		if ((uint16_t)r[w] == focal) {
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
 * entries of 17 words -- the focal as u32, then 64 name bytes NUL-padded
 * (the format's home is core/src/cfg.rs in the ea9up repository).  Entries
 * are present when the focal word is not blank; the name runs to the first
 * NUL or blank byte. */
#define CFG_NAME_ROWS   9u
#define CFG_NAME_ENTRY  17u
#define CFG_NAME_PERROW 3u

int cfg_name_get(uint16_t focal, char *out)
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
			if ((uint16_t)r[base] != focal) {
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

/* The host's scale table: row 15, [DFS2, {focal u32, scale u32} ...],
 * latest entry for a focal winning -- the host rewrites the row, so in
 * practice each focal appears once, but scanning to the end costs nothing
 * and keeps a torn rewrite honest.  A scale of 0 reads as not recorded. */
int cfg_scale_get(uint16_t focal, uint16_t *value)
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
		if ((uint16_t)r[w] == focal && (uint16_t)r[w + 1] != 0u) {
			best = (uint16_t)r[w + 1];
			found = 1;
		}
	}
	if (found) {
		*value = best;
	}
	return found;
}
