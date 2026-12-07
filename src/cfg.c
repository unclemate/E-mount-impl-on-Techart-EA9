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
