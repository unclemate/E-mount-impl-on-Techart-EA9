/* test_emount.c -- run the real emount.c against scripted body traffic.
 *
 * This compiles src/emount.c and src/emount_packets.c unmodified and drives
 * them through the shim, so what is being tested is the code that ships, not
 * a model of it.  Cheap insurance: the alternative is discovering a wrong
 * checksum or a missed handshake id on a camera, where the only feedback is
 * that the body cut power.
 */
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "board.h"
#include "cfg.h"
#include "lens_cfg.h"
#include "lens_table.h"
#include "emount.h"
#include "optical_file.h"
#include "emount_packets.h"

extern uint8_t  sent[][512];
extern uint16_t sent_len[];
extern int      sent_cs_asserted[];
extern int      sent_n;
extern int      sent_overflow;
extern uint16_t host_baud;
extern int      host_baud_changes;
extern int      host_baud_at_sent_n;
extern const int *host_cs_seq;
extern unsigned   host_cs_seq_n, host_cs_seq_i;
extern int      host_pad_to;
extern int      host_fix_checksum;
extern uint32_t host_millis;
extern uint32_t host_us;
void host_body_frame(const uint8_t *frame, uint16_t len);
void host_cfg_reset(void);
unsigned host_cfg_inject_raw(uint32_t type, uint32_t value);
uint32_t *host_cfg_slot_mem(unsigned slot);
void host_frame_sync(void);
int  host_cs_released(void);

#include "cfg.h"
#include "lens_cal.h"
#include "optical_patch.h"

static int failures;

/* The aperture the templates carry, 256 x AV + 4096. */
#define AP_NOW EM_APERTURE_NOW

/* Stand-in for the motor build's park handler. */
static int park_calls;
static int park_sent_before;     /* frames already sent when the park ran */
static int park_pumps;           /* park calls em_poll, as the servo's pump does */
static int park_inject_0x16;     /* body sends another 0x16 while we park */
static uint16_t make_request(uint8_t *buf, uint8_t cls, uint8_t seq, uint8_t id,
                             uint8_t a0, uint8_t a1);

static void fake_park(void)
{
	park_calls++;
	park_sent_before = sent_n;

	/* A park takes ~150 ms, during which the body keeps sending -- about
	 * nine frames.  If one of them is another 0x16 and the nested em_poll
	 * dispatches it, the park recurses.  That is the case the re-entrancy
	 * guard exists for, and it only happens if the test delivers a frame. */
	if (park_inject_0x16) {
		uint8_t r2[64];
		uint16_t n2 = make_request(r2, 0x02, 0x99, EM_ID_SHUTDOWN, 0, 0);

		park_inject_0x16 = 0;
		host_body_frame(r2, n2);
	}
	while (park_pumps--) {
		em_poll();               /* must NOT re-enter the reply path */
	}
}

/* The body's lines across a standby, against the clock.  Every read is one
 * millisecond, so the waits in em_sleep_until_wake move time forward:
 *
 *   TXD (our RX)  high until sb_rx_low_at -- the body finishing power-down
 *   chip select   high over [sb_glitch_at, sb_glitch_end), a glitch that never
 *                 falls in time; then over [sb_cs_up_at, sb_cs_down_at), the
 *                 wake.  TXD goes back up with the wake. */
#include "diag.h"
void host_reset_cs(void);
extern int (*host_pin_hook)(uint8_t pin);
extern int host_uart_disables, host_uart_resumes, host_eic_paused, host_sleeps;
extern uint8_t host_tally_code, host_tally_data;
extern int host_tally_n;
static uint32_t sb_rx_low_at, sb_glitch_at, sb_glitch_end;
static uint32_t sb_cs_up_at, sb_cs_down_at;

static int sb_hook(uint8_t pin)
{
	uint32_t t = host_millis++;

	if (pin == EM_PIN_RX) {
		return t < sb_rx_low_at || t >= sb_cs_up_at;
	}
	if (pin == EM_PIN_BODY_CS) {
		return (t >= sb_glitch_at && t < sb_glitch_end)
		       || (t >= sb_cs_up_at && t < sb_cs_down_at);
	}
	return 0;
}


static void fail(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	fputs("FAIL: ", stdout);
	vprintf(fmt, ap);
	putchar('\n');
	va_end(ap);
	failures++;
}

static uint16_t checksum(const uint8_t *f, uint16_t len)
{
	uint16_t s = 0;
	for (uint16_t i = 1; i <= (uint16_t)(len - 4); i++) {
		s += f[i];
	}
	return s;
}

static uint32_t rd32(const uint8_t *p)
{
	return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Build an init-class request for one message id, the shape a body sends.
 * a0/a1 land at payload[0]/payload[1] -- frame offsets 6 and 7, which are the
 * bytes the 0x1b and 0x34 handlers echo back. */
static uint16_t make_request(uint8_t *buf, uint8_t cls, uint8_t seq, uint8_t id,
                             uint8_t a0, uint8_t a1)
{
	uint16_t len = 10;
	memset(buf, 0, len);
	buf[0] = 0xF0;
	buf[1] = (uint8_t)len;
	buf[2] = 0;
	buf[3] = cls;
	buf[4] = seq;
	buf[5] = id;
	buf[6] = a0;
	buf[7] = a1;
	buf[len - 1] = 0x55;
	return len;
}

/* A message 0x1B focus command.  Built by hand rather than with
 * make_request(), which emits 10-byte frames: 0x1B needs TWO payload bytes, so
 * 6 header + 2 + 3 trailer = 11.  In a 10-byte frame, byte 7 is a checksum
 * byte, and reading it as the target's high byte is exactly the bug the length
 * guard exists to stop. */
static int aperture_cmd(uint8_t seq, uint16_t av)
{
	uint8_t f[32];
	uint16_t n = 11;
	int before = sent_n;

	memset(f, 0, sizeof(f));
	f[0] = 0xF0;
	f[1] = (uint8_t)n;
	f[3] = 0x02;
	f[4] = seq;
	f[5] = EM_ID_APERTURE;
	f[6] = (uint8_t)(av & 0xFF);
	f[7] = (uint8_t)(av >> 8);
	f[n - 1] = 0x55;
	host_body_frame(f, n);
	em_poll();
	return (sent_n == before + 1) ? before : -1;
}

/* Ask for one id and return the index of the frame it produced, or -1. */
static int request(uint8_t id, uint8_t seq, uint8_t a0, uint8_t a1)
{
	uint8_t req[64];
	int before = sent_n;
	uint16_t len = make_request(req, 0x02, seq, id, a0, a1);

	host_body_frame(req, len);
	em_poll();
	return (sent_n == before + 1) ? before : -1;
}

/* The body's message 0x0A request as an a9 II sends it -- 25 bytes,
 * ff <b1> 00 00 00 00 00 00 3f 00 ... -- with pl[1] chosen by the caller. */
static uint16_t make_0a(uint8_t *buf, uint8_t seq, uint8_t b1)
{
	uint16_t n = 25, sum = 0, k;

	memset(buf, 0, n);
	buf[0] = 0xF0; buf[1] = (uint8_t)n; buf[3] = 0x02; buf[4] = seq;
	buf[5] = 0x0A; buf[6] = 0xFF; buf[7] = b1; buf[14] = 0x3F;
	for (k = 1; k <= n - 4; k++) {
		sum += buf[k];
	}
	buf[n - 3] = (uint8_t)sum; buf[n - 2] = (uint8_t)(sum >> 8);
	buf[n - 1] = 0x55;
	return n;
}

static void check_frame(int i, uint8_t id, const char *what)
{
	const uint8_t *f = sent[i];
	uint16_t len = sent_len[i];
	uint16_t cs;

	if (f[0] != 0xF0) {
		fail("%s: frame %d does not start 0xF0", what, i);
	}
	if (f[1] != (len & 0xFF)) {
		fail("%s: length byte %#04x but %d bytes sent", what, f[1], len);
	}
	if (f[5] != id) {
		fail("%s: expected id %#04x, got %#04x", what, id, f[5]);
	}
	if (f[len - 1] != 0x55) {
		fail("%s: frame does not end 0x55", what);
	}
	cs = checksum(f, len);
	if (f[len - 3] != (cs & 0xFF) || f[len - 2] != (cs >> 8)) {
		fail("%s: checksum %#06x but frame carries %#06x",
		     what, cs, f[len - 3] | (f[len - 2] << 8));
	}
	if (!sent_cs_asserted[i]) {
		fail("%s: sent with our chip select low", what);
	}
}

/* A stand-in for main.c's 0x34 planner: records what it was given, goes to
 * 5101, or stays for no move or no time. */
static struct em_focus_cmd plan34_cmd;
static uint8_t  plan34_ms;
static unsigned plan34_n;

static uint16_t plan34_to;

static uint8_t plan34(const struct em_focus_cmd *c, const uint8_t *pl,
                      uint16_t *to)
{
	plan34_cmd = *c;
	plan34_ms  = pl[4];
	plan34_to  = *to;
	plan34_n++;
	if (c->op == EM_OP_NONE || pl[4] == 0) {
		return 0;
	}
	*to = 5101;
	return 1;
}

int main(void)
{
	static const uint8_t HANDSHAKE[] = { 0x01, 0x07, 0x0C, 0x0B, 0x08,
	                                     0x09, 0x0D, 0x10, 0x0A };
	uint8_t req[64];
	uint16_t len;
	int i;

	/* A real boot reaches em_init with the clock well past zero (clocks,
	 * pins, the body's first chip-select window), and several timestamps
	 * use 0 for "not yet".  em_init's old 50 ms wait used to supply that
	 * here; start the simulated clock where a boot would. */
	host_millis = 50;
	em_init();

	/* --- message 0x07's identity -------------------------------------
	 * EXP1: the stock LM-EA9 frame -- adapter class, legacy id block.
	 * lens_cfg still writes a per-configuration id over frame[15..16];
	 * from the stock 0x00EA base the ids stay in the legacy range. */
	{
		uint16_t lid = em_msg_07[15]
		               | ((uint16_t)em_msg_07[16] << 8);

		if (lid != 0x00EAu) {
			fail("lens ID is %#06x, expected 0x00ea (stock base)", lid);
		}
		if (lid >= 0x100u) {
			fail("lens ID %#06x left the legacy block", lid);
		}
	}
	if (em_msg_07[6] != 0x02) {
		fail("0x07 pl[0] is %#04x, expected 02 (adapter, as stock)",
		     em_msg_07[6]);
	}

	/* --- the init handshake ------------------------------------------ */
	for (i = 0; i < (int)sizeof(HANDSHAKE); i++) {
		uint8_t id = HANDSHAKE[i];
		int before = sent_n;

		len = make_request(req, 0x02, (uint8_t)(0x40 + i), id, 0, 0);
		if (id == 0x0A) {
			len = make_0a(req, (uint8_t)(0x40 + i), 0x7F);
		}
		host_body_frame(req, len);
		if (id == EM_ID_BAUD) {
			/* The body's switch pulse: low, then up, then down. */
			static const int PULSE[] = { 0, 0, 1, 1, 0 };

			host_cs_seq   = PULSE;
			host_cs_seq_n = sizeof(PULSE) / sizeof(PULSE[0]);
			host_cs_seq_i = 0;
		}
		em_poll();

		if (sent_n != before + 1) {
			fail("id %#04x: %d frames sent, expected 1",
			     id, sent_n - before);
			continue;
		}
		check_frame(before, id, "handshake");
		if (!host_cs_released()) {
			fail("id %#04x: chip select left asserted after the reply",
			     id);
		}
		if (sent_len[before] != ea9_packets[0].len && sent_len[before] < 10) {
			fail("id %#04x: implausible reply length %d", id,
			     sent_len[before]);
		}
	}
	if (!em_handshake_done) {
		fail("answering message 0x0a did not complete the handshake");
	}

	/* Message 0x0C: answer 01 and switch to 1.5 Mbaud -- once, and only
	 * after the reply itself has gone out at the old speed. */
	{
		int k, idx = -1;

		for (k = 0; k < sent_n; k++) {
			if (sent[k][5] == EM_ID_BAUD) {
				idx = k;
				break;
			}
		}
		if (idx < 0) {
			fail("no 0x0C reply sent");
		} else if (sent[idx][6] != 0x01) {
			fail("the 0x0C reply is %#04x, expected 01",
			     sent[idx][6]);
		}
		if (host_baud_changes != 1 || host_baud != EM_BAUD_FAST) {
			fail("baud changed %d time(s), now %#06x; expected one "
			     "switch to %#06x", host_baud_changes, host_baud,
			     EM_BAUD_FAST);
		}
		if (idx >= 0 && host_baud_at_sent_n != idx + 1) {
			fail("baud switched after %d frame(s), expected right "
			     "after the 0x0C reply (frame %d)",
			     host_baud_at_sent_n, idx + 1);
		}
		/* Both waits must have seen their edge: the rise and the fall
		 * of the body's pulse are the last two reads of the script. */
		if (host_cs_seq_i != host_cs_seq_n) {
			fail("0x0C chip-select handshake: %u of %u body CS "
			     "reads used", host_cs_seq_i, host_cs_seq_n);
		}
	}
	if (em_frames_rx != sizeof(HANDSHAKE)) {
		fail("counted %u frames, expected %u",
		     (unsigned)em_frames_rx, (unsigned)sizeof(HANDSHAKE));
	}

	/* --- the status pair --------------------------------------------- */
	{
		int before = sent_n;

		len = make_request(req, 0x01, 0x7E, 0x04, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before) {
			fail("a normal-class frame drew %d replies",
			     sent_n - before);
		}

		host_frame_sync();
		em_poll();
		if (sent_n != before + 2) {
			fail("frame sync sent %d frames, expected the 0x05/0x06 pair",
			     sent_n - before);
		} else {
			check_frame(before,     0x05, "status 0x05");
			check_frame(before + 1, 0x06, "status 0x06");
			if (sent[before][4] != 0x7F || sent[before + 1][4] != 0x7F) {
				fail("status seq is %#04x/%#04x, expected 0x7f "
				     "(body seq 0x7e + 1)",
				     sent[before][4], sent[before + 1][4]);
			}
			if (sent_len[before] != EA9_LEN_05
			    || sent_len[before + 1] != EA9_LEN_06) {
				fail("status lengths %d/%d, expected %d/%d",
				     sent_len[before], sent_len[before + 1],
				     EA9_LEN_05, EA9_LEN_06);
			}
		}
	}

	/* --- the message 0x05 length, chosen by the body's 0x0A ------------
	 * This build declares 0xE1 in 0x08 pl[13] -- the long form -- so a
	 * request of ff ff leaves it long and ff 7f forces it short. */
	{
		static const struct { uint8_t b1; uint16_t want; } C[] = {
			{ 0xFF, 117 }, { 0x7F, EA9_LEN_05 },
		};
		unsigned c;

		for (c = 0; c < 2; c++) {
			int before = sent_n;
			unsigned k;

			len = make_0a(req, (uint8_t)(0x60 + c), C[c].b1);
			host_body_frame(req, len);
			em_poll();
			host_frame_sync();
			em_poll();
			if (sent_n != before + 3) {
				fail("0x0A ff %02x: %d frames, expected echo + "
				     "status pair", C[c].b1, sent_n - before);
				continue;
			}
			/* The reply is the request, byte for byte. */
			if (sent_len[before] != len
			    || memcmp(sent[before], req, len) != 0) {
				fail("0x0A ff %02x: the reply is not an exact "
				     "echo of the request", C[c].b1);
			}
			check_frame(before + 1, 0x05, "status 0x05 after 0x0A");
			if (sent_len[before + 1] != C[c].want) {
				fail("0x0A ff %02x: 0x05 is %d bytes, expected %u",
				     C[c].b1, sent_len[before + 1], C[c].want);
			}
			for (k = 102; k < sent_len[before + 1] - 3u; k++) {
				if (sent[before + 1][k] != 0) {
					fail("long 0x05 byte %u is %#04x, not 0",
					     k, sent[before + 1][k]);
					break;
				}
			}
			if (em_m0a_n == 0 || em_m0a[0] != 0xFF
			    || em_m0a[1] != 0x7F) {
				fail("first 0x0A request not kept: %02x %02x",
				     em_m0a[0], em_m0a[1]);
			}
		}
	}



	/* --- message 0x34: the timed move ---------------------------------
	 * A 32-byte frame of its own: pl[0..1] operand, pl[3] mode, pl[4] ms to
	 * the deadline.  The mode decodes as a 0x04 Move's; the planner (main.c)
	 * picks the position.  Reply pl[0] 00, pl[1..2] where the lens now goes:
	 * the plan, or -- staying -- the running target.  The move is SILENT. */
	{
		struct {
			uint16_t v; uint8_t mode, ms; uint8_t op; uint16_t want; int moves;
		} cs[] = {
			{ 5050, 0x00, 40, EM_OP_MOVE,         5101, 1 },
			{ 0x0300, 0x03, 40, EM_OP_MOVE_DIST,  5101, 1 },
			{ 0xFFFD, 0x04, 40, EM_OP_MOVE_REL,   5101, 1 },
			{ 0x0002, 0x06, 50, EM_OP_MOVE_DEFOCUS, 5101, 1 },
			{ 0x7FFF, 0x00, 40, EM_OP_NONE,       5020, 0 }, /* no target  */
			{ 5050, 0x02, 40, EM_OP_NONE,         5020, 0 }, /* unsupported */
			{ 5050, 0x00, 0,  EM_OP_MOVE,         5020, 0 }, /* plan stays  */
		};
		unsigned k;

		em_set_move34_handler(plan34);
		for (k = 0; k < sizeof(cs) / sizeof(cs[0]); k++) {
			uint8_t f[32];
			uint16_t sum = 0, i;
			int before;
			struct em_focus_cmd cmd;

			(void)em_take_focus_cmd(&cmd);      /* nothing pending */
			em_set_focus_position(5000, 5020);
			plan34_n = 0;
			memset(f, 0, sizeof(f));
			f[0] = 0xF0; f[1] = 32; f[3] = 0x02; f[4] = (uint8_t)(0x60 + k);
			f[5] = 0x34;
			f[6] = (uint8_t)cs[k].v; f[7] = (uint8_t)(cs[k].v >> 8);
			f[9] = cs[k].mode; f[10] = cs[k].ms;
			for (i = 1; i <= 32 - 4; i++) {
				sum += f[i];
			}
			f[29] = (uint8_t)sum; f[30] = (uint8_t)(sum >> 8); f[31] = 0x55;
			before = sent_n;
			host_body_frame(f, 32);
			em_poll();
			if (sent_n != before + 1 || sent_len[before] != 32) {
				fail("0x34 case %u: no 32-byte reply", k);
				continue;
			}
			check_frame(before, 0x34, "0x34");
			if (sent[before][6] != 0x00
			    || (sent[before][7] | (sent[before][8] << 8)) != cs[k].want) {
				fail("0x34 case %u: reply %02x %u, want 00 %u", k,
				     sent[before][6],
				     sent[before][7] | (sent[before][8] << 8),
				     cs[k].want);
			}
			for (i = 9; i < 29; i++) {
				if (sent[before][i] != 0) {
					fail("0x34 case %u: reply byte %u is %02x", k, i,
					     sent[before][i]);
					break;
				}
			}
			if (plan34_n != 1 || plan34_cmd.op != cs[k].op
			    || plan34_ms != cs[k].ms || plan34_to != 5020
			    || (cs[k].op == EM_OP_NONE ? 0
			        : cs[k].op <= EM_OP_MOVE_DIST
			        ? plan34_cmd.target != cs[k].v
			        : plan34_cmd.delta != (int16_t)cs[k].v)) {
				fail("0x34 case %u: planner got n %u op %u ms %u to %u", k,
				     plan34_n, plan34_cmd.op, plan34_ms, plan34_to);
			}
			if (em_take_focus_cmd(&cmd) != (uint8_t)cs[k].moves) {
				fail("0x34 case %u: move %s", k,
				     cs[k].moves ? "missing" : "queued");
			} else if (cs[k].moves
			           && (cmd.op != EM_OP_MOVE || cmd.target != cs[k].want
			               || !cmd.silent)) {
				fail("0x34 case %u: op %u target %u silent %u", k,
				     cmd.op, cmd.target, cmd.silent);
			}
		}
		em_set_move34_handler(0);
	}

	/* --- message 0x2B: neither declared nor answered -----------------
	 * It is the adapter re-identification message (msg_0x2B.md); Sony
	 * natives and Yongnuo do not declare it, and this device presents as a
	 * native.  A stray request must get no reply. */
	if (request(0x2B, 0x30, 0x01, 0x00) >= 0) {
		fail("0x2B was answered");
	}

	/* --- every advertised init id has a handler ----------------------
	 * An A7 IV requests a declared id and waits for the answer, so an id
	 * declared without one stalls the handshake there.  These had none
	 * and were withdrawn; they must not come back by accident. */
	{
		static const uint8_t gone[] = { 0x17, 0x1E, 0x29, 0x2A, 0x2B };
		unsigned k;

		for (k = 0; k < sizeof(gone); k++) {
			uint8_t b = (uint8_t)(gone[k] - 1);

			if (em_msg_01[6 + b / 8] & (1u << (b % 8))) {
				fail("0x01 advertises 0x%02X, which has no handler",
				     gone[k]);
			}
		}
	}

	/* --- EXP1: the native-only advertisements are withdrawn ----------
	 * The stock adapter mask declares none of these, so the body never
	 * asks: the 0x2F row-index record, message 0x35, the 0x22/0x2E
	 * queries, the paged optical file and the Drive record.  A stray
	 * request for one of them must still get no reply. */
	if (em_msg_01[6 + 46 / 8] & (1u << (46 % 8))) {
		fail("0x01 advertises the 0x2F row-index record (bit 46)");
	}
	if (em_msg_01[6 + 52 / 8] & (1u << (52 % 8))) {
		fail("0x01 advertises 0x35 (bit 52)");
	}
	/* The 0x35 template stays in the table (put_focal writes into it), so
	 * a stray 0x35 request is still answered -- the declaration, which is
	 * what the stock lacked, is what keeps the body from asking. */

	/* --- the status frames are never sent as stored ------------------- */
	{
		const uint8_t MAXD = 0x08, MIND = 0x58;   /* EM_APERTURE_MAX f/1.0, MIN f/32 */
		const struct { const uint8_t *f; uint16_t off; uint8_t want; } PATCH[] = {
			{ em_msg_06, 0x20, 0x6C },
			{ em_msg_06, 0x21, 0x02 }, { em_msg_06, 0x22, 0x00 },
			{ em_msg_06, 0x23, 0x00 },
			/* The three message 0x05 bytes the stock patches here
			 * are the aperture descriptor, and this build writes
			 * them from its own declaration instead -- asserted
			 * with the rest of the block further down. */
			{ em_msg_05, 0x32, MAXD },
			{ em_msg_05, 0x39, MAXD },
			{ em_msg_05, 0x3A, MIND },
			/* The defocus scale, one constant. */
			{ em_msg_06, 0x13, EM_DEFOCUS_SCALE_FALLBACK },
		};
		unsigned k;

		for (k = 0; k < sizeof(PATCH) / sizeof(PATCH[0]); k++) {
			if (PATCH[k].f[PATCH[k].off] != PATCH[k].want) {
				fail("template byte at +%#04x is %#04x, "
				     "expected %#04x", PATCH[k].off,
				     PATCH[k].f[PATCH[k].off], PATCH[k].want);
			}
		}
	}

	/* --- the focal length, from ONE variable --------------------------
	 * The stock table disagrees with itself here -- 400 in message 0x05,
	 * 500 in message 0x28 -- so the check that matters is that every field
	 * now carries the SAME number, not that any one of them is right. */
	{
		const uint8_t *FOCAL[] = {
			&em_msg_05[0x1E], &em_msg_05[0x20],
			&em_msg_28[0x0A], &em_msg_28[0x0C],
			&em_msg_35[0x0A], &em_msg_35[0x0C],
		};
		unsigned k;

		for (k = 0; k < sizeof(FOCAL) / sizeof(FOCAL[0]); k++) {
			uint16_t v = (uint16_t)FOCAL[k][0]
			             | ((uint16_t)FOCAL[k][1] << 8);

			if (v != em_focal_mm10) {
				fail("focal field %u reads %u, expected %u",
				     k, v, em_focal_mm10);
			}
		}
		/* 0x08 pl[16..17]: whole mm, BCD -- 50 mm is 00 50. */
		if (em_msg_08[0x16] != 0x00 || em_msg_08[0x17] != 0x50) {
			fail("0x08 focal BCD reads %02x %02x, expected 00 50",
			     em_msg_08[0x16], em_msg_08[0x17]);
		}

	}

	/* --- slot B: one type-0 row, the same in 0x05, 0x28 and 0x35 -----
	 * The A7 IV decodes 0x28 / 0x35 slot B when bit 7 is clear -- an
	 * all-zero row included -- so anything but 0x05's row changes the
	 * body's pupil value at every capture (msg_0x35.md, Slot B). */
	{
		const struct {
			const uint8_t *row;
			const char *name;
		} ROW[] = {
			{ &em_msg_28[0x17], "message 0x28 slot B" },
			{ &em_msg_35[0x1A], "message 0x35 slot B" },
		};
		unsigned r;

		if (em_msg_05[0x2C] & 0x80) {
			fail("message 0x05 slot B is not a type 0 row (%#04x)",
			     em_msg_05[0x2C]);
		}
		for (r = 0; r < sizeof(ROW) / sizeof(ROW[0]); r++) {
			if (memcmp(ROW[r].row, &em_msg_05[0x2C], EM_ROW_BYTES)) {
				fail("%s differs from message 0x05's", ROW[r].name);
			}
		}
	}

	/* Message 0x05 payload[4] is the APERTURE settle countdown -- how many
	 * status frames the iris still needs to reach the aperture the body
	 * commanded.  Not a focus field.  This adapter has no iris, so the
	 * stored 0 is already the right answer and nothing writes it.
	 */

	/* pl[8] bit 0 means "aperture at rest", and the stored 0x07 has it set,
	 * which is what a lens whose iris never moves should say. */
	if (em_msg_05[0x0E] != 0x07) {
		fail("message 0x05 pl[8] was disturbed");
	}

	/* --- the normal-class tally -------------------------------------- */
	{
		uint8_t req[64];
		unsigned k;
		int seen22 = -1, seen27 = -1;

		/* Two kinds, repeated: the frame clock and a focus command. */
		for (k = 0; k < 5; k++) {
			uint16_t len = make_request(req, 0x01, (uint8_t)k, 0x04, 0, 0);
			host_body_frame(req, len);
			em_poll();
		}
		/* A 27-byte frame: the length the stock firmware treats as a
		 * two-target focus command (EA9.md 2.2), never yet captured. */
		{
			uint8_t cmd[27];
			memset(cmd, 0, sizeof(cmd));
			cmd[0] = 0xF0; cmd[1] = 27; cmd[3] = 0x01;
			cmd[4] = 0x33; cmd[5] = 0x03; cmd[26] = 0x55;
			host_body_frame(cmd, sizeof(cmd));
			em_poll();
		}

		for (k = 0; k < em_norm_used; k++) {
			if (em_norm_len[k] == 10) seen22 = (int)k;
			if (em_norm_len[k] == 27) seen27 = (int)k;
		}
		if (seen22 < 0 || em_norm_count[seen22] != 6) {
			fail("normal-class tally: 10-byte frames counted %d, expected 6",
			     seen22 < 0 ? -1 : em_norm_count[seen22]);
		}
		if (seen27 < 0 || em_norm_count[seen27] != 1) {
			fail("normal-class tally: the 27-byte frame was not counted");
		}
		if (em_norm_used != 2) {
			fail("normal-class tally: %u kinds, expected 2", em_norm_used);
		}

		/* Nothing so far may be captured: 0x03, and 0x04 frames too
		 * short to carry a record, are skipped. */
		if (em_cap_used != 0) {
			fail("captured %u windows before any focus command",
			     em_cap_used);
		}
		/* A frame that declares more than it delivers is not a frame:
		 * the framer rejects it once the window has closed. */
		{
			uint8_t trunc[12];
			uint8_t bad = em_bad_frames;
			uint32_t got = em_frames_rx;
			memset(trunc, 0, sizeof(trunc));
			trunc[0] = 0xF0; trunc[1] = 40; trunc[3] = 0x01; trunc[5] = 0x03;
			host_body_frame(trunc, sizeof(trunc));
			em_poll();
			if (em_bad_frames == bad || em_frames_rx != got) {
				fail("a frame declaring 40 bytes but delivering 12 "
				     "was not rejected");
			}
		}
	}

	/* --- 0x06 pl[23] bit 6 flips once per body cycle ------------------ */
	{
		/* { N, pl[11] } per frame, and whether bit 6 must flip there. */
		static const struct { uint8_t n, ph, flip; } SEQ[] = {
			{ 6, 0, 1 }, { 6, 1, 0 }, { 6, 2, 0 }, { 6, 3, 0 },
			{ 6, 4, 0 }, { 6, 5, 0 }, { 6, 0, 1 }, { 6, 1, 0 },
			{ 2, 0, 1 }, { 2, 1, 0 }, { 2, 0, 1 }, { 2, 1, 0 },
			{ 1, 0, 0 }, { 1, 0, 1 }, { 1, 0, 0 }, { 1, 0, 1 },
		};
		uint8_t m03[29];
		unsigned k;

		/* N = 1 flips every second frame, at a phase left over from
		 * earlier frames: before the N = 1 rows, feed N = 1 frames
		 * until one flips, so the next one must not. */
		memset(m03, 0, sizeof(m03));
		m03[0] = 0xF0; m03[1] = 29; m03[3] = 0x01; m03[5] = 0x03;
		m03[28] = 0x55;
		for (k = 0; k < sizeof(SEQ) / sizeof(SEQ[0]); k++) {
			uint8_t before, flipped;

			if (SEQ[k].n == 1 && SEQ[k - 1].n != 1) {
				m03[16] = 1; m03[17] = 0;
				before = em_msg_06[0x1D];
				host_body_frame(m03, sizeof(m03));
				em_poll();
				if (em_msg_06[0x1D] == before) {
					host_body_frame(m03, sizeof(m03));
					em_poll();
				}
			}
			m03[16] = SEQ[k].n;
			m03[17] = SEQ[k].ph;
			before = em_msg_06[0x1D];
			host_body_frame(m03, sizeof(m03));
			em_poll();
			flipped = (uint8_t)((before ^ em_msg_06[0x1D]) == 0x40);
			if (flipped != SEQ[k].flip || ((before ^ em_msg_06[0x1D]) & ~0x40)) {
				fail("0x06 pl[23] at N=%u pl[11]=%u: %02x -> %02x",
				     SEQ[k].n, SEQ[k].ph, before, em_msg_06[0x1D]);
			}
		}
	}

	/* --- junk on the wire -------------------------------------------- */
	{
		int before = sent_n;
		uint8_t junk[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };

		host_body_frame(junk, sizeof(junk));
		em_poll();
		if (sent_n != before) {
			fail("a frame with no 0xF0 drew a reply");
		}
		if (em_bad_frames != 1) {
			fail("bad frame not counted (%u)", (unsigned)em_bad_frames);
		}
	}

	/* --- an id we have no packet for and no handler ------------------- */
	{
		int before = sent_n;

		len = make_request(req, 0x02, 0x11, 0x44, 0, 0); /* nothing at all */
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before) {
			fail("an unknown id drew a reply");
		}
	}

	/* --- the park handler runs BEFORE the acknowledgement ------------- */
	/* The body is waiting for the echo, and the stock parks first, so the
	 * order is part of the contract.  The park also pumps em_poll from its
	 * servo loop, which must not re-enter the reply path and park again. */
	{
		int before = sent_n;

		em_set_park_handler(fake_park);
		park_calls = 0;
		park_pumps = 3;
		park_inject_0x16 = 1;
		len = make_request(req, 0x02, 0x50, EM_ID_SHUTDOWN, 0, 0);
		host_body_frame(req, len);
		em_poll();

		if (park_calls != 1) {
			fail("park handler ran %d times, expected exactly 1",
			     park_calls);
		}
		if (park_sent_before != before) {
			fail("the acknowledgement went out BEFORE the park");
		}
		/* Two: the 0x16 the body sent again during the park is queued
		 * and answered too -- a repeat gets its reply, not a second park. */
		if (sent_n != before + 2) {
			fail("0x16 with a park produced %d frames, expected 2",
			     sent_n - before);
		}
		em_set_park_handler(0);
		/* revive for the tests below -- only a session opener does it */
		len = make_request(req, 0x02, 0x51, EM_ID_SESSION, 0, 0);
		host_body_frame(req, len);
		em_poll();
	}

	/* --- a park that misbehaves must not block the acknowledgement ---- */
	{
		int before = sent_n;

		em_set_park_handler(fake_park);
		park_calls = 0;
		park_pumps = 0;
		len = make_request(req, 0x02, 0x52, EM_ID_SHUTDOWN, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before + 1) {
			fail("no acknowledgement after the park");
		}
		em_set_park_handler(0);
		len = make_request(req, 0x02, 0x53, EM_ID_SESSION, 0, 0);
		host_body_frame(req, len);
		em_poll();
	}

	/* --- message 0x16: the shutdown request --------------------------- */
	/* Not an AF trigger.  We park, then answer with Yongnuo's fixed frame
	 * (class 02, seq 0, payload 00) -- the body reads only the id -- then
	 * go quiet.  Ignoring it is what left a real body waiting at power-off. */
	{
		int before = sent_n;

		len = make_request(req, 0x02, 0x55, EM_ID_SHUTDOWN, 0xAB, 0xCD);
		host_body_frame(req, len);
		em_poll();

		if (sent_n != before + 1) {
			fail("message 0x16 drew %d replies, expected exactly one",
			     sent_n - before);
		} else {
			const uint8_t *e = sent[before];

			if (sent_len[before] != 10) {
				fail("0x16 reply is %d bytes, expected 10",
				     sent_len[before]);
			}
			if (e[3] != 0x02 || e[4] != 0x00 || e[5] != EM_ID_SHUTDOWN
			    || e[6] != 0x00) {
				fail("0x16 reply is not 02 00 16 00: class %#04x "
				     "seq %#04x id %#04x pl %#04x",
				     e[3], e[4], e[5], e[6]);
			}
			check_frame(before, EM_ID_SHUTDOWN, "0x16 reply");
		}
		if (!em_shutdown_acked) {
			fail("0x16 did not set the shutdown flag");
		}

		/* and the status loop must stop: the stock takes its bus down. */
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_n != before) {
			fail("%d status frame(s) sent after acknowledging shutdown",
			     sent_n - before);
		}

		/* An ordinary request must NOT revive us, and must draw no reply.
		 * Announcing shutdown and then answering the tail of the old
		 * conversation is what the stock's switched-off bus prevents. */
		before = sent_n;
		len = make_request(req, 0x02, 0x56, 0x07, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before) {
			fail("id 0x07 drew a reply after shutdown was acknowledged");
		}
		if (!em_shutdown_acked) {
			fail("id 0x07 revived us; only a session opener should");
		}
		if (!em_ignored_after_shutdown) {
			fail("the ignored request was not counted");
		}

		/* A repeated 0x16 gets its reply -- the body may not have heard
		 * the first -- but must not park a second time. */
		before = sent_n;
		park_calls = 0;
		em_set_park_handler(fake_park);
		len = make_request(req, 0x02, 0x57, EM_ID_SHUTDOWN, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before + 1) {
			fail("a repeated 0x16 drew %d replies, expected 1",
			     sent_n - before);
		}
		if (park_calls != 0) {
			fail("a repeated 0x16 parked again");
		}
		em_set_park_handler(0);

		/* only the session opener brings us back */
		len = make_request(req, 0x02, 0x60, EM_ID_SESSION, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (em_shutdown_acked) {
			fail("a session opener did not clear the shutdown flag");
		}
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_n != before + 2) {
			fail("the status loop did not resume after revival");
		}
	}

	/* --- the aperture request, message 0x1B --------------------------- */
	{
		struct em_focus_cmd cmd;
		int idx;

		/* The id sweep above already sent 0x1B frames, so start from a
		 * known state rather than asserting none arrived. */
		(void)em_take_focus_cmd(&cmd);
		em_focus_n = 0;
		if (em_take_focus_cmd(&cmd)) {
			fail("draining left an instruction pending");
		}

		/* A 0x1B carrying 4800 in payload[0..1]. */
		idx = aperture_cmd(0x70, 4800);
		if (idx < 0) {
			fail("message 0x1B drew no reply");
		} else {
			check_frame(idx, EM_ID_APERTURE, "aperture request");
		}
		if (em_focus_n != 1) {
			fail("0x1B not counted: em_focus_n = %u",
			     (unsigned)em_focus_n);
		}
		/* MESSAGE 0x1B MUST NOT DRIVE FOCUS.  It is an init-class
		 * aperture request, and this adapter has no iris. */
		if (em_take_focus_cmd(&cmd)) {
			fail("message 0x1B queued a focus instruction -- it is "
			     "an aperture request, not a focus command");
		}

		/* A 10-byte 0x1B carries no payload[0..1] at all; it must not
		 * even be counted as one that could. */
		em_focus_n = 0;
		request(EM_ID_APERTURE, 0x7A, 0xC0, 0x12);
		if (em_focus_n != 0) {
			fail("a 10-byte 0x1B was counted as carrying a target");
		}
		aperture_cmd(0x7B, 4800);          /* restore: 0x1B has been seen */

		/* STOCK'S DYNAMIC BEHAVIOUR: the reply echoes, but message
		 * 0x05's aperture stays frozen at EM_APERTURE_NOW -- an
		 * aperture that moves (by jump or walk) reads to the body
		 * as an iris worth verifying, the AFS black screen.
		 * Message 0x28's pl[9..10] is an aperture offset, not this
		 * aperture, and stays zero. */
		{
			uint16_t a = em_msg_05[6]
			             | ((uint16_t)em_msg_05[7] << 8);
			uint16_t b = em_msg_05[8]
			             | ((uint16_t)em_msg_05[9] << 8);
			uint16_t got = em_msg_28[0x0F]
			               | ((uint16_t)em_msg_28[0x10] << 8);

			if (a != 0x1000u || b != 0x1000u) {
				fail("message 0x05 aperture %u/%u, expected the "
				     "frozen f/1.0 (4096)", a, b);
			}
			if (got != 0) {
				fail("0x28 pl[9..10] is %u, expected 0", got);
			}
		}
		/* pl[17..19]: the aperture ring, "set manually" -- 2.4's
		 * return-to-wide-open channel.  The template holds the ring
		 * at A, all zero; em_ap_manual(1) reports it at
		 * EM_APERTURE_MAX (f/1.0) with the manual bit set, and
		 * em_ap_manual(0) puts it back at A. */
		if (em_msg_05[0x17] || em_msg_05[0x18] || em_msg_05[0x19]) {
			fail("the template's aperture ring is not at A");
		}
		em_ap_manual(1);
		if (em_msg_05[0x17] != (EM_APERTURE_MAX & 0xFFu)
		    || em_msg_05[0x18] != (EM_APERTURE_MAX >> 8)
		    || em_msg_05[0x19] != 0x01) {
			fail("ring at f/1.0 sent %02x %02x %02x",
			     em_msg_05[0x17], em_msg_05[0x18], em_msg_05[0x19]);
		}
		em_ap_manual(0);
		if (em_msg_05[0x17] || em_msg_05[0x18] || em_msg_05[0x19]) {
			fail("ring back at A sent %02x %02x %02x",
			     em_msg_05[0x17], em_msg_05[0x18], em_msg_05[0x19]);
		}

		/* The descriptor block: f/1.0 wide open, f/32 the minimum
		 * (emount.h -- the dial's whole range is the selection
		 * channel), and never all zero -- a build that zeroed it was
		 * shown as F1.0 by an a9 II and refused autofocus (EA9.md §8). */
		{
			static const struct { uint8_t off, want; } D[] = {
				{ 0x32, 0x08 }, { 0x34, 0x00 }, { 0x36, 0xA0 },
				{ 0x39, 0x08 }, { 0x3A, 0x58 }, { 0x41, 0x01 },
			};
			unsigned k;

			for (k = 0; k < sizeof(D) / sizeof(D[0]); k++) {
				if (em_msg_05[D[k].off] != D[k].want) {
					fail("descriptor at frame %#04x is %#04x, "
					     "expected %#04x", D[k].off,
					     em_msg_05[D[k].off],
					     D[k].want);
				}
			}
		}

		/* THE REPLY ECHOES THE REQUESTED APERTURE, and message 0x05
		 * stays frozen at f/1.0 (stock's dynamic behaviour). */
		idx = aperture_cmd(0x73, 4864);          /* f/2.83 */
		if (idx >= 0) {
			const uint8_t *g = sent[idx];
			uint16_t a = g[6] | ((uint16_t)g[7] << 8);
			uint16_t b = g[8] | ((uint16_t)g[9] << 8);

			if (a != 4864 || b != 4864) {
				fail("0x1B reply carried %u/%u, expected the "
				     "request's 4864", a, b);
			}
			check_frame(idx, EM_ID_APERTURE, "aperture reply");
		}
		{
			uint16_t m5 = em_msg_05[6]
			              | ((uint16_t)em_msg_05[7] << 8);

			/* frozen: 0x05 stays at f/1.0 whatever 0x1B asks */
			if (m5 != 0x1000u) {
				fail("message 0x05 says %u, expected the "
				     "frozen f/1.0 (4096)", m5);
			}
		}
		if (em_aperture_req != 4864) {
			fail("the commanded aperture was not recorded (%u)",
			     em_aperture_req);
		}

	}

	/* --- message 0x04's RECORD STREAM --------------------------------- *
	 *
	 * The frame is a 13-byte header then tagged records, and its LENGTH is
	 * a consequence of the records in it.  Keying on length -- which an
	 * earlier build did -- can see a frame with one record and is blind to
	 * a frame with two.
	 */
	{
		struct em_focus_cmd cmd;
		uint8_t  f[64];
		uint16_t n;
		uint16_t clean_unknown;

		/* Build a 0x04 carrying the record bytes handed in. */
		#define REC_FRAME(...) do {                                   \
			static const uint8_t R[] = { __VA_ARGS__ };           \
			unsigned q;                                           \
			n = (uint16_t)(19 + sizeof(R) + 3);                   \
			memset(f, 0, sizeof(f));                              \
			f[0] = 0xF0; f[1] = (uint8_t)n; f[3] = 0x01;          \
			f[5] = 0x04;                                          \
			for (q = 0; q < sizeof(R); q++) { f[19 + q] = R[q]; } \
			f[n - 1] = 0x55;                                      \
			host_body_frame(f, n); em_poll();                     \
		} while (0)

		(void)em_take_focus_cmd(&cmd);

		/* EVERY FRAME IN THIS SECTION ARRIVES IN A PADDED WINDOW, the
		 * way a real body sends it: 16, 32 or 48 bytes whatever the
		 * frame's own length.  The walk must be bounded by the FRAME,
		 * not by the window -- reading to the end of the window takes
		 * in the checksum, the terminator and the padding, and 0x55 is
		 * a perfectly good operand byte. */
		host_pad_to = 48;
		clean_unknown = em_rec_unknown;

		/* MOVE, mode 0: absolute, the operand is the position. */
		REC_FRAME(0x1D, 0xEC, 0x12, 0x00, 0x00);
		if (!em_take_focus_cmd(&cmd)) {
			fail("a Move record queued no instruction");
		} else if (cmd.op != EM_OP_MOVE || cmd.target != 0x12EC) {
			fail("Move mode 0 decoded as op %u target %u",
			     cmd.op, cmd.target);
		}

		/* Mode 3: the operand is a distance code, not a position. */
		REC_FRAME(0x1D, 0x80, 0x01, 0x00, 0x03);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_MOVE_DIST
		    || cmd.target != 384) {
			fail("Move mode 3 (by distance) not decoded");
		}

		/* Mode 4: relative, and the operand is SIGNED. */
		REC_FRAME(0x1D, 0x9C, 0xFF, 0x00, 0x04);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_MOVE_REL
		    || cmd.delta != -100) {
			fail("Move mode 4 (relative) not decoded as -100");
		}

		/* Mode 6: relative in defocus units. */
		REC_FRAME(0x1D, 0x05, 0x00, 0x00, 0x06);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_MOVE_DEFOCUS
		    || cmd.delta != 5) {
			fail("Move mode 6 (defocus units) not decoded");
		}

		/* Each Move is counted under its mode, bit 3 ignored. */
		{
			uint16_t m0 = em_move_mode_n[0], m6 = em_move_mode_n[6];

			REC_FRAME(0x1D, 0x05, 0x00, 0x00, 0x06);
			(void)em_take_focus_cmd(&cmd);
			REC_FRAME(0x1D, 0xEC, 0x12, 0x00, 0x08);
			(void)em_take_focus_cmd(&cmd);
			if (em_move_mode_n[6] != m6 + 1
			    || em_move_mode_n[0] != m0 + 1) {
				fail("Move mode counts went %u->%u (mode 0), "
				     "%u->%u (mode 6)", m0, em_move_mode_n[0],
				     m6, em_move_mode_n[6]);
			}
		}

		/* BIT 3 OF THE MODE BYTE IS IGNORED.  A build that masked with
		 * 0x0F instead of 0x07 would read mode 8 as a mode of its own
		 * and silently drop every Move carrying it. */
		REC_FRAME(0x1D, 0xEC, 0x12, 0x00, 0x08);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_MOVE) {
			fail("mode bit 3 was not ignored");
		}

		/* A mode with no meaning is IGNORED, not guessed at. */
		REC_FRAME(0x1D, 0xEC, 0x12, 0x00, 0x05);
		if (em_take_focus_cmd(&cmd)) {
			fail("an unknown Move mode was acted on");
		}

		/* THE NO-TARGET SENTINEL must never be driven to.  Clamping it
		 * into the travel turns every idle frame carrying one into a
		 * full-travel slam toward the close stop. */
		REC_FRAME(0x1D, 0xFF, 0x7F, 0x00, 0x00);
		if (em_take_focus_cmd(&cmd)) {
			fail("the 0x7FFF no-target sentinel queued a move");
		}

		/* STOP is a one-byte record, not a frame length. */
		REC_FRAME(0x1C);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_STOP) {
			fail("a Stop record was not decoded");
		}

		/* TWO RECORDS IN ONE FRAME -- the row index then a stop, which
		 * is a 26-byte frame the protocol lists.  The walker must skip
		 * the 3-byte row index and find the Stop behind it; a
		 * length-keyed reader sees a length it has never heard of. */
		REC_FRAME(0x2F, 0x09, 0x0A, 0x1C);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_STOP) {
			fail("a Stop behind a row-index record was missed");
		}

		/* SCAN, 14 bytes, from the record observed on a native lens. */
		REC_FRAME(0x1F, 0x02, 0x02, 0x83, 0x88, 0x3D, 0x49, 0xED,
		          0x47, 0x3F, 0x46, 0x03, 0x00, 0x00);
		if (!em_take_focus_cmd(&cmd)) {
			fail("a Scan record queued no instruction");
		} else if (cmd.op != EM_OP_SCAN || cmd.scan_a != 0x493D
		           || cmd.scan_b != 0x47ED || cmd.scan_speed != 0x88
		           || cmd.scan_flags != 0x02) {
			fail("Scan decoded as op %u a=%u b=%u speed=%#04x",
			     cmd.op, cmd.scan_a, cmd.scan_b, cmd.scan_speed);
		}

		/* Each Scan is counted by its speed unit: bit 7 set is defocus
		 * units, clear is position units. */
		{
			uint16_t sp = em_scan_unit_n[0], sd = em_scan_unit_n[1];

			REC_FRAME(0x1F, 0x02, 0x02, 0x83, 0x88, 0x3D, 0x49, 0xED,
			          0x47, 0x3F, 0x46, 0x03, 0x00, 0x00);
			(void)em_take_focus_cmd(&cmd);
			REC_FRAME(0x1F, 0x02, 0x02, 0x83, 0x08, 0x3D, 0x49, 0xED,
			          0x47, 0x3F, 0x46, 0x03, 0x00, 0x00);
			(void)em_take_focus_cmd(&cmd);
			if (em_scan_unit_n[1] != sd + 1
			    || em_scan_unit_n[0] != sp + 1) {
				fail("Scan unit counts went %u->%u (position), "
				     "%u->%u (defocus)", sp, em_scan_unit_n[0],
				     sd, em_scan_unit_n[1]);
			}
		}

		/* A ROW INDEX THEN A SCAN -- the 39-byte form the protocol
		 * lists.  Two records, and the second only reachable if the
		 * first is sized right. */
		REC_FRAME(0x2F, 0x07, 0x08,
		          0x1F, 0x06, 0x02, 0x83, 0x98, 0x7D, 0x45, 0xF5,
		          0x43, 0x10, 0x52, 0x03, 0x00, 0x00);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_SCAN
		    || cmd.scan_a != 0x457D || cmd.scan_flags != 0x06) {
			fail("a Scan behind a row-index record was missed");
		}

		/* ...and a STOP behind a SCAN, which pins the Scan's own size
		 * from the other side: 13 bytes and the walk lands on an
		 * operand, 15 and it swallows the Stop. */
		REC_FRAME(0x1F, 0x02, 0x02, 0x83, 0x88, 0x3D, 0x49, 0xED,
		          0x47, 0x3F, 0x46, 0x03, 0x00, 0x00,
		          0x1C);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_STOP) {
			fail("a Stop behind a Scan was missed -- the Scan "
			     "record's size is wrong");
		}

		/* DRIVE, 8 bytes, with a signed velocity. */
		REC_FRAME(0x3C, 0x40, 0x00, 0xFF, 0, 0, 0, 0);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_DRIVE
		    || cmd.drive_vel != -256 || cmd.drive_param != 0x40) {
			fail("Drive not decoded");
		}

		/* A STOP BEHIND A DRIVE pins the Drive's size the same way. */
		REC_FRAME(0x3C, 0x40, 0x00, 0xFF, 0, 0, 0, 0, 0x1C);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_STOP) {
			fail("a Stop behind a Drive was missed -- the Drive "
			     "record's size is wrong");
		}

		/* QUERIES.  Both are 3 bytes and neither is an instruction:
		 * they must reach the query queue and leave focus alone. */
		(void)em_take_focus_cmd(&cmd);
		REC_FRAME(0x22, 0x34, 0x12, 0x2E, 0x80, 0x01);
		if (em_take_focus_cmd(&cmd)) {
			fail("a query queued a focus instruction");
		}
		{
			uint8_t  tag;
			uint16_t operand;

			if (!em_take_query(&tag, &operand) || tag != 0x22
			    || operand != 0x1234) {
				fail("the 0x22 query did not reach the queue");
			}
			if (!em_take_query(&tag, &operand) || tag != 0x2E
			    || operand != 0x0180) {
				fail("the 0x2E query did not reach the queue");
			}
			if (em_take_query(&tag, &operand)) {
				fail("a third query came out of a two-query frame");
			}
		}

		/* THE COMMAND CAPTURES: one per (length, first tag, Move
		 * mode), the first being the mode-0 Move sent first above. */
		{
			unsigned a, b;

			if (em_cap_used < 2 || em_cap[0].data[19] != 0x1D
			    || em_cap[0].data[23] != 0x00
			    || em_cap[0].declared != 27) {
				fail("command capture 0 is not the first Move "
				     "(%u captured)", em_cap_used);
			}
			for (a = 0; a < em_cap_used; a++) {
				if (em_cap[a].id != 0x04) {
					fail("capture %u is id %#04x", a,
					     em_cap[a].id);
				}
				for (b = 0; b < a; b++) {
					if (em_cap[a].declared == em_cap[b].declared
					    && em_cap[a].data[19] == em_cap[b].data[19]
					    && (em_cap[a].data[19] != 0x1D
					        || em_cap[a].data[23]
					           == em_cap[b].data[23])) {
						fail("captures %u and %u are the "
						     "same kind", b, a);
					}
				}
			}
		}

		/* EVERY WELL-FORMED FRAME ABOVE MUST HAVE WALKED CLEANLY.
		 *
		 * This is what catches a wrong record SIZE.  Decoding the
		 * fields of a record is not enough: if its size is short, the
		 * walk lands on an operand byte, reads it as a tag and stops --
		 * and every assertion above still passes, because the record
		 * itself decoded fine.  A size that is too long swallows the
		 * record behind it just as silently. */
		if (em_rec_unknown != clean_unknown) {
			fail("%u well-formed record(s) ended the walk -- a "
			     "record size is wrong",
			     em_rec_unknown - clean_unknown);
		}

		/* A BARE 0x04 -- 13 bytes of header and nothing else -- is the
		 * idle form, and carries no instruction.
		 *
		 * This is the frame the body sends a thousand times a session,
		 * and in a padded window it is where the damage started: the
		 * walk began at pl[13], which in a 22-byte frame is already the
		 * checksum, and ran on into the padding. */
		{
			uint16_t before_unknown = em_rec_unknown;

			n = 22;
			memset(f, 0, sizeof(f));
			f[0] = 0xF0; f[1] = (uint8_t)n; f[3] = 0x01; f[5] = 0x04;
			f[n - 1] = 0x55;
			host_body_frame(f, n); em_poll();
			if (em_take_focus_cmd(&cmd)) {
				fail("the bare 22-byte 0x04 queued an instruction");
			}
			if (em_rec_unknown != before_unknown) {
				fail("the bare 22-byte 0x04 was read as a bad record");
			}
		}

		/* AN UNKNOWN TAG ENDS THE WALK.  It cannot be skipped -- its
		 * size is exactly what is unknown -- so anything behind it is
		 * unreachable, and pretending otherwise would act on operand
		 * bytes read as tags. */
		{
			uint16_t before_unknown = em_rec_unknown;

			REC_FRAME(0x77, 0x1C);
			if (em_take_focus_cmd(&cmd)) {
				fail("the walker resynchronised past an unknown tag");
			}
			if (em_rec_unknown == before_unknown) {
				fail("an unknown tag was not counted");
			}
		}

		/* A RECORD THAT RUNS PAST THE END OF THE FRAME is the same
		 * case: a truncated Move must not be read out of the checksum
		 * bytes behind it. */
		{
			uint16_t before_unknown = em_rec_unknown;

			n = 19 + 2 + 3;          /* a 5-byte Move, 2 bytes of it */
			memset(f, 0, sizeof(f));
			f[0] = 0xF0; f[1] = (uint8_t)n; f[3] = 0x01; f[5] = 0x04;
			f[19] = 0x1D; f[20] = 0xEC;
			f[n - 1] = 0x55;
			host_body_frame(f, n); em_poll();
			if (em_take_focus_cmd(&cmd)) {
				fail("a truncated Move was acted on");
			}
			if (em_rec_unknown == before_unknown) {
				fail("a truncated record was not counted");
			}
		}

		/* THE NEWEST INSTRUCTION WINS.  Two frames, no poll between
		 * them: the second replaces the first, because that is what a
		 * new instruction does to a running one. */
		REC_FRAME(0x1D, 0x00, 0x11, 0x00, 0x00);
		REC_FRAME(0x1C);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_STOP) {
			fail("a Stop did not supersede the Move before it");
		}
		REC_FRAME(0x1C);
		REC_FRAME(0x1D, 0x00, 0x11, 0x00, 0x00);
		if (!em_take_focus_cmd(&cmd) || cmd.op != EM_OP_MOVE) {
			fail("a Move did not supersede the Stop before it");
		}

		/* A SHORT WINDOW is the other direction: a frame that declares
		 * more than arrived must not be read past what arrived. */
		{
			uint8_t before_bad = em_bad_frames;

			host_pad_to = 0;
			memset(f, 0, sizeof(f));
			f[0] = 0xF0; f[1] = 27; f[3] = 0x01; f[5] = 0x04;
			f[19] = 0x1D; f[20] = 0xEC; f[21] = 0x12;
			host_body_frame(f, 22);          /* 27 declared, 22 sent */
			em_poll();
			/* The Move's operand bytes never arrived, so there is
			 * no Move -- reading one would mean reading two bytes
			 * that were never sent. */
			if (em_take_focus_cmd(&cmd)) {
				fail("a frame shorter than it declared was read "
				     "past its own end");
			}
			if (em_bad_frames == before_bad) {
				fail("the short window was not noticed at all");
			}
		}

		host_pad_to = 0;
		#undef REC_FRAME
	}

	/* --- the 0x06 tail: events and query answers ---------------------- */
	{
		int before;

		/* An idle frame has no tail at all: in the 48-byte form
		 * pl[39..40] ARE the checksum, so there is no way to carry a
		 * block without growing the frame. */
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_len[before + 1] != EM06_LEN_IDLE) {
			fail("an idle message 0x06 was %u bytes",
			     sent_len[before + 1]);
		}

		/* ONE EVENT -> a 50-byte frame carrying code and parameter. */
		em_post_event(EM_REC_MOVE, 0x00);
		before = sent_n;
		host_frame_sync();
		em_poll();
		{
			const uint8_t *g = sent[before + 1];
			uint16_t cs = 0, k;

			if (sent_len[before + 1] != EM06_LEN_EVENT) {
				fail("the event frame was %u bytes",
				     sent_len[before + 1]);
			}
			if (g[1] != EM06_LEN_EVENT) {
				fail("the event frame's length byte is %u", g[1]);
			}
			if (g[0x2D] != 0x1D || g[0x2E] != 0x00) {
				fail("the Move event carried %#04x %#04x",
				     g[0x2D], g[0x2E]);
			}
			/* The checksum and terminator have MOVED by two. */
			for (k = 1; k <= EM06_LEN_EVENT - 4; k++) {
				cs += g[k];
			}
			if (g[EM06_LEN_EVENT - 3] != (cs & 0xFF)
			    || g[EM06_LEN_EVENT - 2] != (cs >> 8)
			    || g[EM06_LEN_EVENT - 1] != 0x55) {
				fail("the event frame's trailer did not move");
			}
		}

		/* The STOP event's parameter is 0x01, not 0x00.  Checking the
		 * code alone would pass on a build that always sent 0. */
		em_post_event(EM_REC_STOP, 0x01);
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent[before + 1][0x2D] != 0x1C
		    || sent[before + 1][0x2E] != 0x01) {
			fail("the Stop event carried %#04x %#04x",
			     sent[before + 1][0x2D], sent[before + 1][0x2E]);
		}

		/* A DRIVE event is FOUR bytes, not two. */
		em_post_event(EM_REC_DRIVE, 0x10);
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_len[before + 1] != 52) {
			fail("the Drive event frame was %u bytes, expected 52",
			     sent_len[before + 1]);
		}
		if (sent[before + 1][0x2D] != 0x3C
		    || sent[before + 1][0x2E] != 0x10
		    || sent[before + 1][0x2F] != 0x00
		    || sent[before + 1][0x30] != 0x00) {
			fail("the Drive event's 4-byte block is wrong");
		}

		/* ONE EVENT PER FRAME: two posted, two frames, in order. */
		em_post_event(EM_REC_MOVE, 0x00);
		em_post_event(EM_REC_STOP, 0x01);
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent[before + 1][0x2D] != 0x1D) {
			fail("the first of two events was not the older one");
		}
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent[before + 1][0x2D] != 0x1C) {
			fail("the second event did not follow on the next frame");
		}
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_len[before + 1] != EM06_LEN_IDLE) {
			fail("the event queue did not drain");
		}

		/* QUERY ANSWERS are 3-byte blocks, and several ride together. */
		em_post_query_answer(0x22, 0x0180);
		em_post_query_answer(0x2E, 0x1234);
		before = sent_n;
		host_frame_sync();
		em_poll();
		{
			const uint8_t *g = sent[before + 1];

			if (sent_len[before + 1] != EM06_LEN_IDLE + 6) {
				fail("two query answers made a %u-byte frame",
				     sent_len[before + 1]);
			}
			if (g[0x2D] != 0x22 || g[0x2E] != 0x80 || g[0x2F] != 0x01
			    || g[0x30] != 0x2E || g[0x31] != 0x34 || g[0x32] != 0x12) {
				fail("the query answers are not two 3-byte blocks");
			}
		}

		/* AN EVENT AND AN ANSWER IN THE SAME TAIL.  The event comes
		 * first, and the frame is long enough for both. */
		em_post_event(EM_REC_MOVE, 0x00);
		em_post_query_answer(0x22, 0x0700);
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_len[before + 1] != EM06_LEN_IDLE + 5
		    || sent[before + 1][0x2D] != 0x1D
		    || sent[before + 1][0x2F] != 0x22) {
			fail("an event and an answer did not share one tail");
		}

		/* THE TAIL MUST NOT RUN INTO PACKET 0x01.
		 *
		 * The frame is built in place, and packet 0x01 starts 56 bytes
		 * into the same table.  A tail that overran would corrupt the
		 * capability bitmap -- and the failure would surface as a
		 * broken handshake in some LATER session, nowhere near here.
		 * Four answers cannot fit; the ones that do not must WAIT. */
		{
			uint8_t saved[8];
			unsigned k;

			for (k = 0; k < 8; k++) {
				saved[k] = em_msg_01[k];
			}
			em_post_event(EM_REC_DRIVE, 0x10);
			em_post_query_answer(0x22, 0x0111);
			em_post_query_answer(0x22, 0x0222);
			em_post_query_answer(0x22, 0x0333);
			em_post_query_answer(0x22, 0x0444);

			before = sent_n;
			host_frame_sync();
			em_poll();
			if (sent_len[before + 1] > EM06_LEN_MAX) {
				fail("a %u-byte 0x06 overran its slot",
				     sent_len[before + 1]);
			}
			for (k = 0; k < 8; k++) {
				if (em_msg_01[k] != saved[k]) {
					fail("the tail wrote into packet 0x01 "
					     "at +%u", k);
					break;
				}
			}

			/* The answers that did not fit come out on the frames
			 * that follow, in order, none lost. */
			{
				uint16_t seen = 0;
				unsigned f;

				for (f = 0; f < 6; f++) {
					const uint8_t *g;
					uint16_t       q;

					before = sent_n;
					host_frame_sync();
					em_poll();
					g = sent[before + 1];
					for (q = 45; q + 2 < sent_len[before + 1] - 3 + 3; q += 3) {
						if (g[q] == 0x22) {
							seen++;
						}
					}
					if (sent_len[before + 1] == EM06_LEN_IDLE) {
						break;
					}
				}
				if (seen < 3) {
					fail("only %u of the 4 answers followed",
					     seen);
				}
			}
		}

		/* And the frame after a tail is a valid 48-byte frame again --
		 * a tail must not corrupt what follows it. */
		before = sent_n;
		host_frame_sync();
		em_poll();
		{
			const uint8_t *g = sent[before + 1];
			uint16_t cs = 0, k;

			if (sent_len[before + 1] != EM06_LEN_IDLE) {
				fail("the frame after a tail was %u bytes",
				     sent_len[before + 1]);
			}
			for (k = 1; k <= EM06_LEN_IDLE - 4; k++) {
				cs += g[k];
			}
			if (g[EM06_LEN_IDLE - 3] != (cs & 0xFF)
			    || g[EM06_LEN_IDLE - 2] != (cs >> 8)
			    || g[EM06_LEN_IDLE - 1] != 0x55) {
				fail("the frame after a tail has a bad trailer");
			}
		}
	}

	/* --- message 0x06 payload[25]: the SCAN progress byte ------------- *
	 *
	 * It belongs to the Scan instruction and to nothing else.  An earlier
	 * build stepped it on every move, which is not what the field means.
	 */
	{
		const uint16_t OFF = 0x1F;
		int before;

		static const uint8_t WANT[] = {
			EM_SCAN_ACCEPTED, EM_SCAN_SWEEPING, EM_SCAN_SWEEPING,
			EM_SCAN_DONE, EM_SCAN_IDLE, EM_SCAN_IDLE,
		};
		unsigned k, ev_frame = 0;

		/* Through the approach it is 0x00, however long that takes. */
		em_set_scan_state(EM_SCAN_IDLE);
		host_frame_sync(); em_poll();
		if (em_msg_06[OFF] != EM_SCAN_IDLE) {
			fail("the scan byte is %#04x during the approach",
			     em_msg_06[OFF]);
		}

		/* Launch, two frames of sweep, finish: one value per frame,
		 * read off the frames actually sent. */
		em_scan_launch();
		for (k = 0; k < sizeof(WANT); k++) {
			if (k == 3) {
				em_scan_finish();
			}
			before = sent_n;
			host_frame_sync();
			em_poll();
			if (sent[before + 1][0x1F] != WANT[k]) {
				fail("scan frame %u carried %#04x, expected %#04x",
				     k, sent[before + 1][0x1F], WANT[k]);
			}
		}

		/* 1F 00 five frames after the byte returned to 0x00, and only
		 * once.  Frame 4 above was the return; count on from there. */
		for (k = 0; k < 8; k++) {
			before = sent_n;
			host_frame_sync();
			em_poll();
			if (sent_len[before + 1] > EM06_LEN_IDLE
			    && sent[before + 1][0x2D] == EM_REC_SCAN) {
				if (ev_frame) {
					fail("1F 00 sent twice");
				}
				ev_frame = k + 6;
			}
		}
		if (ev_frame != 9) {
			fail("1F 00 came %u frames after the return to idle, "
			     "expected 5", ev_frame ? ev_frame - 4 : 0);
		}

		/* A new instruction cancels a pending 1F 00. */
		em_scan_launch();
		em_scan_finish();
		for (k = 0; k < 6; k++) {
			host_frame_sync(); em_poll();
		}
		em_set_scan_state(EM_SCAN_IDLE);
		for (k = 0; k < 8; k++) {
			before = sent_n;
			host_frame_sync();
			em_poll();
			if (sent_len[before + 1] > EM06_LEN_IDLE
			    && sent[before + 1][0x2D] == EM_REC_SCAN) {
				fail("a cancelled 1F 00 was still sent");
			}
		}
	}

		/* --- message 0x06 payload[0..3], [20..21], the STOCK semantics --
		 *
		 * Both position fields carry the latest encoder poll (g_pos_now,
		 * no frame latch, no forecast: the latched-and-forecast pair fed
		 * the body's AF loop a stale lead term and it ping-ponged, shot
		 * to shot).  At rest pl[2..3] still holds the first rest frame's
		 * value: the body takes 13 unchanged frames as end-of-Drive. */
		{
			int before;
			const uint8_t *f;

#define SEND06(pos_after) do { \
			em_set_focus_position((pos_after), (pos_after)); \
			before = sent_n; em_poll(); f = sent[before + 1]; } while (0)
#define POS(off) ((uint16_t)(f[off] | (f[(off) + 1] << 8)))

			/* At rest: pl[20..21] follows the fresh position;
			 * pl[2..3] holds the first rest frame's value. */
			em_set_motor(0);
			em_set_focus_position(5000, 5060);
			host_frame_sync();
			before = sent_n; em_poll(); f = sent[before + 1];
			em_sample_position(5040);
			em_set_focus_position(5040, 5100);
			host_frame_sync();
			before = sent_n; em_poll(); f = sent[before + 1];
			if (POS(0x1A) != 5040 || POS(0x08) != 5000) {
				fail("at rest pl[20..21] %u pl[2..3] %u, want 5040 5000",
				     POS(0x1A), POS(0x08));
			}
			/* Running: pl[20..21] is the fresh position, and
			 * pl[2..3] = POS_A leads it by the forecast term
			 * (84b923b restored A = now + forecast06).  This
			 * test pins the FULL-scale lead -- pin the scale
			 * regardless of the firmware default. */
			em_set_posa_scale(100);
			em_set_motor(1);
			host_frame_sync();
			em_sample_position(5050);
			em_set_focus_position(5050, 5300);
			before = sent_n; em_poll(); f = sent[before + 1];
			if (POS(0x1A) != 5050 || POS(0x08) != 5112) {
				fail("running pl[20..21] %u pl[2..3] %u, want 5050 5112",
				     POS(0x1A), POS(0x08));
			}
			host_frame_sync();
			em_sample_position(5090);
			em_set_focus_position(5090, 5100);
			before = sent_n; em_poll(); f = sent[before + 1];
			if (POS(0x08) != 5100) {
				fail("running pl[2..3] %u, want the forecast clamped at the target 5100",
				     POS(0x08));
			}
			/* The position is clamped into the advertised travel. */
			host_frame_sync();
			em_sample_position(5600);
			em_set_focus_position(99999, 99999);
			before = sent_n; em_poll(); f = sent[before + 1];
			if (POS(0x08) != ENC_TRAVEL_HI) {
				fail("pl[2..3] was not clamped (%u)", POS(0x08));
			}
			em_set_motor(0);

			/* Still at rest, the encoder jitters: pl[20..21] follows
			 * it, pl[2..3] holds the position it took on the first
			 * rest frame. */
			em_set_focus_position(5203, 5203);
			host_frame_sync();
			before = sent_n; em_poll(); f = sent[before + 1];
			em_set_focus_position(5198, 5198);
			host_frame_sync();
			before = sent_n; em_poll(); f = sent[before + 1];
			if (POS(0x1A) != 5198 || POS(0x08) != 5203) {
				fail("at rest with jitter sent %u %u, want 5198 5203",
				     POS(0x1A), POS(0x08));
			}
			em_set_motor(0);

		/* pl[0..1]: idle, running each way. */
		em_set_motor(0);  host_frame_sync(); SEND06(4800);
		if (f[6] != 0x82 || f[7] != 0x00) {
			fail("at rest reported %02x %02x", f[6], f[7]);
		}
		em_set_motor(1);  host_frame_sync(); SEND06(4800);
		if (f[6] != 0x02 || f[7] != 0x02) {
			fail("running up reported %02x %02x", f[6], f[7]);
		}
		em_set_motor(-1); host_frame_sync(); SEND06(4800);
		if (f[6] != 0x02 || f[7] != 0x04) {
			fail("running down reported %02x %02x", f[6], f[7]);
		}
		/* Running at the frame sync counts even if stopped by the send... */
		em_set_motor(1);  host_frame_sync(); em_set_motor(0); SEND06(4800);
		if (f[6] != 0x02 || f[7] != 0x02) {
			fail("stopped after the sync reported %02x %02x", f[6], f[7]);
		}
		/* ...and is gone one frame later. */
		host_frame_sync(); SEND06(4800);
		if (f[6] != 0x82 || f[7] != 0x00) {
			fail("a frame later reported %02x %02x", f[6], f[7]);
		}
		/* Started after the sync: running now. */
		host_frame_sync(); em_set_motor(-1); SEND06(4800);
		if (f[6] != 0x02 || f[7] != 0x04) {
			fail("started after the sync reported %02x %02x", f[6], f[7]);
		}
		/* Reversed but still coasting up: the direction it moved. */
		em_set_motor(-1);
		host_frame_sync(); em_sample_position(5000);
		host_frame_sync(); em_sample_position(5040);
		em_set_focus_position(5040, 4800);
		before = sent_n; em_poll(); f = sent[before + 1];
		if (f[6] != 0x02 || f[7] != 0x02) {
			fail("coasting up after a reversal reported %02x %02x",
			     f[6], f[7]);
		}
		/* Barely moving: the commanded direction. */
		host_frame_sync(); em_sample_position(5041);
		em_set_focus_position(5041, 4800);
		before = sent_n; em_poll(); f = sent[before + 1];
		if (f[7] != 0x04) {
			fail("turning point reported direction %02x", f[7]);
		}
		em_set_motor(0); host_frame_sync();

		/* Near-limit bits from the current position against the limits
		 * in the frame. */
		host_frame_sync(); SEND06(4144);
		if (!(f[6] & 0x10)) {
			fail("at the lower limit, bit 4 is clear (%02x)", f[6]);
		}
		host_frame_sync(); SEND06(5632);
		if (!(f[6] & 0x08)) {
			fail("at the upper limit, bit 3 is clear (%02x)", f[6]);
		}
		host_frame_sync(); SEND06(4800);
		if (f[6] & 0x18) {
			fail("mid-travel set a near-limit bit (%02x)", f[6]);
		}
#undef SEND06
#undef POS
	}

	/* --- message 0x06 payload[32..38]: the trace within the frame ------ */
	{
		const uint8_t *h = &em_msg_06[0x26];
		uint32_t base;
		unsigned f, t, k;
		int sum = 0;

		/* Three 20 ms frames, the lens moving +2 units per ms, sampled
		 * every millisecond as the servo loop would. */
		for (f = 0; f < 3; f++) {
			base = host_millis;
			host_frame_sync();
			for (t = 0; t < 20; t++) {
				host_millis = base + t;
				em_sample_position(4800 + 2 * (int)(f * 20 + t));
			}
			host_millis = base + 20;
		}
		if (em_frame_period_ms != 20) {
			fail("frame period %u, test assumes 20", em_frame_period_ms);
		}
		host_frame_sync();
		em_sample_position(4800 + 2 * 60);

		/* Eighths of 20 ms fall at 2.5 ms steps, interpolated out of the
		 * millisecond readings at exactly those instants: 5 units each,
		 * L[1] at 2.5 ms .. L[8] at the sync.  Older minus newer, so a
		 * move up reads negative. */
		{
			static const int8_t want[7] = { -5, -5, -5, -5, -5, -5, -5 };

			for (k = 0; k < 7; k++) {
				sum += (int8_t)h[k];
				if ((int8_t)h[k] != want[k]) {
					fail("pl[%u] = %d, want %d", 32 + k,
					     (int8_t)h[k], want[k]);
				}
			}
		}
		if (sum != -35) {
			fail("the trace sums to %d, not -35 (L[1]..L[8])", sum);
		}
		{
			int before = sent_n;

			em_poll();
			if (sent_n <= before + 1) {
				fail("no 0x06 with the trace");
			}
			/* 0x1A used to assert the sync-latched position here;
			 * the position fields are the fresh poll now (see the
			 * STOCK-semantics block above). */
		}

		/* A blocking step: no reading from 4 to 16 ms.  The eighths in
		 * the gap are interpolated across it, not piled up at its end. */
		base = host_millis;
		for (t = 0; t < 20; t++) {
			if (t > 4 && t < 16) {
				continue;
			}
			host_millis = base + t;
			em_sample_position(4920 + 2 * (int)t);
		}
		host_millis = base + 20;
		host_frame_sync();
		em_sample_position(4920 + 40);
		for (k = 0; k < 7; k++) {
			if ((int8_t)h[k] != -5) {
				fail("across a gap pl[%u] = %d, want -5", 32 + k,
				     (int8_t)h[k]);
			}
		}

		/* The first reading after the sync comes 3 ms late: the latch is
		 * still the position AT the sync, not 3 ms of travel past it. */
		base = host_millis;
		for (t = 0; t < 20; t++) {
			host_millis = base + t;
			em_sample_position(4960 + 2 * (int)t);
		}
		host_millis = base + 20;
		host_frame_sync();
		host_millis = base + 23;
		em_sample_position(4960 + 2 * 23);
		{
			int before = sent_n;

			em_poll();
			if (sent_n <= before + 1) {
				fail("no 0x06 after the late reading");
			}
			/* 0x1A used to assert the sync-time latch here; the
			 * position fields are the fresh poll now. */
		}
		for (k = 0; k < 7; k++) {
			if ((int8_t)h[k] != -5) {
				fail("with a late reading pl[%u] = %d, want -5",
				     32 + k, (int8_t)h[k]);
			}
		}

		/* No reading after the sync before 0x06 goes out: the last two
		 * readings are projected to it (1 ms past the newest, +2). */
		base = host_millis;
		for (t = 0; t < 19; t++) {
			host_millis = base + t;
			em_sample_position(5006 + 2 * (int)t);
		}
		host_millis = base + 19;
		host_frame_sync();
		{
			int before = sent_n;

			em_set_motor(1);
			em_poll();
			em_set_motor(0);
			if (sent_n <= before + 1) {
				fail("no 0x06 for the projected latch");
			}
			/* 0x1A used to assert the projected latch here; the
			 * position fields are the fresh poll now. */
		}

		/* Reading every 0.1 ms through a 30 ms frame, the longest one:
		 * readings closer than 0.625 ms overwrite the newest entry instead
		 * of flushing the ring, so the whole frame is still there.  2
		 * units/ms in 1-unit steps, so 7.5 per eighth: each step -7 or -8,
		 * L[1] at 3.75 ms, 52 or 53 units below L[8].  A flushed ring would
		 * hold only the last few ms and flatten the early eighths. */
		{
			unsigned us;
			int sum30 = 0;

			base = host_millis;
			host_frame_sync();
			for (us = 0; us < 30000; us += 100) {
				host_millis = base + us / 1000;
				host_us     = us % 1000;
				em_sample_position(5100 + (int)(us / 500));
			}
			host_millis = base + 30;
			host_us     = 0;
			host_frame_sync();
			em_sample_position(5100 + 60);
			for (k = 0; k < 7; k++) {
				sum30 += (int8_t)h[k];
				if ((int8_t)h[k] < -8 || (int8_t)h[k] > -7) {
					fail("reading every 0.1 ms pl[%u] = %d, want -7/-8",
					     32 + k, (int8_t)h[k]);
				}
			}
			if (sum30 < -53 || sum30 > -52) {
				fail("reading every 0.1 ms the trace sums to %d", sum30);
			}
		}

		/* Two seconds with no reading, and the lens has moved meanwhile.
		 * Readings resume halfway through a frame: the eighths before
		 * them must not reach back two seconds to the old position --
		 * the stale ring is dropped, and the trace is flat. */
		host_millis += 2000;
		host_frame_sync();
		base = host_millis;
		for (t = 10; t < 20; t++) {
			host_millis = base + t;
			em_sample_position(5300);
		}
		host_millis = base + 20;
		host_frame_sync();
		em_sample_position(5300);
		for (k = 0; k < 7; k++) {
			if (h[k] != 0) {
				fail("after a stale ring pl[%u] = %d, want 0", 32 + k,
				     (int8_t)h[k]);
			}
		}

		/* A frame across the 32-bit wrap of micros(). */
		host_millis = 4294967u - 30u;
		host_frame_sync();
		em_sample_position(5000);
		base = host_millis;
		for (t = 0; t < 20; t++) {
			host_millis = base + t;
			em_sample_position(5000 + 2 * (int)t);
		}
		host_millis = base + 20;
		host_frame_sync();
		base = host_millis;
		for (t = 0; t < 20; t++) {
			host_millis = base + t;
			em_sample_position(5040 + 2 * (int)t);
		}
		host_millis = base + 20;
		host_frame_sync();
		em_sample_position(5080);
		for (k = 0; k < 7; k++) {
			if ((int8_t)h[k] != -5) {
				fail("across the micros() wrap pl[%u] = %d, want -5",
				     32 + k, (int8_t)h[k]);
			}
		}

		/* At rest it is all zero again one frame later. */
		base = host_millis;
		for (t = 0; t < 20; t++) {
			host_millis = base + t;
			em_sample_position(4800 + 2 * 60);
		}
		host_millis = base + 20;
		host_frame_sync();
		em_sample_position(4800 + 2 * 60);
		for (k = 0; k < 7; k++) {
			if (h[k] != 0) {
				fail("a lens at rest reported pl[%u] = %d", 32 + k,
				     (int8_t)h[k]);
			}
		}
	}

	/* --- message 0x05's focus reports --------------------------------- */
	{
		em_set_subject_distance(0x0700, 0xFF, 0x00);
		if (em_msg_05[0x1A] != 0x00
		    || em_msg_05[0x1B] != 0x07) {
			fail("the subject distance is not at pl[20..21]");
		}
		if (em_msg_05[0x1D] != 0xFF) {
			fail("the coarse distance is not at pl[23]");
		}
		/* 0x28 / 0x35 pl[0..3] repeat 0x05 pl[20..23], pl[2] zero. */
		em_set_subject_distance(0x0181, 0xE0, 0x00);
		if (em_msg_28[0x06] != 0x81 || em_msg_28[0x07] != 0x01
		    || em_msg_28[0x08] != 0x00 || em_msg_28[0x09] != 0xE0) {
			fail("0x28 pl[0..3] does not follow the subject distance");
		}
		if (em_msg_35[0x06] != 0x81 || em_msg_35[0x07] != 0x01
		    || em_msg_35[0x08] != 0x00 || em_msg_35[0x09] != 0xE0) {
			fail("0x35 pl[0..3] does not follow the subject distance");
		}
		em_set_subject_distance(0x0700, 0xFF, 0x00);

		/* pl[22]: bit 7 always set on a lens that reports motion, bit 6
		 * only while something is moving.  Setting bit 6 must not
		 * disturb the per-lens bits below it. */
		em_msg_05[0x1C] = 0x80;
		em_set_in_motion(1);
		if (em_msg_05[0x1C] != 0xC0) {
			fail("in-motion did not set bit 6 (%#04x)",
			     em_msg_05[0x1C]);
		}
		em_set_in_motion(0);
		if (em_msg_05[0x1C] != 0x80) {
			fail("at rest did not clear bit 6 (%#04x)",
			     em_msg_05[0x1C]);
		}

		/* pl[17..19]: the aperture ring at A, all zero as in the
		 * template.  This suite never runs aperture_reset (main.c),
		 * so nothing here reports the ring; em_ap_manual's bytes are
		 * checked in the 0x05 section above. */
		if (em_msg_05[0x17] || em_msg_05[0x18] || em_msg_05[0x19]) {
			fail("the template's aperture ring is not at A");
		}
	}


	/* --- message 0x08's request: recorded, never acted on ------------ *
	 *
	 * pl[1] bit 7 was once read as "fill 0x28 / 0x35 pl[9..10]".  The a7C II
	 * sets it as a constant and never reads it back, and those bytes are an
	 * aperture offset this lens reports as zero.  So both values of the bit
	 * must leave them zero.
	 */
	{
		uint8_t  f[24];
		uint16_t n = 17;          /* 6 header + 8 payload + 3 trailer */
		uint16_t before_n = em_m08_n;
		unsigned pass;

		memset(f, 0, sizeof(f));
		f[0] = 0xF0; f[1] = (uint8_t)n; f[3] = 0x02; f[5] = 0x08;
		f[6] = 0xC2;
		f[n - 1] = 0x55;
		for (pass = 0; pass < 2; pass++) {
			f[4] = (uint8_t)pass;
			f[7] = pass ? 0x61 : 0xE1;   /* bit 7 set, then clear */
			host_body_frame(f, n);
			em_poll();
			if (em_msg_28[0x0F] || em_msg_28[0x10]
			    || em_msg_35[0x0F] || em_msg_35[0x10]) {
				fail("0x28/0x35 pl[9..10] filled with pl[1] = "
				     "0x%02X", f[7]);
			}
		}
		if (em_m08_n != (uint16_t)(before_n + 2)) {
			fail("the 0x08 requests were not counted");
		}
		/* THE FIRST REQUEST IS THE ONE CAPTURED.  The body sends 0x08
		 * once per session, so the capture must be the handshake's --
		 * a 10-byte frame with pl[1] = 0 -- and neither of the two
		 * 17-byte ones sent just now may have overwritten it. */
		if (em_m08[0] != 0xF0 || em_m08[5] != 0x08) {
			fail("the captured bytes are not a 0x08 frame");
		}
		if (em_m08_len != 10 || em_m08[1] != 10) {
			fail("a later 0x08 overwrote the first: %u bytes, "
			     "length field %u", em_m08_len, em_m08[1]);
		}
	}

	/* --- the body's capability offer -------------------------------- */
	{
		uint8_t req2[64];
		uint16_t n2 = 17;         /* 6 header + 8 payload + 3 trailer */

		memset(req2, 0, sizeof(req2));
		req2[0] = 0xF0;
		req2[1] = (uint8_t)n2;
		req2[3] = 0x02;
		req2[5] = EM_ID_SESSION;
		req2[6] = 0xFF; req2[7] = 0xFF; req2[8] = 0xFF; req2[9] = 0xFF;
		req2[10] = 0xFF; req2[11] = 0xFF; req2[12] = 0xFF; req2[13] = 0x1F;
		req2[n2 - 1] = 0x55;

		/* A frame too short to hold 8 payload bytes must be REJECTED,
		 * not read into the terminator. */
		{
			uint8_t shortf[64];
			uint16_t ns = 14;

			memset(shortf, 0, sizeof(shortf));
			shortf[0] = 0xF0; shortf[1] = (uint8_t)ns; shortf[3] = 0x02;
			shortf[5] = EM_ID_SESSION;
			shortf[6] = 0xAA; shortf[ns - 1] = 0x55;
			host_body_frame(shortf, ns);
			em_poll();
			if (em_body_offer[0] == 0xAA) {
				fail("a 14-byte 0x01 was read as an 8-byte offer");
			}
		}
		host_body_frame(req2, n2);
		em_poll();

		if (em_body_offer[0] != 0xFF || em_body_offer[7] != 0x1F) {
			fail("the body's capability offer was not captured (%02x..%02x)",
			     em_body_offer[0], em_body_offer[7]);
		}
	}

	/* --- messages 0x3A/0x3B: the paged optical file ------------------- */
	{
		uint8_t  req[16];
		uint8_t  file[488];
		uint16_t n, k;
		int      before, i;
		unsigned page;

		/* Select the LF file. */
		n = make_request(req, 0x03, 0x21, 0x3A, 0x00, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n != before + 1 || sent_len[before] != 32) {
			fail("0x3A pl[0]=00: %d frame(s), %u bytes, want one of 32",
			     sent_n - before, sent_n > before ? sent_len[before] : 0);
		} else {
			const uint8_t *f = sent[before];

			check_frame(before, 0x3A, "0x3A file size");
			if (f[3] != 0x03 || f[4] != 0x00) {
				fail("0x3A: class/seq %02x %02x, want 03 00", f[3], f[4]);
			}
			if ((f[7] | (f[8] << 8)) != OPTICAL_FILE_LEN + 16
			    || f[11] != 1 || f[12] != 0) {
				fail("0x3A: size %u pages %u, want %u and 1",
				     f[7] | (f[8] << 8), f[11] | (f[12] << 8),
				     OPTICAL_FILE_LEN + 16);
			}
		}

		/* The file itself: chunks consistent with LF's length, one
		 * aperture plus the end marker, and a check word that is the XOR
		 * of every u32 LE word before it (msg_0x3B.md). */
		{
			const uint8_t *o = optical_file;
			uint32_t x = 0, lf = rd32(o + 4);
			unsigned p = 16, nchunk = 0;

			if (o[0] != 'L' || o[1] != 'F' || lf + 16 != OPTICAL_FILE_LEN) {
				fail("optical file: LF header or length %u wrong", lf);
			}
			for (k = 0; k + 4u < OPTICAL_FILE_LEN; k += 4) {
				x ^= rd32(o + k);
			}
			if (x != rd32(o + OPTICAL_FILE_LEN - 4)) {
				fail("optical file: check word %08x, want %08x",
				     rd32(o + OPTICAL_FILE_LEN - 4), x);
			}
			while (p + 8 <= OPTICAL_FILE_LEN - 4) {
				const uint8_t *c = o + p;

				if (c[0] == 'E' && c[1] == 'D'
				    && (c[8 + 6] | (c[8 + 7] << 8)) != 2) {
					fail("optical file: ED has %u apertures, want 2",
					     c[8 + 6] | (c[8 + 7] << 8));
				}
				if (c[0] == 'C' && c[1] == 'S'
				    && (c[8 + 4] | (c[8 + 5] << 8)) != 2) {
					fail("optical file: CS has %u apertures, want 2",
					     c[8 + 4] | (c[8 + 5] << 8));
				}
				p += (c[2] | (c[3] << 8)) + rd32(c + 4);
				nchunk++;
			}
			if (p != OPTICAL_FILE_LEN - 4 || nchunk != 3) {
				fail("optical file: %u chunks end at %u, want 3 at %u",
				     nchunk, p, OPTICAL_FILE_LEN - 4);
			}
		}

		/* Read it back, page by page, and join the pages. */
		memset(file, 0xAA, sizeof(file));
		for (page = 1; page <= 1; page++) {
			n = make_request(req, 0x03, (uint8_t)(0x30 + page), 0x3B,
			                 (uint8_t)page, 0x00);
			before = sent_n;
			host_body_frame(req, n);
			em_poll();
			if (sent_n != before + 1 || sent_len[before] != 500) {
				fail("0x3B page %u: no 500-byte reply", page);
				continue;
			}
			check_frame(before, 0x3B, "0x3B page");
			if (sent[before][2] != 0x01 || sent[before][3] != 0x03
			    || sent[before][6] != 0x00 || sent[before][7] != page) {
				fail("0x3B page %u: header %02x %02x .. %02x %02x", page,
				     sent[before][2], sent[before][3],
				     sent[before][6], sent[before][7]);
			}
			memcpy(&file[(page - 1) * 488], &sent[before][9], 488);
		}
		if (memcmp(file, optical_file, OPTICAL_FILE_LEN) != 0) {
			fail("the 0x3B page does not hold the LF file");
		}
		for (k = OPTICAL_FILE_LEN; k < sizeof(file); k++) {
			if (file[k] != 0) {
				fail("0x3B: byte %u past the file's end is %02x", k, file[k]);
				break;
			}
		}

		/* A page past the end is clamped to the last. */
		n = make_request(req, 0x03, 0x40, 0x3B, 9, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n == before + 1
		    && (sent[before][7] != 9
		        || memcmp(&sent[before][9], &file[0], 488) != 0)) {
			fail("0x3B page 9 was not answered with the last page");
		}

		/* Another entry's file (lens_cfg_apply sets em_optical_file):
		 * served from the next 0x3A selection on. */
		{
			static uint8_t other[OPTICAL_FILE_LEN];

			memcpy(other, optical_file, OPTICAL_FILE_LEN);
			other[OPTICAL_FILE_LEN - 5] ^= 0x5A;    /* inside LC */
			em_optical_file = other;
			n = make_request(req, 0x03, 0x44, 0x3A, 0x00, 0x00);
			host_body_frame(req, n);
			em_poll();
			n = make_request(req, 0x03, 0x45, 0x3B, 1, 0x00);
			before = sent_n;
			host_body_frame(req, n);
			em_poll();
			if (sent_n != before + 1
			    || memcmp(&sent[before][9], other, OPTICAL_FILE_LEN) != 0) {
				fail("0x3B does not serve em_optical_file after a switch");
			}
			em_optical_file = optical_file;
		}

		/* The one-page object: announced as one page, sent whole. */
		n = make_request(req, 0x03, 0x41, 0x3A, 0x08, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n != before + 1 || sent[before][7] != 0x3A
		    || sent[before][11] != 1) {
			fail("0x3A pl[0]=08: wrong or missing reply");
		}
		n = make_request(req, 0x03, 0x42, 0x3B, 1, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n != before + 1) {
			fail("0x3B of the one-page object: no reply");
		} else {
			check_frame(before, 0x3B, "0x3B one-page object");
			for (i = 9; i < 497; i++) {
				if (sent[before][i] != optical_page08[i]) {
					fail("0x3B one-page object differs at %d", i);
					break;
				}
			}
		}

		/* Any other selector clears it: no reply, and pages are empty. */
		n = make_request(req, 0x03, 0x43, 0x3A, 0x05, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n != before) {
			fail("0x3A pl[0]=05 was answered");
		}
		n = make_request(req, 0x03, 0x44, 0x3B, 1, 0x00);
		before = sent_n;
		host_body_frame(req, n);
		em_poll();
		if (sent_n == before + 1) {
			for (i = 9; i < 497; i++) {
				if (sent[before][i] != 0) {
					fail("0x3B with nothing selected carries data");
					break;
				}
			}
		} else {
			fail("0x3B with nothing selected: no reply");
		}
	}

	/* --- 0x05 pl[77..80]: the row the body asked for, two cycles later --
	 * The body's sequence to a SELP1650, as captured, then an init tag, a
	 * tag at each end of the table and one past it.  Each cycle is the lens's
	 * status pair followed by the body's 0x03, in that order on the wire. */
	{
		static const uint8_t REQ[][2] = {
			{ 0x15, 0x16 }, { 0x15, 0x16 }, { 0x15, 0x17 }, { 0x15, 0x17 },
			{ 0x09, 0x0B }, { 0x07, 0x07 }, { 0x14, 0x14 }, { 0x15, 0x15 },
			{ 0x0C, 0x0C }, { 0x06, 0x06 }, { 0x00, 0x00 },
		};
		static const uint8_t TBL[14] = { 0x06, 0x06, 0x0C, 0x0C, 0x12, 0x12,
		                                 0x0A, 0x0A, 0x14, 0x14, 0x1E, 0x1E,
		                                 0x32, 0x32 };
		const unsigned NREQ = sizeof(REQ) / sizeof(REQ[0]);
		uint8_t m03[32], m03s[29];
		uint16_t row_n0 = em_row_req_n;
		unsigned k;

		/* The native 23-byte payload: 20-byte header, then 2F lo hi. */
		memset(m03, 0, sizeof(m03));
		m03[0] = 0xF0; m03[1] = 32; m03[3] = 0x01; m03[5] = 0x03;
		m03[26] = 0x2F; m03[31] = 0x55;
		/* The 20-byte adapter form, with nothing where a record would go. */
		memset(m03s, 0, sizeof(m03s));
		m03s[0] = 0xF0; m03s[1] = 29; m03s[3] = 0x01; m03s[5] = 0x03;
		m03s[28] = 0x55;

		/* Clear whatever earlier tests left in the two-stage latch. */
		m03[27] = 0; m03[28] = 0;
		for (k = 0; k < 2; k++) {
			host_body_frame(m03, sizeof(m03)); em_poll();
			host_frame_sync(); em_poll();
		}

		for (k = 0; k < NREQ + 2; k++) {
			int before = sent_n;

			host_frame_sync();
			em_poll();
			if (sent_n != before + 2) {
				fail("row index cycle %u: no status pair", k);
				continue;
			}
			check_frame(before, 0x05, "0x05 with a row index");
			if (k >= 2) {
				const uint8_t *f = sent[before];
				const uint8_t *want = REQ[k - 2];
				uint8_t t = (uint8_t)(want[1] - 7u);
				uint8_t w80 = (t < 14) ? TBL[t] : 0;

				if (f[0x53] != want[0] || f[0x54] != want[1]
				    || f[0x55] != 0 || f[0x56] != w80) {
					fail("0x05 pl[77..80] = %02x %02x %02x %02x "
					     "two cycles after a request for %02x %02x; "
					     "expected %02x %02x 00 %02x",
					     f[0x53], f[0x54], f[0x55], f[0x56],
					     want[0], want[1], want[0], want[1], w80);
				}
			}
			if (k < NREQ) {
				m03[27] = REQ[k][0];
				m03[28] = REQ[k][1];
				host_body_frame(m03, sizeof(m03));
				em_poll();
			}
		}
		if ((uint16_t)(em_row_req_n - row_n0) != 2 + NREQ) {
			fail("row requests counted %u, expected %u",
			     (unsigned)(uint16_t)(em_row_req_n - row_n0), 2 + NREQ);
		}

		/* The adapter form carries no request, so the index holds. */
		m03[27] = 0x15; m03[28] = 0x16;
		host_body_frame(m03, sizeof(m03)); em_poll();
		for (k = 0; k < 4; k++) {
			int before = sent_n;

			host_frame_sync(); em_poll();
			if (k >= 1 && sent_n == before + 2
			    && (sent[before][0x53] != 0x15 || sent[before][0x54] != 0x16)) {
				fail("the 20-byte 0x03 changed the row index to %02x %02x",
				     sent[before][0x53], sent[before][0x54]);
			}
			host_body_frame(m03s, sizeof(m03s)); em_poll();
		}

		/* A 0x2F in a 0x04's records counts as a request too. */
		{
			uint8_t m04[25];
			int before;

			memset(m04, 0, sizeof(m04));
			m04[0] = 0xF0; m04[1] = 25; m04[3] = 0x01; m04[5] = 0x04;
			m04[19] = 0x2F; m04[20] = 0x0B; m04[21] = 0x0C; m04[24] = 0x55;
			host_body_frame(m04, sizeof(m04)); em_poll();
			host_frame_sync(); em_poll();
			before = sent_n;
			host_frame_sync(); em_poll();
			if (sent_n == before + 2
			    && (sent[before][0x53] != 0x0B || sent[before][0x54] != 0x0C
			        || sent[before][0x56] != 0x12)) {
				fail("a 0x2F record in message 0x04 was not honoured: "
				     "%02x %02x .. %02x", sent[before][0x53],
				     sent[before][0x54], sent[before][0x56]);
			}
		}

		/* Leave the latch at 00 00 for whatever runs next. */
		m03[27] = 0; m03[28] = 0;
		for (k = 0; k < 2; k++) {
			host_body_frame(m03, sizeof(m03)); em_poll();
			host_frame_sync(); em_poll();
		}
	}

	/* MESSAGE 0x04 pl[3], THE FOCUS MODE.  The 0x81 frame is one an a9 II
	 * actually sent (autofocus.md 3.5), checksum and all.  The mode drives
	 * the motor, so a frame whose checksum fails must change nothing. */
	{
		uint8_t m04[22] = {
			0xF0, 0x16, 0x00, 0x01, 0x9B, 0x04,
			0x00, 0x00, 0x19, 0x81, 0x00, 0x00, 0x28,
			0x00, 0x00, 0x00, 0x08, 0x00, 0x00,
			0x80, 0x01, 0x55,
		};
		uint16_t edges = em_mf_edges, s;
		unsigned k;

		host_pad_to = 32;
		for (k = 1; k < EM_MF_FRAMES; k++) {
			host_body_frame(m04, sizeof(m04)); em_poll();
		}
		if (em_focus_mf || em_mf_edges != edges) {
			fail("manual focus after only %u 0x81 frames",
			     EM_MF_FRAMES - 1u);
		}
		host_body_frame(m04, sizeof(m04)); em_poll();
		if (!em_focus_mf || em_mf_edges != edges + 1) {
			fail("%u 0x81 frames (a captured a9 II frame) did not "
			     "read as manual focus: mf=%u edges +%u", EM_MF_FRAMES,
			     em_focus_mf, (unsigned)(em_mf_edges - edges));
		}
		host_body_frame(m04, sizeof(m04)); em_poll();
		if (em_mf_edges != edges + 1) {
			fail("a further 0x81 frame counted as a new entry into MF");
		}

		/* 0x83 with its checksum fixed: back to AF. */
		m04[9] = 0x83;
		s = checksum(m04, sizeof(m04));
		m04[19] = (uint8_t)s; m04[20] = (uint8_t)(s >> 8);
		host_body_frame(m04, sizeof(m04)); em_poll();
		if (em_focus_mf) {
			fail("0x04 pl[3] = 0x83 did not leave manual focus");
		}

		/* An 0x83 inside a run restarts the count. */
		{
			uint8_t af[22];

			memcpy(af, m04, sizeof(af));
			m04[9] = 0x81;
			s = checksum(m04, sizeof(m04));
			m04[19] = (uint8_t)s; m04[20] = (uint8_t)(s >> 8);
			for (k = 1; k < EM_MF_FRAMES; k++) {
				host_body_frame(m04, sizeof(m04)); em_poll();
			}
			host_body_frame(af, sizeof(af)); em_poll();
			host_body_frame(m04, sizeof(m04)); em_poll();
			if (em_focus_mf || em_mf_edges != edges + 1) {
				fail("an 0x83 frame did not restart the 0x81 count");
			}
			host_body_frame(af, sizeof(af)); em_poll();
		}

		/* 0x81 with the 0x83 checksum: corrupted, must be ignored --
		 * neither counted toward MF nor restarting the count. */
		m04[9] = 0x83;
		s = checksum(m04, sizeof(m04));
		m04[19] = (uint8_t)s; m04[20] = (uint8_t)(s >> 8);
		m04[9] = 0x81;
		host_fix_checksum = 0;
		for (k = 0; k < EM_MF_FRAMES; k++) {
			host_body_frame(m04, sizeof(m04)); em_poll();
		}
		host_fix_checksum = 1;
		if (em_focus_mf || em_mf_edges != edges + 1) {
			fail("a 0x04 with a bad checksum changed the focus mode");
		}
		host_pad_to = 0;
	}

	/* --- the framer and the request queue ----------------------------- */
	/* Bytes are a ring, frames are found by F0 + length + checksum + 55, and
	 * every init request is queued.  These are the cases the old "rising edge
	 * clears, falling edge parses, one reply slot" design lost. */
	{
		extern void host_cs_edge(int level);
		extern void host_preload_rx(const uint8_t *buf, uint16_t len);
		extern volatile uint16_t em_req_dropped;
		uint8_t  a[10], b[10], c[10];
		int      before;
		uint32_t rx0;
		unsigned k;

		#define FIXSUM(fr, ln) do { uint16_t s_ = 0, i_;                 \
			for (i_ = 1; i_ <= (ln) - 4u; i_++) s_ += (fr)[i_];       \
			(fr)[(ln) - 3] = (uint8_t)s_; (fr)[(ln) - 2] = (uint8_t)(s_ >> 8); \
		} while (0)

		make_request(a, 0x02, 0x81, 0x0B, 0, 0); FIXSUM(a, 10);
		make_request(b, 0x02, 0x82, 0x09, 0, 0); FIXSUM(b, 10);
		make_request(c, 0x02, 0x83, 0x0D, 0, 0); FIXSUM(c, 10);

		/* 1. Two requests before em_poll runs: both answered, in order. */
		before = sent_n;
		host_body_frame(a, 10);
		host_body_frame(b, 10);
		em_poll();
		if (sent_n != before + 2 || sent[before][5] != 0x0B
		    || sent[before + 1][5] != 0x09) {
			fail("queue: two requests drew %d replies (%#04x, %#04x), "
			     "expected 0x0B then 0x09", sent_n - before,
			     sent_n > before ? sent[before][5] : 0,
			     sent_n > before + 1 ? sent[before + 1][5] : 0);
		}

		/* 2. A LATE rising edge: the bytes are already in when it is
		 * handled.  It used to clear them. */
		before = sent_n;
		host_preload_rx(a, 10);
		host_cs_edge(1);
		host_cs_edge(0);
		em_poll();
		if (sent_n != before + 1 || sent[before][5] != 0x0B) {
			fail("framer: a frame whose rising edge was handled late "
			     "was lost");
		}

		/* 3. MERGED edges: frame b whole and the first half of c, then a
		 * single edge interrupt that finds the line HIGH (c's window).
		 * Nothing is read while the body may be sending; c's own fall
		 * then parses both, in order. */
		before = sent_n;
		rx0 = em_frames_rx;
		host_preload_rx(b, 10);
		host_preload_rx(c, 5);
		host_cs_edge(1);
		if (em_frames_rx != rx0) {
			fail("framer: %u frame(s) parsed with the chip select high",
			     (unsigned)(em_frames_rx - rx0));
		}
		host_preload_rx(c + 5, 5);
		host_cs_edge(0);
		em_poll();
		if (sent_n != before + 2 || sent[before][5] != 0x09
		    || sent[before + 1][5] != 0x0D) {
			fail("framer: merged edges answered %d, expected 0x09 "
			     "then 0x0D", sent_n - before);
		}

		/* 4. A bad checksum is not a frame, and draws no reply. */
		before = sent_n;
		rx0 = em_frames_rx;
		host_fix_checksum = 0;
		a[7] ^= 0x01;
		host_body_frame(a, 10);
		a[7] ^= 0x01;
		host_fix_checksum = 1;
		em_poll();
		if (sent_n != before || em_frames_rx != rx0) {
			fail("framer: a frame with a bad checksum was accepted");
		}

		/* 5. An F0 in the padding, with a plausible length, does not
		 * swallow the frame behind it. */
		{
			static const uint8_t junk[] = { 0x00, 0xF0, 0x20, 0x00, 0x13 };

			before = sent_n;
			host_preload_rx(junk, sizeof(junk));
			host_body_frame(b, 10);
			em_poll();
			if (sent_n != before + 1 || sent[before][5] != 0x09) {
				fail("framer: padding with an F0 hid the next frame");
			}
		}

		/* 6. A full queue drops and counts, and loses nothing it kept. */
		{
			uint16_t dropped = em_req_dropped;

			before = sent_n;
			for (k = 0; k < 9; k++) {
				host_body_frame(a, 10);
			}
			em_poll();
			if (sent_n != before + 7 || em_req_dropped != dropped + 2) {
				fail("queue: 9 requests, %d answered and %u dropped, "
				     "expected 7 and 2", sent_n - before,
				     em_req_dropped - dropped);
			}
		}
		#undef FIXSUM
	}

	/* --- the standby wait: 0x16, release, wake, short init ----------- */
	/* What the firmware's power-down handler does after the 0x16 reply.
	 * The body (A7 IV, 0x3b3aec and outer state 2) wakes a lens with the
	 * attach pin handshake and then sends only 0B 09 0D 10 0A, at the speed
	 * already negotiated. */
	{
		int      before, resumes = host_uart_resumes, bauds = host_baud_changes;
		uint16_t sleeps = em_sleep_n, wakes = em_wake_n;
		static const uint8_t short_init[] = { 0x0B, 0x09, 0x0D, 0x10 };
		unsigned k;

		len = make_request(req, 0x02, 0x70, 0x0A, 0xFF, 0x7F);
		host_body_frame(req, len);
		em_poll();
		if (!em_handshake_done) {
			fail("standby: the session to start from is not up");
		}

		len = make_request(req, 0x02, 0x71, EM_ID_SHUTDOWN, 0x03, 0x00);
		host_body_frame(req, len);
		em_poll();
		if (em_m16_pl0 != 0x03) {
			fail("standby: 0x16 pl[0] recorded as %#04x, sent 03",
			     em_m16_pl0);
		}

		sb_rx_low_at  = host_millis + 3;
		sb_glitch_at  = host_millis + 100;
		sb_glitch_end = sb_glitch_at + EM_0C_WAIT_US + 10;
		sb_cs_up_at   = sb_glitch_end + 400;
		sb_cs_down_at = sb_cs_up_at + 2;
		host_reset_cs();
		host_pin_hook = sb_hook;
		host_sleeps   = 0;
		em_sleep_until_wake();
		host_pin_hook = 0;

		/* Twice: once to the glitch, once to the wake.  Never unpaused. */
		if (host_sleeps != 2) {
			fail("standby: slept %d time(s), expected 2 (negative = "
			     "slept with the body's lines live)", host_sleeps);
		}

		if (em_sleep_n != sleeps + 1 || em_wake_n != wakes + 1) {
			fail("standby: %u wait(s), %u wake(s), expected one each",
			     em_sleep_n - sleeps, em_wake_n - wakes);
		}
		if (host_millis < sb_cs_down_at) {
			fail("standby: returned at %u ms, before the wake at %u -- "
			     "the glitch was taken for a wake",
			     (unsigned)host_millis, (unsigned)sb_cs_up_at);
		}
		if (host_uart_resumes != resumes + 2) {
			fail("standby: the bus was brought back %d time(s), expected "
			     "2 (the glitch, then the wake)",
			     host_uart_resumes - resumes);
		}
		if (host_baud_changes != bauds) {
			fail("standby: the wake changed the bus speed");
		}
		if (!((host_port.Group[0].OUTSET.reg >> EM_PIN_LENS_CS) & 1)
		    || !host_cs_released()) {
			fail("standby: our chip select did not go up and down for "
			     "the wake handshake");
		}
		if (em_shutdown_acked || em_handshake_done || host_eic_paused) {
			fail("standby: woke with acked=%u handshake=%u eic paused=%d",
			     em_shutdown_acked, em_handshake_done, host_eic_paused);
		}

		/* Nothing goes out until the short init has ended in 0x0A. */
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_n != before) {
			fail("standby: %d status frame(s) before the wake's 0x0A",
			     sent_n - before);
		}

		for (k = 0; k < sizeof(short_init); k++) {
			before = sent_n;
			len = make_request(req, 0x02, (uint8_t)(0x72 + k),
			                   short_init[k], 0, 0);
			host_body_frame(req, len);
			em_poll();
			if (sent_n != before + 1 || sent[before][5] != short_init[k]) {
				fail("standby: wake request %#04x was not answered",
				     short_init[k]);
			}
		}
		len = make_request(req, 0x02, 0x76, 0x0A, 0xFF, 0x7F);
		host_body_frame(req, len);
		em_poll();
		if (!em_handshake_done) {
			fail("standby: the wake's 0x0A did not reopen the session");
		}
		if (host_tally_code != DIAG_MARK_WAKE || host_tally_data != 0x0B) {
			fail("standby: tally %#04x/%#04x, expected WAKE with first "
			     "id 0x0B", host_tally_code, host_tally_data);
		}
		before = sent_n;
		host_frame_sync();
		em_poll();
		if (sent_n != before + 2) {
			fail("standby: the status loop did not resume after the wake");
		}
	}

	/* --- message 0x10 held for the boot reset (em_hold_ready) -------- */
	/* While held nothing is answered -- no "not ready" -- and exactly one
	 * "ready" goes out on release, however many were asked. */
	{
		int before;

		em_hold_ready();
		em_reset_wanted = 0;
		before = sent_n;
		len = make_request(req, 0x02, 0x80, EM_ID_READY, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before || !em_reset_wanted) {
			fail("0x10 hold: answered while held (%d), or the reset "
			     "was not asked for", sent_n - before);
		}
		len = make_request(req, 0x02, 0x81, EM_ID_READY, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before) {
			fail("0x10 hold: a repeated 0x10 was answered while held");
		}
		em_set_ready();
		em_poll();
		if (sent_n != before + 1 || sent[before][6] != 0x00) {
			fail("0x10 hold: \"ready\" not sent on release");
		} else {
			check_frame(before, EM_ID_READY, "0x10 ready");
		}
		em_poll();
		if (sent_n != before + 1) {
			fail("0x10 hold: \"ready\" sent twice");
		}
		len = make_request(req, 0x02, 0x82, EM_ID_READY, 0, 0);
		host_body_frame(req, len);
		em_poll();
		if (sent_n != before + 2 || sent[before + 1][6] != 0x00) {
			fail("0x10 hold: not answered \"ready\" once released");
		}
	}

	/* ---- cfg two-value records and the CALR results journal ----
	 *
	 * The exit-pupil calibration keeps its in-flight sweep in a
	 * five-word 'CAL2' record and its per-focal winners in an
	 * append-only 'CALR' journal row.  The logic lives in cfg.c, so
	 * what is tested here is the record logic, not the shim. */
	{
		uint32_t a = 0, b = 0;
		uint16_t v = 0xbeef;

		host_cfg_reset();

		cfg_write2(CFG_FOURCC('C', 'A', 'L', '2'), 0x12345678u, 0x9abcdef0u);
		if (!cfg_read2(CFG_FOURCC('C', 'A', 'L', '2'), &a, &b)
		    || a != 0x12345678u || b != 0x9abcdef0u) {
			fail("cfg_read2: got set=%d %08x %08x",
			     cfg_read2(CFG_FOURCC('C', 'A', 'L', '2'), &a, &b),
			     a, b);
		}

		/* A write cut off between the two pairs must read as
		 * "not set": the second pair's copies disagree. */
		host_cfg_slot_mem(4)[4] ^= 0x1u;
		if (cfg_read2(CFG_FOURCC('C', 'A', 'L', '2'), &a, &b)) {
			fail("cfg_read2: a torn second pair read as set");
		}

		host_cfg_reset();
		cfg_cal_put(50, 650);
		cfg_cal_put(35, 900);
		cfg_cal_put(50, 700);
		if (!cfg_cal_get(50, &v) || v != 700) {
			fail("cfg_cal_get(50): got %d / %u", cfg_cal_get(50, &v), v);
		}
		if (!cfg_cal_get(35, &v) || v != 900) {
			fail("cfg_cal_get(35): got %d / %u", cfg_cal_get(35, &v), v);
		}
		if (cfg_cal_get(28, &v)) {
			fail("cfg_cal_get(28): a focal never calibrated read as set");
		}

		/* A torn journal entry (value word still blank) is skipped:
		 * the focal went down, the value never did -- and the
		 * previous entry for the focal stands. */
		cfg_cal_put(50, 750);
		host_cfg_slot_mem(5)[7] = 0xFFFFFFFFu;
		if (!cfg_cal_get(50, &v) || v != 700) {
			fail("cfg_cal_get(50): the torn entry did not fall "
			     "back to the previous one (set=%d, %u)",
			     cfg_cal_get(50, &v), v);
		}
		if (!cfg_cal_get(35, &v) || v != 900) {
			fail("cfg_cal_get(35): the torn entry damaged another");
		}

		/* A FULL row must compact, not fail: latest entry per key
		 * survives, the host's reset tombstone stays at the front,
		 * and the new key lands.  32 distinct keys fill the row. */
		host_cfg_reset();
		unsigned ci;
		for (ci = 0; ci < 31; ci++) {
			cfg_cal_put((uint16_t)(100 + ci), (uint16_t)ci);
		}
		host_cfg_slot_mem(5)[0] = 0u;   /* tombstone the first key */
		if (!cfg_cal_put(35, 650)) {
			fail("cfg_cal_put on a full row failed -- no compaction");
		}
		if (!cfg_cal_get(35, &v) || v != 650) {
			fail("compaction: the new key did not land (got %d/%u)",
			     cfg_cal_get(35, &v), v);
		}
		if (!cfg_cal_get(130, &v) || v != 30) {
			fail("compaction: an unrelated key was lost");
		}
		if (host_cfg_slot_mem(5)[0] != 0u) {
			fail("compaction: the host reset tombstone was dropped");
		}
		if (cfg_cal_get(100, &v)) {
			fail("compaction: the tombstoned key came back");
		}
	}

	/* ---- the host's NAM2 name table (cfg_name_get) ----
	 *
	 * Written by the ea9up tool, read here to answer message 0x3F.
	 * Row 6+: [NAM2, up to 3 x (focal word, 64 name bytes)]. */
	{
		uint32_t *r6 = host_cfg_slot_mem(6);
		uint32_t *r7 = host_cfg_slot_mem(7);
		char name[64];
		unsigned i;

		host_cfg_reset();

		/* "Sigma 45" in slot 6's first entry, focal 45 mm: name
		 * bytes packed four per word, little-endian, then 0xFF. */
		r6[0] = CFG_TYPE_NAME;
		r6[1] = 45u;
		for (i = 0; i < 16u; i++) {
			unsigned byte = i < 8u ? (uint8_t)"Sigma 45" [i] : 0xFFu;
			r6[2 + i / 4u] = (r6[2 + i / 4u] & ~(0xFFu << (8u * (i % 4u))))
			                 | (byte << (8u * (i % 4u)));
		}
		/* an empty-name entry: focal down, name never -- reads absent */
		r6[1 + 17u] = 35u;
		/* "Voigt 35" in slot 7's first entry, focal 35 mm. */
		r7[0] = CFG_TYPE_NAME;
		r7[1] = 35u;
		for (i = 0; i < 16u; i++) {
			unsigned byte = i < 8u ? (uint8_t)"Voigt 35" [i] : 0xFFu;
			r7[2 + i / 4u] = (r7[2 + i / 4u] & ~(0xFFu << (8u * (i % 4u))))
			                 | (byte << (8u * (i % 4u)));
		}

		if (!cfg_name_get(45, name) || strcmp(name, "Sigma 45") != 0) {
			fail("cfg_name_get(45): got %d / '%s'",
			     cfg_name_get(45, name), name);
		}
		if (!cfg_name_get(35, name) || strcmp(name, "Voigt 35") != 0) {
			fail("cfg_name_get(35): got %d / '%s'",
			     cfg_name_get(35, name), name);
		}
		if (cfg_name_get(28, name)) {
			fail("cfg_name_get(28): a focal with no name read as set");
		}
		if (cfg_name_get(24, name)) {
			fail("cfg_name_get(24): the empty-name entry read as set");
		}

		/* the firmware's own cfg_write must not touch the name rows */
		cfg_write(CFG_TYPE_HW, 2u);
		r6 = host_cfg_slot_mem(6);
		if (r6[0] != CFG_TYPE_NAME) {
			fail("cfg_write: erased the host's name row");
		}
	}

	/* ---- the host's DFS2 scale table (cfg_scale_get) ----
	 *
	 * Row 15: [DFS2, {focal u32, scale u32} ...]; a scale of 0, a torn
	 * entry, or a blank row all read as not recorded. */
	{
		uint32_t *r = host_cfg_slot_mem(15);
		uint16_t v;

		host_cfg_reset();
		if (cfg_scale_get(35, &v)) {
			fail("cfg_scale_get(35): a blank row read as set");
		}

		r[0] = CFG_TYPE_SCALE;
		r[1] = 35u; r[2] = 21u;              /* 35 mm -> 21 */
		r[3] = 50u; r[4] = 0xFFFFFFFFu;      /* torn: scale never */
		r[5] = 85u; r[6] = 0u;               /* explicit 0 = not recorded */

		if (!cfg_scale_get(35, &v) || v != 21) {
			fail("cfg_scale_get(35): got %d / %u",
			     cfg_scale_get(35, &v), v);
		}
		if (cfg_scale_get(50, &v)) {
			fail("cfg_scale_get(50): the torn entry read as set");
		}
		if (cfg_scale_get(85, &v)) {
			fail("cfg_scale_get(85): the explicit 0 read as set");
		}
		if (cfg_scale_get(28, &v)) {
			fail("cfg_scale_get(28): an absent focal read as set");
		}

		/* the firmware's own cfg_write must not touch the scale row */
		cfg_write(CFG_TYPE_HW, 2u);
		if (host_cfg_slot_mem(15)[0] != CFG_TYPE_SCALE) {
			fail("cfg_write: erased the host's scale row");
		}
	}

	/* ---- the host's NAM2 name table (cfg_name_get) ----
	 *
	 * Written by the ea9up tool, read here to answer message 0x3F.
	 * Row 6+: [NAM2, up to 3 x (focal word, 64 name bytes)]. */
	{
		uint32_t *r6 = host_cfg_slot_mem(6);
		uint32_t *r7 = host_cfg_slot_mem(7);
		char name[64];
		unsigned i;

		host_cfg_reset();

		/* "Sigma 45" in slot 6's first entry, focal 45 mm: name
		 * bytes packed four per word, little-endian, then 0xFF. */
		r6[0] = CFG_TYPE_NAME;
		r6[1] = 45u;
		for (i = 0; i < 16u; i++) {
			unsigned byte = i < 8u ? (uint8_t)"Sigma 45" [i] : 0xFFu;
			r6[2 + i / 4u] = (r6[2 + i / 4u] & ~(0xFFu << (8u * (i % 4u))))
			                 | (byte << (8u * (i % 4u)));
		}
		/* an empty-name entry: focal down, name never -- reads absent */
		r6[1 + 17u] = 35u;
		/* "Voigt 35" in slot 7's first entry, focal 35 mm. */
		r7[0] = CFG_TYPE_NAME;
		r7[1] = 35u;
		for (i = 0; i < 16u; i++) {
			unsigned byte = i < 8u ? (uint8_t)"Voigt 35" [i] : 0xFFu;
			r7[2 + i / 4u] = (r7[2 + i / 4u] & ~(0xFFu << (8u * (i % 4u))))
			                 | (byte << (8u * (i % 4u)));
		}

		if (!cfg_name_get(45, name) || strcmp(name, "Sigma 45") != 0) {
			fail("cfg_name_get(45): got %d / '%s'",
			     cfg_name_get(45, name), name);
		}
		if (!cfg_name_get(35, name) || strcmp(name, "Voigt 35") != 0) {
			fail("cfg_name_get(35): got %d / '%s'",
			     cfg_name_get(35, name), name);
		}
		if (cfg_name_get(28, name)) {
			fail("cfg_name_get(28): a focal with no name read as set");
		}
		if (cfg_name_get(24, name)) {
			fail("cfg_name_get(24): the empty-name entry read as set");
		}

		/* the firmware's own cfg_write must not touch the name rows */
		cfg_write(CFG_TYPE_HW, 2u);
		r6 = host_cfg_slot_mem(6);
		if (r6[0] != CFG_TYPE_NAME) {
			fail("cfg_write: erased the host's name row");
		}
	}

	/* ---- the host's DFS2 scale table (cfg_scale_get) ----
	 *
	 * Row 15: [DFS2, {focal u32, scale u32} ...]; a scale of 0, a torn
	 * entry, or a blank row all read as not recorded. */
	{
		uint32_t *r = host_cfg_slot_mem(15);
		uint16_t v;

		host_cfg_reset();
		if (cfg_scale_get(35, &v)) {
			fail("cfg_scale_get(35): a blank row read as set");
		}

		r[0] = CFG_TYPE_SCALE;
		r[1] = 35u; r[2] = 21u;              /* 35 mm -> 21 */
		r[3] = 50u; r[4] = 0xFFFFFFFFu;      /* torn: scale never */
		r[5] = 85u; r[6] = 0u;               /* explicit 0 = not recorded */

		if (!cfg_scale_get(35, &v) || v != 21) {
			fail("cfg_scale_get(35): got %d / %u",
			     cfg_scale_get(35, &v), v);
		}
		if (cfg_scale_get(50, &v)) {
			fail("cfg_scale_get(50): the torn entry read as set");
		}
		if (cfg_scale_get(85, &v)) {
			fail("cfg_scale_get(85): the explicit 0 read as set");
		}
		if (cfg_scale_get(28, &v)) {
			fail("cfg_scale_get(28): an absent focal read as set");
		}

		/* the firmware's own cfg_write must not touch the scale row */
		cfg_write(CFG_TYPE_HW, 2u);
		if (host_cfg_slot_mem(15)[0] != CFG_TYPE_SCALE) {
			fail("cfg_write: erased the host's scale row");
		}
	}

	/* ---- the one-boot NAM2/DFS2 key migration (cfg_migrate_focal_keys)
	 *
	 * Rows the v0.2 host wrote keyed by focal must read through the new
	 * dial-code keys after one migration pass; AV keys and orphans pass
	 * through, and a second pass changes nothing. */
	{
		uint32_t *r6 = host_cfg_slot_mem(6);
		uint32_t *r15 = host_cfg_slot_mem(15);
		char name[64];
		uint16_t v;
		uint16_t av45 = 0, av35 = 0;
		unsigned i;

		host_cfg_reset();

		for (i = 0; i < LENS_TABLE_N; i++) {
			if (lens_table[i].focal_mm == 45u) {
				av45 = lens_table[i].select_av;
			}
			if (lens_table[i].focal_mm == 35u) {
				av35 = lens_table[i].select_av;
			}
		}
		if (av45 == 0u || av35 == 0u) {
			fail("migration setup: no 35/45 mm preset in lens_table");
		}

		r6[0] = CFG_TYPE_NAME;
		r6[1] = 45u;                     /* old focal key */
		for (i = 0; i < 16u; i++) {
			unsigned byte = i < 6u ? (uint8_t)"Old 45" [i] : 0xFFu;
			r6[2 + i / 4u] = (r6[2 + i / 4u] & ~(0xFFu << (8u * (i % 4u))))
			                 | (byte << (8u * (i % 4u)));
		}
		r15[0] = CFG_TYPE_SCALE;
		r15[1] = 35u; r15[2] = 21u;      /* old focal key */
		r15[3] = av45; r15[4] = 7u;      /* already an AV key */

		cfg_migrate_focal_keys();

		if (!cfg_name_get(av45, name) || strcmp(name, "Old 45") != 0) {
			fail("migration: name did not follow the focal -> dial code");
		}
		if (cfg_name_get(45, name)) {
			fail("migration: the old focal key still reads");
		}
		if (!cfg_scale_get(av35, &v) || v != 21u) {
			fail("migration: scale did not follow the focal -> dial code");
		}
		if (!cfg_scale_get(av45, &v) || v != 7u) {
			fail("migration: an AV-keyed scale was disturbed");
		}

		cfg_migrate_focal_keys();        /* idempotent */
		if (!cfg_name_get(av45, name) || strcmp(name, "Old 45") != 0
		    || !cfg_scale_get(av35, &v) || v != 21u) {
			fail("migration: the second pass changed something");
		}

		/* an orphan focal no preset declares stays put and reads unset */
		r6 = host_cfg_slot_mem(6);
		r6[1 + 17u] = 999u;
		cfg_migrate_focal_keys();
		if (host_cfg_slot_mem(6)[1 + 17u] != 999u) {
			fail("migration: an orphan key was rewritten");
		}
		if (cfg_name_get(999, name)) {
			fail("migration: an orphan key read as set");
		}
	}

	/* ---- lens_cal: entry, candidate schedule, window scoring ----
	 *
	 * A "boot" here is host_cfg_reset() (blank flash) followed by
	 * lens_cal_boot(); across the boots of one sweep the shim's RAM
	 * keeps the 'CAL2' row, as flash would. */

	/* (h) entry with a pending hw toggle: one gesture must not do
	 * both. */
	{
		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);            /* the 50 mm */
		lens_hw_toggle = 1;
		if (!lens_cal_entry(EM_CAL_AV)) {
			fail("lens_cal_entry: the f/32 gesture did not enter");
		}
		if (lens_hw_toggle != 0) {
			fail("lens_cal_entry: the hw toggle survived the entry");
		}
		/* a second gesture RESTARTS the sweep from candidate 0
		 * (07c1288: the old refusal wedged recalibration). */
		if (!lens_cal_entry(EM_CAL_AV)) {
			fail("lens_cal_entry: a second gesture was refused");
		}
	}

	/* (c) flip detection: 1000 -> 1100 (up), 1092 (inside the 8-count
	 * deadband, ignored), the 0x7FFF no-target sentinel (ignored),
	 * 1020 (down: one flip), then up again. */
	{
		static const uint16_t T[] = { 1000, 1100, 1092, 0x7FFF, 1020,
		                              1060, 1100, 1140, 1180 };
		unsigned i;
		uint32_t s1, s2;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		if (!lens_cal_entry(EM_CAL_AV)) {
			fail("lens_cal flips: entry failed");
		}
		for (i = 0; i < sizeof T / sizeof T[0]; i++) {
			lens_cal_note_move(T[i]);
			lens_cal_tick(1000u + 20u * i);
		}
		lens_cal_tick(11001);
		lens_cal_flush();
		if (!cfg_read2(CFG_TYPE_CAL, &s1, &s2) || s2 != 50u) {
			/* 8 accepted moves; directions up, down, up: 2
			 * flips -> (2*2)*100/8 = 50. */
			fail("lens_cal flips: score is %u, expected 50 "
			     "(state %08x)", (unsigned)s2, (unsigned)s1);
		}
	}

	/* (a) the scoring vector: {moves 10, aborts 2, retargets 1,
	 * flips 4, stops 1} -> faults 17 (retargets are rhythm, not
	 * candidate quality, and do not score), 17*100/10 = 170. */
	{
		static const uint16_t T[] = { 4000, 4100, 4020, 4120, 4020,
		                              4120, 4220, 4320, 4420, 4520 };
		unsigned i;
		uint32_t s1 = 0, s2 = 0;
		uint16_t served;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		served = lens_cal_effective_type0(0x14AAu);
		for (i = 0; i < sizeof T / sizeof T[0]; i++) {
			lens_cal_note_move(T[i]);
			if (i == 2 || i == 4) {
				lens_cal_note_abort();
			}
			if (i == 5) {
				lens_cal_note_retarget();
				lens_cal_note_stop();
			}
			lens_cal_tick(1000u + 20u * i);
		}
		lens_cal_tick(11001);
		lens_cal_flush();
		cfg_read2(CFG_TYPE_CAL, &s1, &s2);
		if (lens_cal_window_open()) {
			fail("lens_cal score: the window did not close at 10 s");
		}
		if (!(s2 == 170u && served == 650u)) {
			fail("lens_cal score: state %08x score %u served %u, "
			     "expected 650 served and 170 recorded",
			     (unsigned)s1, (unsigned)s2, served);
		}
	}

	/* (d) three INVALID windows advance past the candidate. */
	{
		unsigned i;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		for (i = 0; i < 3; i++) {
			if (lens_cal_effective_type0(0x14AAu) != 650u) {
				fail("lens_cal INVALID: window %u serves %u, "
				     "expected 650", i,
				     lens_cal_effective_type0(0x14AAu));
			}
			/* 2 moves: under the 3-move floor, so INVALID. */
			lens_cal_note_move(4000);
			lens_cal_note_move(4100);
			lens_cal_tick(1000);
			lens_cal_tick(11001);
			lens_cal_flush();
			if (!lens_cal_restart) {
				fail("lens_cal INVALID: window %u closed "
				     "without a restart -- the user's 10 s "
				     "blackout cadence broke", i);
			}
			lens_cal_boot();        /* next boot */
		}
		lens_cal_boot();
		/* the schedule may only advance on evidence: an INVALID
		 * candidate waits forever (one blackout per 10 s window),
		 * it is never skipped unscored */
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("lens_cal INVALID: after 3 empty windows the "
			     "candidate moved to %u -- unscored advance is "
			     "gone, it must wait on 650",
			     lens_cal_effective_type0(0x14AAu));
		}
	}

	/* (g) entry over a slot with an old winner keeps the winner (a
	 * fresh restart shadows it in flight; an under-qualified finish
	 * must leave it serving), and the fresh row survives its boot --
	 * where a STALE row with a winner still retires. */
	{
		uint16_t v;
		uint32_t v1, v2;

		host_cfg_reset();
		lens_cal_boot();
		if (!cfg_cal_put(0x14AAu, 900u)) {
			fail("stale winner: the seed put failed");
		}
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		lens_cal_flush();
		if (!cfg_cal_get(0x14AAu, &v) || v != 900u) {
			fail("stale winner: the entry deleted the old winner");
		}
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("stale winner: the restarted sweep does not "
			     "serve candidate 650");
		}
		lens_cal_boot();        /* power cut after the entry */
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("stale winner: the fresh sweep did not survive "
			     "its own boot");
		}

		/* the same row without the fresh bit is a forgotten sweep:
		 * the boot retires it and the old winner resumes serving */
		host_cfg_reset();
		cfg_cal_put(0x14AAu, 900u);
		v1 = 50u | (2u << 9) | (650u << 20);   /* stale: fresh=0 */
		v2 = 40u;
		cfg_write2(CFG_TYPE_CAL, v1, v2);
		lens_cal_boot();
		if (lens_cal_effective_type0(0x14AAu) != 900u) {
			fail("stale winner: a forgotten sweep with a winner "
			     "was not retired (serves %u, expected the "
			     "journal's 900)",
			     lens_cal_effective_type0(0x14AAu));
		}
		if (cfg_read2(CFG_TYPE_CAL, &(uint32_t){0}, &(uint32_t){0})) {
			fail("stale winner: the retired row survived");
		}
	}

	/* (g2) a drive-by sweep -- the user stopped shooting through the
	 * sweep -- now STALLS on its candidate forever (an INVALID
	 * window never advances), so the noisy best can never reach the
	 * journal: the old winner stays serving. */
	{
		unsigned w;
		uint16_t v;

		host_cfg_reset();
		lens_cal_boot();
		if (!cfg_cal_put(0x14AAu, 1200u)) {
			fail("drive-by: the seed put failed");
		}
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		lens_cal_flush();
		for (w = 0; w < 5; w++) {
			lens_cal_note_move(4000);       /* 1 move: INVALID */
			lens_cal_tick(1000);
			lens_cal_tick(11001);
			lens_cal_flush();
			lens_cal_boot();                /* the restart's power off */
		}
		/* still parked on candidate 0, old winner intact */
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("drive-by: the stalled sweep drifted to %u, "
			     "expected candidate 650",
			     lens_cal_effective_type0(0x14AAu));
		}
		if (!cfg_cal_get(0x14AAu, &v) || v != 1200u) {
			fail("drive-by: the old winner did not survive "
			     "(got %d/%u, expected 1200)",
			     cfg_cal_get(0x14AAu, &v), v);
		}
		if (!cfg_read2(CFG_TYPE_CAL, &(uint32_t){0}, &(uint32_t){0})) {
			fail("drive-by: the stalled sweep's row vanished");
		}
	}

	/* (h) the f/32 gesture landing in the same frame as the final
	 * window's finish: the armed fin must die with the entry, or the
	 * flush behind the restarted sweep journals the old best and
	 * cfg_clears the new sweep's row (review finding). */
	{
		unsigned boot, i;
		uint32_t a;
		uint16_t cand;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		for (boot = 0; boot < 9; boot++) {
			/* a clean window: 8 moves, no faults -> score 0 */
			for (i = 0; i < 8; i++) {
				lens_cal_note_move(4000u + 40u * i);
				lens_cal_tick(1000u + 20u * i);
			}
			lens_cal_tick(11001);
		}
		/* the sweep just finished -- but before any flush, the
		 * gesture restarts it */
		lens_cfg_request(0x14AA);
		if (!lens_cal_entry(EM_CAL_AV)) {
			fail("same-frame finish: the entry was refused");
		}
		lens_cal_flush();
		if (!cfg_read2(CFG_TYPE_CAL, &a, &(uint32_t){0})) {
			fail("same-frame finish: the restarted sweep's row "
			     "was erased by the old finish");
		}
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("same-frame finish: the restarted sweep does "
			     "not serve candidate 650");
		}
		if (cfg_cal_get(0x14AAu, &cand)) {
			fail("same-frame finish: the old best was journaled "
			     "as a winner (%u)", cand);
		}
	}

	/* (h2) a power cut mid-refinement resumes on exactly the candidate
	 * the session would have served: the +-50 pair is computed at
	 * serve time from the persisted best, never from a stale freeze. */
	{
		unsigned w, i;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		for (w = 0; w < 7; w++) {
			/* every stage-1 window faults once -> 133 each;
			 * ties keep the earlier candidate, so 650 wins */
			for (i = 0; i < 3; i++) {
				lens_cal_note_move(4000u + 40u * i);
				lens_cal_tick(1000u + 20u * i);
			}
			lens_cal_note_abort();
			lens_cal_tick(11001);
			lens_cal_flush();
			lens_cal_boot();
		}
		if (lens_cal_effective_type0(0x14AAu) != 600u) {
			fail("refine resume: the first refinement serves %u, "
			     "expected 600",
			     lens_cal_effective_type0(0x14AAu));
		}
		/* the refinement window is clean -> 600 beats 650@133 */
		for (i = 0; i < 3; i++) {
			lens_cal_note_move(4000u + 40u * i);
			lens_cal_tick(1000u + 20u * i);
		}
		lens_cal_tick(11001);
		lens_cal_flush();
		lens_cal_boot();                /* power cut before window 8 */
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("refine resume: the second refinement serves %u, "
			     "expected 600+50=650",
			     lens_cal_effective_type0(0x14AAu));
		}
	}

	/* (b)+(e) the nine-boot schedule, ties broken by schedule order. */
	{
		unsigned boot, i;
		uint16_t seen[9], cand;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		if (!lens_cal_entry(EM_CAL_AV)) {
			fail("lens_cal schedule: entry failed");
		}
		for (boot = 0; boot < 9; boot++) {
			seen[boot] = lens_cal_effective_type0(0x14AAu);
			/* a clean window: 8 moves, no faults -> score 0. */
			for (i = 0; i < 8; i++) {
				lens_cal_note_move(4000u + 40u * i);
				lens_cal_tick(1000u + 20u * i);
			}
			lens_cal_tick(11001);
			lens_cal_flush();
		}
		/* stage 1: 650 500 900 1200 1600; stage 2 around the
		 * schedule-order winner 650: 600, 700 (best+-50, serve-time
		 * computed; all windows tie at 0 so the best never moves). */
		if (memcmp(seen, (const uint16_t[]){ 650, 500, 900, 1200, 1600,
		                                    300, 2200, 600, 700 },
			   sizeof seen) != 0) {
			fail("lens_cal schedule: served %u %u %u %u %u %u %u "
			     "%u %u", seen[0], seen[1], seen[2], seen[3],
			     seen[4], seen[5], seen[6], seen[7], seen[8]);
		}
		cand = 0;
		if (!cfg_cal_get(0x14AAu, &cand) || cand != 650u) {
			fail("lens_cal schedule: the winner is %d / %u, "
			     "expected 650 (all tied -> schedule order)",
			     cfg_cal_get(0x14AAu, &cand), cand);
		}
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("lens_cal schedule: a calibrated boot does not "
			     "serve the winner");
		}
		if (cfg_read2(CFG_TYPE_CAL, &(uint32_t){0}, &(uint32_t){0})) {
			fail("lens_cal schedule: the in-flight row survived "
			     "completion");
		}
	}

	/* (f) is asserted inside (b): cfg_cal_get after completion. */

	/* (g) the idle timeout: > 20 boots with no scored window resolve
	 * the sweep, leaving nothing behind. */
	{
		unsigned boot;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		lens_cal_flush();
		for (boot = 0; boot < 21; boot++) {
			lens_cal_boot();
		}
		if (cfg_read2(CFG_TYPE_CAL, &(uint32_t){0}, &(uint32_t){0})) {
			fail("lens_cal idle: the sweep survived 21 idle boots");
		}
		if (lens_cal_effective_type0(0x14AAu) != 0u) {
			fail("lens_cal idle: an unscored sweep left a value");
		}
	}

	/* ---- optical_patch: the served RAM image ----
	 *
	 * Type 0 row offsets inside the 296-byte file, derived from the
	 * generator's layout (ED data at 16+10, header 8, six 34-byte
	 * blocks, values at block+10): block 0 is the type 0 pair, block 3
	 * the end-marker's.  The test recomputes the check word the way
	 * tools/gen_optical.py does. */
	{
		unsigned i;
		uint32_t cw = 0;

		host_cfg_reset();
		lens_cal_boot();

		/* (c) no calibration anywhere: the served file is the
		 * table's, byte for byte, and slot B keeps p = 1.0. */
		lens_cfg_request(0x14AA);
		optical_patch_build(11);
		if (memcmp(optical_patch_file(), lens_table[11].optical,
		           296u) != 0) {
			fail("optical_patch: an uncalibrated lens's file "
			     "changed");
		}
		if (em_msg_05[EM05_SLOT_B] != 0x24
		    || em_msg_28[EM28_SLOT_B] != 0x24
		    || em_msg_35[EM35_SLOT_B] != 0x24) {
			fail("optical_patch: slot B moved without a value "
			     "(%02x %02x %02x)", em_msg_05[EM05_SLOT_B],
			     em_msg_28[EM28_SLOT_B], em_msg_35[EM35_SLOT_B]);
		}

		/* (a) a journaled winner patches every type 0 row and the
		 * check word. */
		cfg_cal_put(0x14AAu, 650);
		optical_patch_build(11);
		{
			static const unsigned T0[4] = { OPT_T0_NEAR, OPT_T0_INF,
			                                OPT_T0_END_NEAR,
			                                OPT_T0_END_INF };
			/* full rows, and the neighbours the offsets must NOT
			 * touch: an off-by-two wrote inf[0] over with the
			 * near value and corrupted the next block's header
			 * while every word this test looked at still matched. */
			static const unsigned NB[4] = { OPT_T0_NEAR - 2u,
			                                OPT_T0_INF + 12u,
			                                OPT_T0_END_NEAR - 2u,
			                                OPT_T0_END_INF + 12u };
			for (i = 0; i < 4; i++) {
				unsigned w;

				for (w = 0; w < 6; w++) {
					uint16_t want = (i & 1) ? 650u : 717u;
					uint16_t got = (uint16_t)(optical_patch_file()[T0[i] + 2u * w]
					                        | optical_patch_file()[T0[i] + 2u * w + 1u] << 8);

					if (got != want) {
						fail("optical_patch: type 0 "
						     "row %u word %u is %u, "
						     "expected %u", i, w,
						     got, want);
					}
				}
				{
					uint16_t pre0 = (uint16_t)(optical_patch_file()[NB[i]]
					                         | optical_patch_file()[NB[i] + 1] << 8);

					(void)pre0;
				}
			}
			/* row 0 word before (the stale near[0] trap) and the
			 * type 1 block header right after the inf row */
			{
				uint16_t near0 = (uint16_t)(optical_patch_file()[OPT_T0_NEAR - 2]
				                          | optical_patch_file()[OPT_T0_NEAR - 1] << 8);
				uint16_t pre0 = (uint16_t)(optical_patch_file()[OPT_T0_INF + 12]
				                         | optical_patch_file()[OPT_T0_INF + 13] << 8);

				if (near0 != 7u) {
					fail("optical_patch: the word before "
					     "the near row is %u, expected "
					     "the block pre's 7", near0);
				}
				if (pre0 != 1u) {
					fail("optical_patch: the word after "
					     "the inf row is %u, expected "
					     "the type 1 block pre's 1",
					     pre0);
				}
			}
			for (i = 0; i < 292u; i += 4) {
				cw ^= (uint32_t)optical_patch_file()[i]
				    | (uint32_t)optical_patch_file()[i + 1] << 8
				    | (uint32_t)optical_patch_file()[i + 2] << 16
				    | (uint32_t)optical_patch_file()[i + 3] << 24;
			}
			{
				uint32_t stored = (uint32_t)optical_patch_file()[292]
				                | (uint32_t)optical_patch_file()[293] << 8
				                | (uint32_t)optical_patch_file()[294] << 16
				                | (uint32_t)optical_patch_file()[295] << 24;

				if (stored != cw) {
					fail("optical_patch: check word %08x, "
					     "expected %08x", stored, cw);
				}
			}
		}
		/* slot B: p = 650*16/50/256 = 0.8125 -> nibble 3 -> 0x23. */
		if (em_msg_05[EM05_SLOT_B] != 0x23
		    || em_msg_28[EM28_SLOT_B] != 0x23
		    || em_msg_35[EM35_SLOT_B] != 0x23) {
			fail("optical_patch: slot B not made consistent "
			     "(%02x %02x %02x)", em_msg_05[EM05_SLOT_B],
			     em_msg_28[EM28_SLOT_B], em_msg_35[EM35_SLOT_B]);
		}

		/* (b) an in-flight sweep serves the candidate, not the
		 * journaled winner. */
		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);      /* candidate 650 */
		cfg_cal_put(0x14AAu, 700);           /* an older winner */
		optical_patch_build(11);
		{
			unsigned got = optical_patch_file()[OPT_T0_INF]
			             | optical_patch_file()[OPT_T0_INF + 1] << 8;

			if (got != 650u) {
				fail("optical_patch: a sweep in flight served "
				     "%u, expected the candidate 650", got);
			}
		}

		/* (d) the slot B byte at the extremes. */
		if (optical_patch_slot_b(14, 1600) != 0x27
		    || optical_patch_slot_b(280, 400) != 0x21
		    || optical_patch_slot_b(50, 650) != 0x23) {
			fail("optical_patch: slot B byte math wrong (%02x "
			     "%02x %02x)", optical_patch_slot_b(14, 1600),
			     optical_patch_slot_b(280, 400),
			     optical_patch_slot_b(50, 650));
		}
		(void)cw;
	}

	/* (i2d) a boot that resumes the sweep inside the refinement stage
	 * must serve the refinement computed from the journaled best:
	 * the +-50 pair is serve-time, and a boot with a stale row used
	 * to serve candidate 0 -- which the finish then journaled as the
	 * winner.  The finish journals only after MIN_SCORED scored
	 * windows in the session, so the resume runs 6 of them. */
	{
		uint32_t v1, v2;
		uint16_t v = 0xFFFF;
		unsigned i;

		host_cfg_reset();
		/* focal 50, idx 3 (mid stage 1), best 650/51, fresh: the
		 * resume serves 1200 and has 6 scored windows to the
		 * finish -- just over the MIN_SCORED guard. */
		v1 = 50u | (3u << 9) | (1u << 14)
		   | (650u << 20);               /* fresh, best 650 */
		v2 = 51u;
		cfg_write2(CFG_TYPE_CAL, v1, v2);
		lens_cal_boot();
		if (lens_cal_effective_type0(0x14AAu) != 1200u) {
			fail("lens_cal resume: a stage-1 boot serves %u, "
			     "expected stage1[3] 1200",
			     lens_cal_effective_type0(0x14AAu));
		}
		/* 6 scored windows reach the finish: all clean, so the
		 * resume's first window (1200, score 0) beats 650@51 and
		 * the finish journals 1200. */
		for (i = 0; i < 6; i++) {
			lens_cal_note_move(4000);
			lens_cal_note_move(4100);
			lens_cal_note_move(4200);
			lens_cal_tick(1000);
			lens_cal_tick(11001);
			lens_cal_flush();
		}
		if (!cfg_cal_get(0x14AAu, &v) || v != 1200u) {
			fail("lens_cal resume: the journal took %d/%u, "
			     "expected 1200", cfg_cal_get(0x14AAu, &v), v);
		}
	}

	/* (i2c) A7M3-style entry: that body never sends 0x1B -- the dial
	 * arrives through message 0x03's aperture request instead.  f/32
	 * on the 0x03 channel plus a capture end must enter the sweep. */
	{
		uint8_t f[32];
		uint16_t n = 16;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x13AA);       /* the 35 mm, dialed normally */
		memset(f, 0, sizeof f);
		f[0] = 0xF0;
		f[1] = (uint8_t)n;
		f[3] = 0x01;
		f[4] = 0x80;
		f[5] = 0x03;
		f[11] = (uint8_t)EM_CAL_AV;     /* pl[5..6]: the dial at f/32 */
		f[12] = (uint8_t)(EM_CAL_AV >> 8);
		f[n - 1] = 0x55;
		host_body_frame(f, n);
		em_poll();
		request(0x0A, 0x81, 0x00, 0x00);        /* capture end */
		if (lens_cal_effective_type0(0x13AAu) != 650u) {
			fail("wiring: the 0x03-channel f/32 did not enter the "
			     "sweep (served %u)",
			     lens_cal_effective_type0(0x13AAu));
		}
		/* and another dial code on 0x03 clears the armed gesture */
		f[11] = 0xAA;
		f[12] = 0x13;
		host_body_frame(f, n);
		em_poll();
		request(0x0A, 0x82, 0x00, 0x00);
		/* sweep already active: this must NOT restart entry -- check
		 * it did not clear/re-enter by serving the same candidate */
		if (lens_cal_effective_type0(0x13AAu) != 650u) {
			fail("wiring: the second capture disturbed the sweep");
		}
	}

	/* (i1) a sweep that never scored persists nothing: finish() with
	 * only INVALID windows must not journal the entry default. */
	{
		unsigned i;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		lens_cal_entry(EM_CAL_AV);
		lens_cal_flush();
		for (i = 0; i < 27; i++) {          /* 9 candidates x 3 retries */
			lens_cal_note_move(4000);
			lens_cal_note_move(4100);
			lens_cal_tick(1000);
			lens_cal_tick(11001);
			lens_cal_flush();
			lens_cal_boot();
		}
		if (cfg_cal_get(0x14AAu, &(uint16_t){0})) {
			fail("lens_cal finish: an unscored sweep journaled "
			     "the default 650");
		}
		if (lens_cal_effective_type0(0x14AAu) != 0u) {
			fail("lens_cal finish: an unscored sweep left a value");
		}
	}

	/* ---- emount wiring: the 0x04 stream feeds the calibration window,
	 * the f/32 capture enters the sweep, the restart rides em_restart_due.
	 *
	 * A normal-class 0x04 with one absolute Move record: 6 header + 13
	 * payload bytes + 5 record + 3 trailer = 27. */
	{
		uint8_t f[40];
		unsigned i;
		uint32_t s1 = 0, s2 = 0;

		host_cfg_reset();
		lens_cal_boot();
		lens_cfg_request(0x14AA);
		if (aperture_cmd(0x60, EM_CAL_AV) < 0) {
			fail("wiring: the f/32 aperture command got no reply");
		}
		request(0x0A, 0x61, 0x00, 0x00);        /* capture end: entry */
		if (lens_cal_effective_type0(0x14AAu) != 650u) {
			fail("wiring: the f/32 capture did not start the sweep");
		}

		for (i = 0; i < 10; i++) {
			uint16_t n = 27, tgt = (uint16_t)(4000u + 40u * i);

			memset(f, 0, sizeof f);
			f[0] = 0xF0;
			f[1] = (uint8_t)n;
			f[3] = 0x01;                        /* normal class */
			f[4] = (uint8_t)(0x70 + i);
			f[5] = 0x04;
			f[16] = 0x41;                       /* the mode byte */
			f[19] = 0x1D;
			f[20] = (uint8_t)tgt;
			f[21] = (uint8_t)(tgt >> 8);
			/* rec[3] zero, rec[4] mode 0 = absolute */
			f[n - 1] = 0x55;
			host_millis = 1000u + 20u * i;
			host_body_frame(f, n);
			em_poll();
		}
		if (!lens_cal_window_open()) {
			fail("wiring: the window did not open on real 0x04 moves");
		}
		/* the window's clock started at the second frame's tick
		 * (1020 ms); anything past 11020 closes it.  The closing
		 * frame carries no record: a Move on the same frame would
		 * reopen the window its tick just closed. */
		{
			uint16_t n = 23;

			host_millis = 12001;
			f[1] = (uint8_t)n;
			f[4] = 0x7A;
			f[n - 1] = 0x55;
			host_body_frame(f, n);
			em_poll();
		}
		if (lens_cal_window_open()) {
			fail("wiring: the window did not close after 10 s");
		}
		cfg_read2(CFG_TYPE_CAL, &s1, &s2);
		/* the close does NOT write flash from the frame context (an
		 * erase there stalls the CPU and eats frames): the row
		 * advances only when the main loop flushes, which the
		 * restart path (lens_restart) does before raising XDETECT. */
		if (((s1 >> 9) & 7u) != 0u) {
			fail("wiring: the close wrote flash in frame context "
			     "(state %08x)", (unsigned)s1);
		}
		lens_cal_flush();
		cfg_read2(CFG_TYPE_CAL, &s1, &s2);
		if (((s1 >> 9) & 7u) != 1u) {
			fail("wiring: the flush did not advance the candidate "
			     "(state %08x)", (unsigned)s1);
		}
		if (lens_cal_effective_type0(0x14AAu) != 500u
		    || !em_restart_due) {
			fail("wiring: after the close the candidate is %u and "
			     "restart is %d", lens_cal_effective_type0(0x14AAu),
			     em_restart_due);
		}
		/* the restart path (main.c) boots the calibration again. */
		lens_cal_boot();
		if (lens_cal_restart || lens_cal_effective_type0(0x14AAu) != 500u) {
			fail("wiring: the boot after the flush did not take the "
			     "next candidate");
		}
		em_restart_due = 0;
		host_millis = 0;
	}

	/* (i2b) the entry gesture also defers its flash write: nothing is
	 * in flash until the flush. */
	{
		uint32_t a = 0, b = 0;

		host_cfg_reset();
		lens_cal_boot();
		lens_cal_entry(EM_CAL_AV);
		if (cfg_read2(CFG_TYPE_CAL, &a, &b)) {
			fail("wiring: the entry wrote flash in frame context");
		}
		lens_cal_flush();
		if (!cfg_read2(CFG_TYPE_CAL, &a, &b)) {
			fail("wiring: the flush lost the entry");
		}
	}

	/* A full transmit log makes every `sent[before + 1]` read a stale
	 * frame, so it must be an error, not a silent truncation. */
	if (sent_overflow) {
		fail("the transmit log overflowed by %d frame(s) -- every index "
		     "into it after that point is stale", sent_overflow);
	}

	/* --- lens selection: the dial picks the entry (lens_cfg.c) --------
	 *
	 * Runs last: lens_cfg_boot rewrites the lens identity in the
	 * messages, and every section above asserts the boot defaults. */
	{
		/* The 27 presets, code and focal: the generator's table, here
		 * as literals so a generator regression cannot test itself.
		 * f/32 (0x1A00) is the calibration code, not a lens. */
		static const struct { uint16_t av, mm; } PRESET[] = {
			{ 0x1100, 14 }, { 0x1155, 15 }, { 0x11AA, 18 },
			{ 0x1200, 21 }, { 0x1255, 24 }, { 0x12AA, 25 },
			{ 0x1300, 28 }, { 0x1355, 32 }, { 0x13AA, 35 },
			{ 0x1400, 40 }, { 0x1455, 45 }, { 0x14AA, 50 },
			{ 0x1500, 56 }, { 0x1555, 60 }, { 0x15AA, 75 }, { 0x1600, 85 },
			{ 0x1655, 90 }, { 0x16AA, 100 },
			{ 0x1700, 105 }, { 0x1755, 135 }, { 0x17AA, 140 },
			{ 0x1800, 160 }, { 0x1855, 180 }, { 0x18AA, 200 },
			{ 0x1900, 220 }, { 0x1955, 250 }, { 0x19AA, 280 },
		};
		unsigned k;

		host_cfg_reset();

		/* The table itself: codes strictly rising, each matching the
		 * preset it sits on -- the dial matches exactly, so one wrong
		 * code is one dead entry.  27 entries, not 28: dropping the
		 * 320 mm lens without also dropping its test literal is
		 * exactly the drift this literal table exists to catch. */
		if (LENS_TABLE_N != 27u) {
			fail("LENS_TABLE_N is %u, expected 27",
			     (unsigned)LENS_TABLE_N);
		}
		for (k = 0; k < LENS_TABLE_N && k < sizeof(PRESET) / sizeof(PRESET[0]); k++) {
			if (lens_table[k].select_av != PRESET[k].av
			    || lens_table[k].focal_mm != PRESET[k].mm) {
				fail("lens_table[%u] is code %#06x focal %u, "
				     "expected %#06x / %u", k,
				     lens_table[k].select_av,
				     lens_table[k].focal_mm,
				     PRESET[k].av, PRESET[k].mm);
			}
			if (k && lens_table[k - 1].select_av
			                >= lens_table[k].select_av) {
				fail("lens_table[%u] code not above [%u]'s", k,
				     k - 1);
			}
			/* The 35 mm's exit pupil is the hardware-calibrated
			 * value (three sweeps on the A7M3 converged to 650;
			 * cfg journal agrees), baked into the generator -- a
			 * fresh cfg must serve it, not the auto_xpd guess. */
			if (lens_table[8].focal_mm == 35u) {
				unsigned t0 = lens_table[8].optical[OPT_T0_INF]
				            | lens_table[8].optical[OPT_T0_INF + 1] << 8;

				if (t0 != 650u) {
					fail("lens_table: the 35 mm type 0 is "
					     "%u, expected the calibrated 650",
					     t0);
				}
			}
			/* The optical file must be a real one, or the body
			 * gets the fallback (optical_file[]) unnoticed. */
			if (lens_table[k].optical[0] != 'L'
			    || lens_table[k].optical[1] != 'F') {
				fail("lens_table[%u] (%u mm) has no LF optical "
				     "file", k, lens_table[k].focal_mm);
			}
		}

		/* Boot with nothing saved: the 50 mm default, hardware v2. */
		lens_cfg_boot();
		if (em_focal_mm10 != 500u) {
			fail("bare boot reports focal %u, expected 500",
			     em_focal_mm10);
		}
		if (lens_cfg_hw_version() != 2u) {
			fail("bare boot hardware version %u, expected 2",
			     lens_cfg_hw_version());
		}

		/* Dialing f/2.8 selects the 28 mm -- after the capture ends
		 * and the restart re-boots the entry, which is what the
		 * host has instead of a lens restart. */
		lens_cfg_request(0x1300);
		lens_cfg_commit();
		lens_cfg_boot();
		if (em_focal_mm10 != 280u) {
			fail("f/2.8 dial reports focal %u, expected 280",
			     em_focal_mm10);
		}
		/* The odd anchor: f/2.5 is 0x12AA, and it is the 25 mm's. */
		lens_cfg_request(0x12AA);
		lens_cfg_commit();
		lens_cfg_boot();
		if (em_focal_mm10 != 250u) {
			fail("f/2.5 dial reports focal %u, expected 250",
			     em_focal_mm10);
		}

		/* A row under the OLD fourcc must be ignored, not read as an
		 * index into the new table: a field device's saved 'LENS'
		 * row meant the old 8-entry block, where 6 was the 50 mm --
		 * in the new table 6 is the 32 mm. */
		{
			host_cfg_reset();
			host_cfg_inject_raw(CFG_FOURCC('L', 'E', 'N', 'S'), 6);
			lens_cfg_boot();
			if (em_focal_mm10 != 500u) {
				fail("old 'LENS' row chosen: focal %u, expected "
				     "the 500 default", em_focal_mm10);
			}
		}

		/* THE f/1.2 MACRO ENTRY.  The boot's first armed request +
		 * commit sets the macro latch (cfg HW bit9) and persists it;
		 * the firmware no longer flips the hardware version.  Dialing
		 * away disarms, and leaving f/1.2 after the latch clears it
		 * at the next commit; a power cycle reads the latch back. */
		host_cfg_reset();
		lens_cfg_boot();
		if (lens_cfg_macro()) {
			fail("a bare boot has the macro latch set");
		}
		lens_cfg_request(EM_HW_SWITCH_AV);
		lens_cfg_request(0x1300);            /* dial away disarms */
		lens_cfg_commit();
		if (lens_cfg_macro()) {
			fail("an armed request fired although the dial left "
			     "f/1.2 before the commit");
		}
		lens_cfg_request(EM_HW_SWITCH_AV);   /* back: re-armed */
		lens_cfg_commit();
		if (!lens_cfg_macro()) {
			fail("the f/1.2 first shot did not enter macro mode");
		}
		{
			uint32_t hw;
			if (!cfg_read(CFG_TYPE_HW, &hw) || !(hw & 0x200u)) {
				fail("the macro latch is not persisted in the "
				     "saved HW row (hw=%#x)", (unsigned)hw);
			}
		}
		lens_cfg_boot();                     /* the power cycle reads it back */
		if (!lens_cfg_macro()) {
			fail("the macro latch did not survive the boot");
		}
		lens_cfg_request(0x1300);            /* dial away clears at commit */
		lens_cfg_commit();
		if (lens_cfg_macro()) {
			fail("leaving f/1.2 did not clear the macro latch");
		}
		if (lens_cfg_hw_version() != 2u) {
			fail("macro entry changed the hardware version (now %u)",
			     lens_cfg_hw_version());
		}
		/* The latch must survive the restart: the commit raises
		 * XDETECT, the body cuts power, and the cold boot reads the
		 * saved row.  A later armed request with the latch already
		 * set just rewrites it -- the version stays untouched. */
		lens_cfg_request(EM_HW_SWITCH_AV);
		lens_cfg_commit();
		lens_cfg_boot();
		lens_cfg_request(EM_HW_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_hw_version() != 2u) {
			fail("a commit at f/1.2 flipped the version (now %u)",
			     lens_cfg_hw_version());
		}
		/* Macro latched: a body Move is counted but never executed --
		 * em_focus_pending stays clear, the reply side is untouched. */
		{
			uint8_t f[40];
			uint16_t n = 27, tgt = 4000;

			memset(f, 0, sizeof f);
			f[0] = 0xF0;
			f[1] = (uint8_t)n;
			f[3] = 0x01;                    /* normal class */
			f[4] = 0x80;
			f[5] = 0x04;
			f[16] = 0x41;                   /* the mode byte */
			f[19] = 0x1D;
			f[20] = (uint8_t)tgt;
			f[21] = (uint8_t)(tgt >> 8);
			f[n - 1] = 0x55;
			em_focus_pending = 0;
			host_millis = 20000;
			{
				unsigned seen_before = (unsigned)sent_n;

				host_body_frame(f, n);
				em_poll();
				if (em_focus_pending) {
					fail("macro: a body Move was executed");
				}
				/* events ride a later frame's tail: the
				 * status pair goes on the body's frame
				 * sync pulse */
				{
					unsigned k;

					for (k = 0; k < 4; k++) {
						host_frame_sync();
						em_poll();
					}
				}
				/* THE COMPLETION EVENT: a dropped Move must
				 * still post its 0x1D -- the body releases
				 * the shutter on it, and a silent drop
				 * locks the release. */
				{
					unsigned i;
					int got = 0;

					for (i = seen_before; i < (unsigned)sent_n && !got; i++) {
						uint16_t b;

						for (b = 6; b + 1 < sent_len[i]; b++) {
							if (sent[i][b] == 0x1Du) {
								got = 1;
							}
						}
					}
					if (!got) {
						fail("macro: the dropped Move "
						     "posted no completion "
						     "event (0x1D)");
					}
				}
			}
			lens_cfg_request(0x1300);       /* dial away: AF again */
			lens_cfg_commit();
			if (lens_cfg_macro()) {
				fail("macro: dialing away left the latch set");
			}
			em_focus_pending = 0;
			f[4] = 0x81;
			host_millis = 20100;
			host_body_frame(f, n);
			em_poll();
			if (!em_focus_pending) {
				fail("macro: after leaving f/1.2 a body Move "
				     "was ignored");
			}
		}
		/* Leaving f/1.2 for the slot the dial came from must still
		 * schedule the restart whose commit clears the latch: the
		 * same-slot early return in lens_cfg_request would swallow
		 * it (final review, critical 2).  Real path: a 0x1B at the
		 * current slot, then the capture end. */
		lens_cfg_request(EM_HW_SWITCH_AV);   /* re-latch */
		lens_cfg_commit();
		if (!lens_cfg_macro()) {
			fail("macro: the re-arm commit did not latch");
		}
		em_restart_due = 0;
		lens_changed = 0;      /* the host build has no main loop to clear it */
		if (aperture_cmd(0x82, 0x1300) < 0) {
			fail("macro: the same-slot 0x1B drew no reply");
		}
		request(0x0A, 0x83, 0x00, 0x00);     /* the capture end */
		if (!em_restart_due) {
			fail("macro: the same-slot dial-away did not "
			     "schedule the clearing restart");
		}
		lens_cfg_commit();                   /* the restart's commit */
		if (lens_cfg_macro()) {
			fail("macro: the same-slot dial-away left the latch");
		}
		if (em_focal_mm10 != 280u) {
			fail("the f/1.2 commits disturbed the lens choice: "
			     "focal %u, expected the dialed 28 mm (280)",
			     em_focal_mm10);
		}
		host_cfg_reset();
		/* THE f/1.1 INFINITY ENTRY: same machinery as the macro one,
		 * but mode 2 -- the stop drive alone is the working point. */
		host_cfg_reset();
		lens_cfg_boot();
		lens_cfg_request(EM_INF_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_macro() == 0u || lens_cfg_mode() != 2u) {
			fail("the f/1.1 first shot did not enter infinity "
			     "mode (mode %u)", lens_cfg_mode());
		}
		{
			uint32_t hw;
			if (!cfg_read(CFG_TYPE_HW, &hw) || !(hw & 0x400u)) {
				fail("the infinity latch is not persisted in "
				     "bit 10 (hw=%#x)", (unsigned)hw);
			}
		}
		lens_cfg_boot();
		if (lens_cfg_mode() != 2u) {
			fail("the infinity mode did not survive the boot");
		}
		lens_cfg_request(0x1300);
		lens_cfg_commit();
		if (lens_cfg_mode() != 0u) {
			fail("leaving f/1.1 did not clear infinity mode");
		}
		/* the two gestures must not cross-contaminate */
		lens_cfg_request(EM_HW_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_mode() != 1u) {
			fail("f/1.3 after f/1.1 armed the wrong mode (%u)",
			     lens_cfg_mode());
		}
		lens_cfg_request(EM_INF_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_mode() != 2u) {
			fail("f/1.1 after f/1.3 armed the wrong mode (%u)",
			     lens_cfg_mode());
		}

		/* --- THE IDENTITY TOGGLE (f/1.4, EM_ID_SWITCH_AV) ---------
		 * Native is the fresh-cfg default; a shot at a freshly-
		 * arrived f/1.4 flips native <-> stock, kept in cfg across
		 * boots.  Parked bursts are daily shots; leaving cancels;
		 * the f/1.1/f/1.3 gestures leave the identity alone. */
		host_cfg_reset();
		lens_cfg_boot();
		if (lens_cfg_identity() != 1u) {
			fail("a fresh cfg booted identity %u, expected native "
			     "(1)", lens_cfg_identity());
		}
		{
			/* the native surface's mask bits, back in 0x01 */
			static const struct { unsigned bit; uint8_t id; }
			NATIVE_BITS[] = {
				{ 33, 0x22 }, { 45, 0x2E }, { 46, 0x2F },
				{ 52, 0x35 }, { 57, 0x3A }, { 58, 0x3B },
				{ 59, 0x3C },
			};
			unsigned k;
			uint16_t lid = em_msg_07[15]
			               | ((uint16_t)em_msg_07[16] << 8);

			for (k = 0; k < sizeof(NATIVE_BITS) / sizeof(NATIVE_BITS[0]); k++) {
				unsigned b = NATIVE_BITS[k].bit;

				if (!(em_msg_01[6 + b / 8] & (1u << (b % 8)))) {
					fail("native boot: 0x01 does not advertise "
					     "0x%02X (bit %u)", NATIVE_BITS[k].id, b);
				}
			}
			if (em_msg_07[6] != 0x01) {
				fail("native boot: 0x07 pl[0] is %#04x, expected "
				     "01 (native class)", em_msg_07[6]);
			}
			if ((lid >> 14) != 3u) {
				fail("native boot: lens id %#06x left the "
				     "third-party block", lid);
			}
			if (em_msg_05[0x65] != 0x11) {
				fail("native boot: 0x05 pl[95] is %#04x, expected "
				     "0x11", em_msg_05[0x65]);
			}
		}

		/* Parked: the boot's cold latch means the f/1.4 stop is
		 * consumed -- a shot there is the daily shot, no flip, no
		 * restart. */
		lens_cfg_note_av(EM_ID_SWITCH_AV);
		if (lens_identity_toggle) {
			fail("a boot-parked f/1.4 armed the identity toggle");
		}
		em_restart_due = 0;
		lens_cfg_commit();
		if (lens_cfg_identity() != 1u || em_restart_due) {
			fail("a parked f/1.4 shot flipped (%u) or restarted (%u)",
			     lens_cfg_identity(), em_restart_due);
		}

		/* THE ECHO CLAMP: a request at the toggle stop reads as the
		 * daily stop -- wide open -- so the parked adapter sits on
		 * f/1.0, never on f/1.4.  Any other request echoes. */
		{
			int idx = aperture_cmd(0x8A, EM_ID_SWITCH_AV);
			uint16_t now;

			if (idx < 0) {
				fail("the parked f/1.4 iris command drew no reply");
			} else {
				now = sent[idx][6] | ((uint16_t)sent[idx][7] << 8);
				if (now != 0x1000u) {
					fail("the parked f/1.4 echoed %#06x, "
					     "expected the f/1.0 daily stop", now);
				}
			}
			idx = aperture_cmd(0x8B, 0x1300);
			if (idx < 0) {
				fail("the f/2.8 iris command drew no reply");
			} else {
				now = sent[idx][6] | ((uint16_t)sent[idx][7] << 8);
				if (now != 0x1300u) {
					fail("the f/2.8 echo changed: %#06x", now);
				}
			}
		}

		/* Arrive from elsewhere: arms.  Dial away: cancels.  A
		 * gesture stop is "elsewhere" too, and flips nothing. */
		lens_cfg_note_av(0x1300);
		lens_cfg_request(EM_ID_SWITCH_AV);
		if (!lens_identity_toggle) {
			fail("an arrived f/1.4 did not arm the identity toggle");
		}
		lens_cfg_request(0x1300);
		if (lens_identity_toggle) {
			fail("dialing away from f/1.4 left the toggle armed");
		}
		lens_cfg_request(EM_INF_SWITCH_AV);
		if (lens_identity_toggle) {
			fail("the f/1.1 gesture left the identity toggle armed");
		}

		/* f/1.1 armed, then the f/1.4 shot: the identity toggles and
		 * the mode exits through the normal path. */
		lens_cfg_request(EM_INF_SWITCH_AV);  /* the infinity arm */
		lens_cfg_request(EM_ID_SWITCH_AV);   /* the toggle shot */
		lens_cfg_commit();
		if (lens_cfg_identity() != 0u) {
			fail("the toggle commit did not flip to stock (now %u)",
			     lens_cfg_identity());
		}
		if (lens_cfg_mode() != 0u) {
			fail("the f/1.4 shot left infinity latched (mode %u)",
			     lens_cfg_mode());
		}
		lens_cfg_boot();                     /* the restart serves stock */
		if (lens_cfg_identity() != 0u) {
			fail("the stock identity did not survive the boot");
		}
		{
			unsigned k;
			uint16_t lid = em_msg_07[15]
			               | ((uint16_t)em_msg_07[16] << 8);

			/* the stock surface's withdrawn bits stay withdrawn */
			{
				static const uint8_t gone[] = {
					0x22, 0x2E, 0x2F, 0x35, 0x3A, 0x3B, 0x3C,
				};

				for (k = 0; k < sizeof(gone); k++) {
					unsigned b = (unsigned)(gone[k] - 1);

					if (em_msg_01[6 + b / 8] & (1u << (b % 8))) {
						fail("stock boot: 0x01 advertises "
						     "0x%02X", gone[k]);
					}
				}
			}
			if (em_msg_07[6] != 0x02) {
				fail("stock boot: 0x07 pl[0] is %#04x, expected "
				     "02 (adapter class)", em_msg_07[6]);
			}
			if (lid >= 0x100u) {
				fail("stock boot: lens id %#06x left the legacy "
				     "block", lid);
			}
			if (em_msg_05[0x65] != 0x00) {
				fail("stock boot: 0x05 pl[95] is %#04x, expected "
				     "0", em_msg_05[0x65]);
			}
		}
		/* THE APERTURE DECLARATION, re-asserted on the stock surface:
		 * the stock frame's own f/2.8-f/22.6 range would starve the
		 * f/1.1/f/1.3/f/32 gestures of their codes. */
		if (em_msg_08[6] != 0x00 || em_msg_08[7] != 0x10
		    || em_msg_08[8] != 0x00 || em_msg_08[9] != 0x1A) {
			fail("stock boot: the 0x08 aperture range is "
			     "%02x %02x %02x %02x, expected 00 10 00 1a",
			     em_msg_08[6], em_msg_08[7], em_msg_08[8],
			     em_msg_08[9]);
		}
		if (em_msg_08[26] != 0x10) {
			fail("stock boot: the 0x08 nameplate is %#04x, "
			     "expected 0x10 (f/1.0)", em_msg_08[26]);
		}

		/* Toggle back the same way; the boot serves native again. */
		lens_cfg_note_av(0x1300);
		lens_cfg_request(EM_ID_SWITCH_AV);
		lens_cfg_commit();
		lens_cfg_boot();
		if (lens_cfg_identity() != 1u || em_msg_05[0x65] != 0x11) {
			fail("toggling back did not restore the native surface "
			     "(identity %u, pl95 %#04x)", lens_cfg_identity(),
			     em_msg_05[0x65]);
		}
		/* and the aperture declaration rides on the native surface too */
		if (em_msg_08[6] != 0x00 || em_msg_08[7] != 0x10
		    || em_msg_08[8] != 0x00 || em_msg_08[9] != 0x1A
		    || em_msg_08[26] != 0x10) {
			fail("native boot: the 0x08 aperture declaration was "
			     "not re-asserted");
		}

		/* --- THE HOST'S PER-GESTURE SWITCHES (HW bits 11-13) -------
		 * A set bit disables that gesture; absent = all enabled. */
		host_cfg_reset();
		cfg_write(CFG_TYPE_HW, 2u | HW_GESTURE_INF_OFF
		          | HW_GESTURE_MACRO_OFF | HW_GESTURE_IDENTITY_OFF);
		lens_cfg_boot();
		if (lens_cfg_macro_enabled() || lens_cfg_infinity_enabled()
		    || lens_cfg_identity_enabled()) {
			fail("all three switch bits set: gestures still enabled");
		}
		lens_cfg_request(EM_HW_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_macro() || lens_cfg_mode() != 0u) {
			fail("f/1.3 gesture ran while disabled (mode %u)",
			     lens_cfg_mode());
		}
		lens_cfg_request(EM_INF_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_macro() || lens_cfg_mode() != 0u) {
			fail("f/1.1 gesture ran while disabled (mode %u)",
			     lens_cfg_mode());
		}
		/* identity off: f/1.4 does not flip and selects the 14 mm
		 * preset again instead of being shadowed */
		lens_cfg_note_av(0x1300);
		lens_cfg_request(EM_ID_SWITCH_AV);
		if (lens_identity_toggle) {
			fail("identity toggle armed while disabled");
		}
		lens_cfg_commit();
		lens_cfg_boot();
		if (lens_cfg_identity() != 1u) {
			fail("identity flipped while disabled (now %u)",
			     lens_cfg_identity());
		}
		if (em_focal_mm10 != 140u) {
			fail("f/1.4 with the toggle off selected focal %u, "
			     "expected the 14 mm preset (140)", em_focal_mm10);
		}
		/* the echo clamp is part of the toggle: off, f/1.4 echoes */
		{
			int idx = aperture_cmd(0x8A, EM_ID_SWITCH_AV);
			uint16_t now;

			if (idx < 0) {
				fail("the f/1.4 iris command drew no reply");
			} else {
				now = sent[idx][6] | ((uint16_t)sent[idx][7] << 8);
				if (now != EM_ID_SWITCH_AV) {
					fail("disabled toggle: f/1.4 echoed %#06x, "
					     "expected %#06x", now,
					     EM_ID_SWITCH_AV);
				}
			}
		}
		/* only one switch off: the others still fire, and the
		 * firmware's HW writes keep the disable bits */
		host_cfg_reset();
		cfg_write(CFG_TYPE_HW, 2u | HW_GESTURE_MACRO_OFF);
		lens_cfg_boot();
		if (lens_cfg_macro_enabled() || !lens_cfg_infinity_enabled()
		    || !lens_cfg_identity_enabled()) {
			fail("per-gesture switches not read individually");
		}
		lens_cfg_request(EM_INF_SWITCH_AV);
		lens_cfg_commit();
		if (lens_cfg_mode() != 2u) {
			fail("disabled macro bit blocked the infinity gesture "
			     "(mode %u)", lens_cfg_mode());
		}
		{
			uint32_t hw;
			if (!cfg_read(CFG_TYPE_HW, &hw)
			    || !(hw & HW_GESTURE_MACRO_OFF)) {
				fail("the commit dropped the disable bit "
				     "(hw=%#x)", (unsigned)hw);
			}
		}
		/* a disabled gesture cannot stay latched from an old row */
		host_cfg_reset();
		cfg_write(CFG_TYPE_HW, 2u | 0x200u | HW_GESTURE_MACRO_OFF);
		lens_cfg_boot();
		if (lens_cfg_mode() != 0u) {
			fail("a stale macro latch survived a disabled switch");
		}

		host_cfg_reset();
	}

	/* --- THE POS_A LEAD SCALE (2.12.6 A/B) ----------------------------
	 * The body reads POS_A's lead over POS_B as the move's progress;
	 * the storm dumps showed its targets swinging +-100-520 counts per
	 * frame after a manual change.  em_set_posa_scale halves that lead:
	 * mid-move it must stay positive (A == B stalls the shutter --
	 * field report) and shrink to about half of full scale. */
	{
		extern void em_set_posa_scale(uint8_t pct);
		int before, lead100, lead50, k;
		/* pl[20..21] POS_A, pl[2..3] POS_B (emount.c EM06_POS_*) */
		/* pl[20..21] POS_A, pl[2..3] POS_B -- emount.c's EM06_POS_* */
		#define T_POSA 0x08
		#define T_POSB 0x1A

		em_set_posa_scale(100);
		em_set_motor(1);
		em_set_focus_position(5000, 5400);
		host_frame_sync();
		em_poll();
		for (k = 0; k < 3; k++) {
			host_frame_sync();
			em_poll();
		}
		before = sent_n;
		host_frame_sync();
		em_poll();
		check_frame(before,     0x05, "posa scale: status 0x05");
		check_frame(before + 1, 0x06, "posa scale: status 0x06");
		lead100 = (int)em_msg_06[T_POSA]
		          + 256 * (int)em_msg_06[T_POSA + 1]
		          - (int)em_msg_06[T_POSB]
		          - 256 * (int)em_msg_06[T_POSB + 1];

		em_set_posa_scale(50);
		em_set_motor(1);
		em_set_focus_position(5000, 5400);
		host_frame_sync();
		em_poll();
		check_frame(before,     0x05, "posa scale: status 0x05 (50)");
		check_frame(before + 1, 0x06, "posa scale: status 0x06 (50)");
		lead50 = (int)em_msg_06[T_POSA]
		         + 256 * (int)em_msg_06[T_POSA + 1]
		         - (int)em_msg_06[T_POSB]
		         - 256 * (int)em_msg_06[T_POSB + 1];
		em_set_posa_scale(100);

		if (lead50 <= 0) {
			fail("posa scale: lead 50%% = %d -- A == B freezes the "
			     "shutter", lead50);
		}
		if (2 * lead50 > lead100 + 2 || 2 * lead50 < lead100 - 2) {
			fail("posa scale: lead 50%% = %d vs 100%% = %d -- not "
			     "half", lead50, lead100);
		}
	}

	/* --- THE LEAD SCALE MUST NOT ALTERNATE ----------------------------
	 * 2.12.6 alternated 50 %/100 % every 256 motor frames; the RETG
	 * bucket tags came out one-sided (and the decoder mislabeled them)
	 * and the experiment was indeterminate.  2.12.10 is back at 100:
	 * 600 moving frames must all score bucket 1 and none bucket 0. */
	{
		uint16_t n5a, n5b, n1a, n1b;
		unsigned k;

		n5a = em_fcst_err_n(0);
		n1a = em_fcst_err_n(1);
		em_set_posa_scale(100);
		em_set_motor(1);
		for (k = 0; k < 600; k++) {
			em_sample_position(5000 + k);
			em_set_focus_position(5000 + k, 5600);
			host_frame_sync();
			em_poll();
		}
		n5b = em_fcst_err_n(0);
		n1b = em_fcst_err_n(1);
		/* One stale sample is legal: g_posa_bucket only updates when
		 * the next moving POS_A is built, so the loop's first latch
		 * still scores under the old bucket.  A real alternation
		 * would add hundreds to bucket 0, not one. */
		if (n1b - n1a < 200 || n5b - n5a > 1) {
			fail("lead scale: %u new 100%% scores, %u new 50%% "
			     "scores -- the scale must stay at 100",
			     n1b - n1a, n5b - n5a);
		}
	}

	printf("%d frames sent, %u received, %d failure(s)\n",
	       sent_n, (unsigned)em_frames_rx, failures);
	return failures ? 1 : 0;
}
