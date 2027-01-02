#include "board.h"
#include "delay.h"
#include "abs_encoder.h"
#include "motor.h"
#include "servo.h"

/* How far past the target counts as a runaway.
 *
 * RAISED FROM 200.  The old controller latched a direction for the whole move
 * and could not correct an overshoot at all, so anything past the target was
 * unrecoverable and 200 was the right place to give up.  This one's profile
 * reverses by itself the moment the error changes sign -- correcting overshoot
 * is ordinary operation now -- so 200 would abort a move that was about to
 * recover.  600 is a tenth of the travel: still far too much to be anything
 * but a broken feedback path. */
#define RUNAWAY_MARGIN  600

/* How far it may travel in the wrong direction before we stop.
 *
 * RAISED FROM 40, which produced a false positive on a camera.  The body
 * issues its next target 20-90 ms after the previous move finishes, and the
 * mechanism is still relaxing backwards from that move when the new one
 * starts.  That spring-back measures 20-28 counts on a scripted run and more
 * than 40 in service, where a move commanded +122 counts was aborted after
 * reading -40 within ten milliseconds.
 *
 * The guard is for INVERTED FEEDBACK, which produces sustained motion away
 * from the target under drive.  Relaxation is a decaying settle.  A larger
 * margin separates them crudely but reliably, and the cost is bounded: 120
 * counts is 2% of the travel, and an inverted encoder is still caught inside
 * a tenth of a second. */
#define WRONG_WAY_MARGIN 120

/* How recently the previous leg must have ended for its exit speed to stand
 * for the mechanism's speed now: inside the ~33 ms coast. */
#define SERVO_COAST_MS 50

/* The speed and time at which the last leg ended -- a leg cut short at speed
 * leaves the mechanism coasting into the next one. */
static int32_t  s_v_exit;
static uint32_t s_t_exit;
static uint8_t  s_exit_valid;

/* Trace sample spacing.  24 samples covers 192 ms of a 400 ms timeout. */
#define SERVO_TRACE_MS 8

/* THE CONTROL PERIOD.
 *
 * 5 ms, against the stock's 11.  Two measurements set it:
 *
 *   - one iteration of this loop costs 1.06 ms on the camera, consistently
 *     (best 1.034, worst 1.066 across two measured runs), so 5 ms is
 *     four or five iterations and the pump still runs at full rate
 *     underneath.
 *   - velocity comes from differencing position over the period, and the
 *     encoder noise that survives that is 0.16 counts/ms at 5 ms against
 *     0.53 at 1 ms.  The profile commands 1.2 counts/ms at 50 counts of
 *     error, so 5 ms leaves a signal-to-noise of about seven right down to
 *     the target; 1 ms would leave two.
 *
 * Faster than the stock mainly matters at breakaway: the instant the
 * mechanism lets go it is travelling 25 counts/ms, and the loop cannot cut
 * the drive until its next step.  At 11 ms that is 275 counts of lurch; at
 * 5 ms it is 125. */
#define SERVO_STEP_MS  5

/* THE RETARGET EVENT RING -- session-scoped, last 36 events, oldest
 * first.  Micro-absorbs are not logged: at ~30 Hz they are the noise
 * floor and would fill the ring before the storm it exists to record.
 * Flushed to the RETG pages at park; lost on abrupt power-off, like
 * FLST. */
#define SERVO28_RETG_DEPTH 36
static struct {
	uint32_t t_ms;
	uint16_t target;
	int16_t  delta;
	uint8_t  kind;
	uint8_t  bucket;   /* the lead-scale bucket stamped on this event */
	uint8_t  leg;      /* leg sequence mod 4, for boundary detection */
} retg_ring[SERVO28_RETG_DEPTH];
static uint8_t retg_head;   /* next write slot */
static uint8_t retg_count;  /* saturates at SERVO28_RETG_DEPTH */
static uint8_t retg_bucket; /* the lead-scale bucket, pushed per POS_A frame */
static uint8_t retg_leg;    /* increments once per servo28_move_rel */

static void retg_log(uint32_t now, uint16_t target, int16_t delta,
                     uint8_t kind)
{

	retg_ring[retg_head].t_ms   = now;
	retg_ring[retg_head].target = target;
	retg_ring[retg_head].delta  = delta;
	retg_ring[retg_head].kind   = kind;
	retg_ring[retg_head].bucket = retg_bucket;
	retg_ring[retg_head].leg    = retg_leg & 3u;
	retg_head = (uint8_t)((retg_head + 1u) % SERVO28_RETG_DEPTH);
	if (retg_count < SERVO28_RETG_DEPTH) {
		retg_count++;
	}
}

void servo28_set_bucket(uint8_t b)
{
	retg_bucket = b;
}

uint8_t servo28_retg_count(void)
{
	return retg_count;
}

uint8_t servo28_retg(uint8_t idx, uint32_t *t_ms, uint16_t *target,
                     int16_t *delta, uint8_t *kind, uint8_t *bucket)
{
	uint8_t first = (retg_count < SERVO28_RETG_DEPTH) ? 0 : retg_head;

	if (idx >= retg_count) {
		return 0;
	}
	idx = (uint8_t)((first + idx) % SERVO28_RETG_DEPTH);
	*t_ms   = retg_ring[idx].t_ms;
	*target = retg_ring[idx].target;
	*delta  = retg_ring[idx].delta;
	*kind   = retg_ring[idx].kind;
	/* Low bits carry bucket (bit 0) and leg id (bits 2:1); the trail
	 * writer packs all three into the event word. */
	*bucket = (uint8_t)(retg_ring[idx].bucket
	                    | (retg_ring[idx].leg << 1));
	return 1;
}

/* Clamp helper: keeps the arithmetic below readable. */
static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

/* IS IT THERE, AND SLOW ENOUGH TO STAY THERE?
 *
 * One function because the answer is needed in two places -- the main loop
 * tests it to decide whether to finish, and the control step counts how many
 * steps in a row it has held -- and having the condition written twice is a
 * trap: the two would only have to drift apart by a count for the counter to
 * stop reaching its threshold, and the move would then quietly run to its
 * timeout with nothing to say why. */
static int servo_settled(const struct servo_cfg *cfg, int32_t err,
                         int32_t v_meas)
{
	int32_t spd = v_meas < 0 ? -v_meas : v_meas;

	return err <= cfg->tolerance && err >= -cfg->tolerance
	       && (!cfg->v_arrive || spd <= cfg->v_arrive);
}

void servo28_move_rel(int32_t delta, const struct servo_cfg *cfg,
                    struct servo_result *out)
{
	int32_t  start  = abs_encoder_track();
	int32_t  target = start + delta;
	/* Where the controller actually steers, which is a little beyond the
	 * target so that stopping at the near edge of the arrival band leaves
	 * it ON the target.  See cfg->aim_ahead. */
	int32_t  aim;
	uint32_t t0     = millis();
	uint32_t t_last_move = t0;
	int32_t  last   = start;   /* last reading that cleared the noise band */

	/* Per-LEG state.  A retarget starts a new leg, and everything measured
	 * from the beginning of a move restarts with it. */
	int32_t  leg_start = start;
	/* The direction the leg was ASKED for.  Used only by the wrong-way
	 * guard -- the control law itself has no per-leg direction any more,
	 * which is what lets it correct an overshoot instead of giving up on
	 * it. */
	int16_t  leg_sign  = (delta >= 0) ? 1 : -1;
	uint32_t t_leg     = t0;
	uint8_t  n_retarget = 0;

	/* THE CONTROLLER'S OWN STATE. */
	uint32_t t_ctl   = t0;
	int32_t  pos_ctl = start;
	int32_t  v_meas  = 0;
	int32_t  v_prev  = 0;      /* last step's commanded speed */
	uint8_t  moved_ever = 0;   /* the leg has reached measured motion once */
	int32_t  duty    = 0;
	int32_t  boost   = 0;      /* the climbing floor; see servo.h */
	uint8_t  n_still = 0;      /* consecutive steps meeting the arrival test */
	/* The progress watermark: the closest folded error ever reached, and
	 * when it last improved by more than the noise band.  Noise-band
	 * jitter cannot refresh it -- only real approach can. */
	int32_t  best_err;
	uint32_t t_progress;
	/* The absorbed-drift reference: the target as of the last formal
	 * retarget (or leg start).  Nudges under retarget_min move the
	 * target away from it; net drift past retarget_promote re-grounds
	 * the baselines. */
	int32_t  drift_ref;
	uint8_t  n_promote;
	uint16_t n_absorbed;
	/* The big-command lockout horizon: formal re-aims before this
	 * moment are dropped -- see cfg->bigcmd_threshold. */
	uint32_t lockout_until;
	/* Set when the window was (re-)armed by a mid-leg big re-aim rather
	 * than the leg's opening command -- the RETG kind follows it. */
	uint8_t  lockout_mid;

	/* The reversal brake window.  Only a genuine slam goes through it now;
	 * see cfg->reverse_brake_above. */
	uint32_t t_hold = 0;
	int      holding = 0;
	/* After a direction-changing retarget the mechanism still carries
	 * momentum the OLD way and travels further that way before it turns.
	 * From the new leg's point of view that is movement away from the
	 * target -- exactly what the wrong-way guard exists to catch -- so the
	 * guard has to wait, and the baseline it will finally use is the
	 * turnaround point rather than where the command arrived. */
	int      rebase  = 0;
	uint32_t t_rebase = 0;

	uint32_t t_trace = t0;
	uint16_t duty_first = 0;

	out->retargets      = 0;
	out->target         = target;
	out->start          = start;
	out->end            = start;
	out->peak_overshoot = 0;
	out->duty_peak      = 0;
	out->duty_first     = 0;
	out->outcome        = SERVO_TIMEOUT;
	out->trace_n        = 0;
	out->trace_ms       = SERVO_TRACE_MS;

	aim = target + (int32_t)leg_sign * cfg->aim_ahead;
	best_err   = (leg_sign > 0) ? target - start : start - target;
	t_progress = t0;
	drift_ref  = target;
	n_promote  = 0;
	n_absorbed = 0;
	/* A big commanded sweep arms the lockout: the body reframed, and
	 * its interim re-aims judge mid-transition frames -- the servo
	 * commits to the sweep and lets the body's opinion settle. */
	lockout_until = (cfg->bigcmd_threshold
	                 && ((delta >= 0 ? delta : -delta)
	                     >= cfg->bigcmd_threshold))
	                ? t0 + cfg->lockout_ms : 0;
	lockout_mid   = 0;
	/* Record the leg opening itself: the next dump needs explicit leg
	 * boundaries (Fable audit 2027-01-02) and the armed/unarmed state
	 * to make midlock attribution decidable. */
	retg_leg++;
	retg_log(t0, (uint16_t)target, (int16_t)delta,
	         lockout_until ? EM_RETG_LEGLOCK : EM_RETG_LEGSTART);

	if (!cfg->dry) {
		motor_attach_pins();
	}

	/* Starting against a mechanism still coasting the other way -- the
	 * previous leg was cut short at speed -- goes through the same brake
	 * as a reversing retarget, and the wrong-way guard waits out the
	 * coast. */
	if (s_exit_valid && cfg->reverse_brake_ms
	    && (uint32_t)(t0 - s_t_exit) < SERVO_COAST_MS
	    && ((leg_sign > 0 && s_v_exit < -cfg->reverse_brake_above)
	        || (leg_sign < 0 && s_v_exit > cfg->reverse_brake_above))) {
		v_meas   = s_v_exit;
		holding  = 1;
		t_hold   = t0;
		rebase   = 1;
		t_rebase = t0;
		if (!cfg->dry) {
			motor_drive(0);
			motor_brake();
		}
	}

	for (;;) {
		int32_t  pos;
		uint32_t now;

		/* Read FIRST, decide on that reading, pump last. */
		pos = abs_encoder_track();
		now = millis();

		if (out->trace_n < SERVO_TRACE_N
		    && (out->trace_n == 0
		        || (uint32_t)(now - t_trace) >= SERVO_TRACE_MS)) {
			t_trace = now;
			out->trace[out->trace_n++] = abs_encoder_raw();
		}

		if (pos > last + cfg->noise || pos < last - cfg->noise) {
			if (!duty_first && duty) {
				duty_first = (uint16_t)(duty < 0 ? -duty : duty);
			}
			last        = pos;
			t_last_move = now;
		}
		/* THE PROGRESS WATERMARK.  Folded error, positive short of
		 * the target and negative past it; only real approach moves
		 * it.  A braked reversal is not progress, so holding does
		 * not refresh -- the brake bound keeps that window short. */
		if (!holding) {
			int32_t err_now = (leg_sign > 0) ? target - pos
			                                 : pos - target;
			if (err_now < best_err - cfg->noise) {
				best_err   = err_now;
				t_progress = now;
			}
		}

		/* How far past the target it has been, in the direction it was
		 * asked to travel.  Recorded every iteration because the whole
		 * point of the new law is that an overshoot gets corrected --
		 * so the final position cannot show one happened. */
		{
			int32_t past = (leg_sign > 0) ? pos - target : target - pos;

			if (past > out->peak_overshoot) {
				out->peak_overshoot = past;
			}
		}

		/* --- the body may move the goalposts ---------------------- */
		if (cfg->retarget && !holding) {
			int32_t nt = target;

			if (cfg->retarget(&nt)) {
				int32_t change = nt - target;

				if (change < 0) {
					change = -change;
				}
				/* A small change the same way is taken as it
				 * is, and nothing else: the leg carries on,
				 * its deadline and guards untouched.  One
				 * under retarget_min that turns the move round
				 * is still ignored. */
				if (change <= cfg->retarget_min
				    && change != 0
				    && ((nt >= pos) ? 1 : -1) == leg_sign) {
					target      = nt;
					out->target = target;
					aim         = target
					              + (int32_t)leg_sign * cfg->aim_ahead;
					/* The silent drag, and its bound: a
					 * SIGNED net past retarget_promote
					 * is a genuine re-aim the body
					 * never formally sent, so the
					 * baselines re-ground -- leg_start,
					 * watermark, drift reference -- but
					 * t_leg and n_retarget do NOT: the
					 * deadline watches the body, not
					 * its own echo.  Signed, because
					 * an unsigned sum promotes on
					 * +-11 ping-pong with zero net
					 * drift. */
					if (n_absorbed < 65535u) {
						n_absorbed += 1;
					}
					if (cfg->retarget_promote) {
						int32_t net = nt - drift_ref;
						if (net < 0) {
							net = -net;
						}
						if (net >= cfg->retarget_promote) {
							leg_start  = pos;
							t_progress = now;
							best_err   = (leg_sign > 0)
							             ? target - pos
							             : pos - target;
							drift_ref  = nt;
							if (n_promote < 255u) {
								n_promote++;
							}
							retg_log(now, nt,
							         (int16_t)net,
							         EM_RETG_PROMOTE);
						}
					}
				} else if (change > cfg->retarget_min
				           && now < lockout_until) {
					/* Mid-lockout: dropped.  Counted
					 * with the silent nudges so the
					 * trail shows the suppression;
					 * the body re-sends its wish
					 * after the window closes. */
					if (n_absorbed < 65535u) {
						n_absorbed += 1;
					}
					retg_log(now, nt, (int16_t)change,
					         lockout_mid ? EM_RETG_MIDLOCK
					                     : EM_RETG_LOCKOUT);
				} else if (change > cfg->retarget_min) {
					int16_t ns = (nt >= pos) ? 1 : -1;
					/* Captured BEFORE leg_sign is updated.
					 * Testing it afterwards compares the
					 * new sign with itself, so the reverse
					 * brake never fired at all -- and the
					 * bug is invisible in the position
					 * data, because the move still ends in
					 * the right place. */
					int     reversed = (ns != leg_sign);

					target = nt;
					if (n_retarget < 255u) {
						n_retarget++;   /* a count for the trail */
					}
					out->retargets = n_retarget;
					out->target    = target;

					if (reversed) {
						rebase   = 1;
						t_rebase = now;
					}
					leg_start   = pos;
					leg_sign    = ns;
					aim         = target
					              + (int32_t)ns * cfg->aim_ahead;
					t_leg       = now;
					t_last_move = now;
					best_err    = (ns > 0) ? target - pos
					                       : pos - target;
					t_progress  = now;
					drift_ref   = nt;
					retg_log(now, nt, (int16_t)change,
					         EM_RETG_FORMAL);
					/* A mid-leg re-aim as big as the
					 * opening threshold is the storm the
					 * leg-start lockout watches for: the
					 * body re-framing again and again
					 * (2.12.7 dump: +-1100 swings between
					 * 392-count bookends).  Re-arm the
					 * window so the next opinions wait
					 * out this commit too. */
						if (cfg->bigcmd_threshold
						    && change >= cfg->bigcmd_threshold) {
							lockout_until = now + cfg->lockout_ms;
							lockout_mid   = 1;
						}
					/* A re-aim that arrives while the
					 * mechanism is measured-stalled hands
					 * the start kick back: at rest at a
					 * stop it has not crossed is exactly
					 * the state the kick exists for. */
					if (pos - pos_ctl <= cfg->noise
					    && pos_ctl - pos <= cfg->noise) {
						moved_ever = 0;
					}

					/* The integral is NOT cleared here.
					 * A body re-issuing targets every
					 * 16 ms is exactly the case the
					 * stock's never-reset accumulator
					 * serves (servo.md a measurement run): a mechanism
					 * that will not break loose keeps
					 * accumulating force across the whole
					 * burst instead of starting from the
					 * floor each time. */

					/* Through the brake only if this is a
					 * real slam -- still moving quickly
					 * the other way.  Doing it on every
					 * sign change costs 362 counts of
					 * overrun, measured twice, and most
					 * sign changes here are small
					 * corrections at walking pace. */
					if (reversed
					    && (v_meas > cfg->reverse_brake_above
					        || v_meas < -cfg->reverse_brake_above)
					    && cfg->reverse_brake_ms) {
						holding = 1;
						t_hold  = now;
						if (!cfg->dry) {
							motor_drive(0);
							motor_brake();
						}
					}
				}
			}
		}

		if (holding) {
			/* A deliberate stop, not a stall.  Braked until the speed
			 * is back under reverse_brake_above, measured at the
			 * control rate, or until reverse_brake_ms runs out. */
			t_last_move = now;
			if ((uint32_t)(now - t_ctl) >= SERVO_STEP_MS) {
				v_meas  = (pos - pos_ctl) * 1000
				          / (int32_t)(now - t_ctl);
				t_ctl   = now;
				pos_ctl = pos;
			}
			if ((v_meas <= cfg->reverse_brake_above
			     && v_meas >= -cfg->reverse_brake_above)
			    || (uint32_t)(now - t_hold) >= cfg->reverse_brake_ms) {
				holding = 0;
				t_ctl   = now;
				pos_ctl = pos;
			}
		}

		/* Waiting for the mechanism to finish turning around.  The
		 * baseline follows it while it coasts, so when it does turn
		 * the guard is armed from the furthest point reached, and the
		 * coast itself never reads as travelling the wrong way.
		 *
		 * Bounded by stall_ms: past that it is not coasting, it is
		 * stuck or the feedback is inverted, and the ordinary guards
		 * should get their chance to say so. */
		if (rebase) {
			int32_t moved = (leg_sign > 0) ? pos - leg_start
			                               : leg_start - pos;

			if (moved > cfg->noise
			    || (uint32_t)(now - t_rebase) >= cfg->stall_ms) {
				rebase = 0;
			} else {
				leg_start = pos;
			}
		}

		/* At a travel end and past it: done -- see cfg->ends_settle. */
		if (cfg->ends_settle
		    && ((target >= cfg->end_hi && pos >= target)
		        || (target <= cfg->end_lo && pos <= target))) {
			out->outcome = SERVO_OK;
			break;
		}

		/* --- the body may call the whole thing off ---------------- */
		if (cfg->abort && cfg->abort()) {
			out->outcome = SERVO_ABORTED;
			break;
		}

		/* arrived -- IN POSITION AND SLOW ENOUGH TO STAY THERE.
		 *
		 * The speed test is not a refinement.  Without it the servo
		 * declares success the instant it crosses into tolerance,
		 * however fast it is going, and the brake then carries it
		 * thirty times its speed further: measured on hardware at
		 * 78-87 counts past a 200-count move.  In position is not
		 * arrived. */
		/* Arrived -- in position AND slow enough that the coast cannot
		 * carry it back out, for `arrive_steps` control steps running.
		 * The dwell is counted in CONTROL STEPS, not iterations:
		 * v_meas only changes when the control step recomputes it, so
		 * counting every pass round the loop would satisfy any dwell
		 * within a millisecond and prove nothing. */
		if (servo_settled(cfg, aim - pos, v_meas)) {
			if (n_still >= cfg->arrive_steps) {
				out->outcome = SERVO_OK;
				break;
			}
		} else {
			n_still = 0;
		}

		/* gone far past it -- the feedback is wrong, not the move */
		if ((leg_sign > 0 && pos > target + RUNAWAY_MARGIN)
		    || (leg_sign < 0 && pos < target - RUNAWAY_MARGIN)) {
			out->outcome = SERVO_RUNAWAY;
			break;
		}

		/* Moving away from where it was asked to go: inverted feedback.
		 * Measured from the leg start, so a corrected overshoot -- which
		 * is past the TARGET, not behind the START -- does not trip it. */
		if (!rebase
		    && ((leg_sign > 0 && pos < leg_start - WRONG_WAY_MARGIN)
		        || (leg_sign < 0 && pos > leg_start + WRONG_WAY_MARGIN))) {
			out->outcome = SERVO_WRONG_WAY;
			break;
		}

		/* The deadline, scaled by churn: every formal re-aim resets
		 * t_leg, so a body re-aiming every ~32 ms would otherwise
		 * keep one leg alive far past timeout_ms.  Once it has
		 * re-aimed churn_retargets times, the leg owes completion
		 * within churn_timeout_ms of its last re-aim -- the body
		 * sends its next target 20-90 ms later anyway. */
		if ((uint32_t)(now - t_leg) >=
		    (n_retarget >= cfg->churn_retargets
		         ? cfg->churn_timeout_ms
		         : cfg->timeout_ms)) {
			out->outcome = SERVO_TIMEOUT;
			break;
		}
		if (cfg->total_ms && (uint32_t)(now - t0) >= cfg->total_ms) {
			out->outcome = SERVO_TIMEOUT;
			break;
		}

		/* Dead still for stall_ms.  This has to outlast the integral's
		 * climb through the breakaway band -- sitting still while the
		 * duty rises is what starting looks like, not what failing
		 * looks like. */
		if ((uint32_t)(now - t_last_move) >= cfg->stall_ms) {
			int32_t err = target - pos;

			if (err < 0) {
				err = -err;
			}
			/* Stopped, but near enough.  See settle_counts: the
			 * mechanism has a resolution and running out of ways
			 * to get closer than it is not a failure. */
			out->outcome = (cfg->settle_counts
			                && err <= cfg->settle_counts)
			               ? SERVO_OK : SERVO_STALL;
			break;
		}

		/* NO PROGRESS for progress_ms -- the watermark's own verdict.
		 * It cannot be fooled by noise-band jitter, only by real
		 * approach, so reaching here means the mechanism has been
		 * fighting something for the whole window: landed near
		 * enough (settle_counts) or genuinely stuck.  0 disables. */
		if (cfg->progress_ms
		    && (uint32_t)(now - t_progress) >= cfg->progress_ms) {
			int32_t err = target - pos;
			if (err < 0) {
				err = -err;
			}
			out->outcome = (cfg->settle_counts
			                && err <= cfg->settle_counts)
			               ? SERVO_OK : SERVO_STALL;
			break;
		}

		/* --- THE CONTROL STEP, at a fixed rate -------------------- */
		if (!holding && (uint32_t)(now - t_ctl) >= SERVO_STEP_MS) {
			int32_t dt = (int32_t)(now - t_ctl);
			int32_t err = aim - pos;
			int32_t v_target, v_ff, ev, mag, want;

			/* counts/s, from this step's own interval rather than
			 * the nominal one -- the loop is polled, not timed, so
			 * dt is 5 or 6 ms and using 5 regardless would bias
			 * every velocity by up to a fifth. */
			v_meas = (pos - pos_ctl) * 1000 / dt;

			/* Measured motion: the control step's own displacement
			 * clear of the noise band.  A velocity threshold reads
			 * the same displacement, but its 4-counts-per-step form
			 * sits at ~2.5 sigma of the differenced noise and fires
			 * on standstill within a few steps. */
			if (!moved_ever
			    && (pos - pos_ctl > cfg->noise
			        || pos_ctl - pos > cfg->noise)) {
				moved_ever = 1;
			}

			v_target = clamp32(err * 1000 / (int32_t)cfg->stop_ms,
			                   -cfg->v_cruise, cfg->v_cruise);
			ev = v_target - v_meas;

			/* The drive that PRODUCES this speed, not the one that
			 * would hold it: u = (v + tau * dv/dt) / k.  See
			 * servo.h -- without the second term the mechanism
			 * lags the profile by tau and arrives long, in
			 * proportion to the distance. */
			v_ff = v_target
			       + (int32_t)cfg->tau_ms
			         * (!moved_ever ? v_target
			                        : (v_target - v_prev))
			       / dt;
			/* THE KICK HOLDS ACROSS THE STALL.  While the mechanism
			 * has never reached measured motion the acceleration
			 * term keeps its step-1 value instead of vanishing after
			 * one step -- the one-step kick collapsed onto the
			 * breakaway band while the boost climbed 2.4 duty/ms
			 * (A7C2 trail 2026-12-26: legs motionless 72 ms at duty
			 * 409..1280).  It is a HOLD, not an add: step 1 stays
			 * exactly what today ships (an add doubled the first-step
			 * duty -- sim: free 44-count move 51 -> 96 ms, overshoot
			 * x3), and measured motion hands the drive straight back
			 * to this law. */
			v_prev = v_target;

			/* The climbing floor.  "Keeping up" is half the
			 * commanded speed: that catches a mechanism that is
			 * stuck AND one that is merely crawling, and it
			 * cannot be satisfied by encoder noise. */
			want = v_target < 0 ? -v_target : v_target;
			if (want > 0
			    && (v_meas < 0 ? -v_meas : v_meas) * 2 < want) {
				boost += cfg->boost_up;
				if (boost > (int32_t)cfg->boost_max) {
					boost = cfg->boost_max;
				}
			} else if (boost > 0) {
				boost -= cfg->boost_down;
				if (boost < 0) {
					boost = 0;
				}
			}

			duty = v_ff / (int32_t)cfg->ff_div
			       + ev / (int32_t)cfg->kp_div;
			if (v_target > 0) {
				duty += (int32_t)cfg->ff_offset + boost;
			} else if (v_target < 0) {
				duty -= (int32_t)cfg->ff_offset + boost;
			}

			duty = clamp32(duty, -(int32_t)cfg->duty_max,
			               (int32_t)cfg->duty_max);
			mag = duty < 0 ? -duty : duty;
			if (mag < (int32_t)cfg->duty_floor) {
				/* The dead zone.  Below the floor the mechanism
				 * draws current without moving,
				 * so the output may not sit there -- but which
				 * way to leave depends on what it was trying to
				 * do.  Still asked to travel: go to the floor,
				 * or a short move would never start at all.
				 * Trying to slow down, or already there: zero,
				 * so the floor cannot push it onward. */
				int32_t speed = v_meas < 0 ? -v_meas : v_meas;

				if (((v_target > 0 && err > cfg->tolerance)
				     || (v_target < 0 && err < -cfg->tolerance))
				    && speed < want) {
					duty = (v_target > 0)
					       ? (int32_t)cfg->duty_floor
					       : -(int32_t)cfg->duty_floor;
					mag  = cfg->duty_floor;
				} else {
					duty = 0;
					mag  = 0;
				}
			}
			if (mag > (int32_t)out->duty_peak) {
				out->duty_peak = (uint16_t)mag;
			}

			if (!cfg->dry) {
				motor_drive((int16_t)duty);
			}
			if (servo_settled(cfg, aim - pos, v_meas)) {
				if (n_still < 255) {
					n_still++;
				}
			} else {
				n_still = 0;
			}

			t_ctl   = now;
			pos_ctl = pos;
		}

		if (cfg->pump) {
			cfg->pump(pos);
		}
	}

	if (!cfg->dry) {
		/* Brake, do not release.  Releasing floats the bridge and the
		 * mechanism coasts; braked, it holds below the
		 * rate at which it falls under its own weight.  Only a move
		 * that asks for it (end_release) is left floating. */
		motor_drive(0);
		if (cfg->end_release) {
			motor_release();
		} else {
			motor_brake();
		}
	}

	s_v_exit     = v_meas;
	s_t_exit     = millis();
	s_exit_valid = 1;

	out->end        = abs_encoder_track();
	{
		int32_t past = (leg_sign > 0) ? out->end - target
		                              : target - out->end;

		if (past > out->peak_overshoot) {
			out->peak_overshoot = past;
		}
	}

	if (cfg->pump) {
		cfg->pump(out->end);
	}
	out->duty_first = duty_first;
	out->best_err   = best_err;
	out->n_promote  = n_promote;
	out->absorbed   = n_absorbed;
	out->ms         = (uint16_t)(millis() - t0);
}
