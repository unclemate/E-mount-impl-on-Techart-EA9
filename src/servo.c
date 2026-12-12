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
#define SERVO_TRACE_MS 16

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

void servo_move_rel(int32_t delta, const struct servo_cfg *cfg,
                    struct servo_result *out)
{
	int32_t  start  = abs_encoder_track();
	int32_t  target = start + delta;
	/* Where the controller actually steers, which is a little beyond the
	 * target so that stopping at the near edge of the arrival band leaves
	 * it ON the target.  See cfg->aim_ahead. */
	int32_t  aim;
	int      hys_armed = 0;    /* downward leg still steering for the
	                           * hys_final turnaround point */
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
	int32_t  duty    = 0;
	int32_t  boost   = 0;      /* the climbing floor; see servo.h */
	uint8_t  n_still = 0;      /* consecutive steps meeting the arrival test */

	/* THE STOCK VELOCITY LOOP'S ACCUMULATOR (FUN_00008bfc's param_1[13])
	 * and its last two velocity errors -- per-leg, like everything else. */
	int32_t  u_pid  = 0;
	int32_t  u_ve1  = 0;
	int32_t  u_ve2  = 0;
	int32_t  v_actf = 0;       /* EMA of the per-step travel */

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

	aim = target + cfg->aim_abs;
	if (cfg->hys_final && leg_sign < 0) {
		/* Downward leg: steer PAST the target first so the landing
		 * always happens travelling up -- see cfg->hys_final. */
		aim       = target - cfg->hys_final;
		hys_armed = 1;
	}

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

		if (pos > last + cfg->noise || pos < last - cfg->noise) {
			if (!duty_first && duty) {
				duty_first = (uint16_t)(duty < 0 ? -duty : duty);
			}
			last        = pos;
			t_last_move = now;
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

		/* Reached the turnaround point: re-aim at the real target.  The
		 * return leg then lands travelling up, every time. */
		if (hys_armed && pos <= aim) {
			aim       = target;
			hys_armed = 0;
			n_still   = 0;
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
					              + cfg->aim_abs;
					hys_armed   = 0;
					if (cfg->hys_final && leg_sign < 0) {
						aim       = target
						            - cfg->hys_final;
						hys_armed = 1;
					}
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
					              + cfg->aim_abs;
					hys_armed   = 0;
					if (cfg->hys_final && leg_sign < 0) {
						aim       = target
						            - cfg->hys_final;
						hys_armed = 1;
					}
					t_leg       = now;
					t_last_move = now;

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
				/* THE CREEP CHECK.  The trail (diag run 0x16000)
				 * measured 0..174 counts of drift within 150 ms
				 * of a landed move, brake on: the body's AF loop
				 * corrects against the drifted position and
				 * ping-pongs, shot to shot.  So before declaring
				 * OK, brake and verify: any real movement over
				 * the noise band reopens the leg and the servo
				 * re-lands -- which is the stock's many-small-
				 * moves convergence, seen from the body. */
				if (!cfg->dry) {
					motor_drive(0);
					motor_brake();
				}
				{
					int32_t pre = pos;
					uint32_t t_ver = now;

					do {
						pos = abs_encoder_track();
						now = millis();
					} while ((uint32_t)(now - t_ver) < 30u);

					if (pos > pre + cfg->noise
					    || pos < pre - cfg->noise) {
						t_last_move = now;
						n_still     = 0;
						v_meas      = 0;
						pos_ctl     = pos;
						continue;
					}
				}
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

		if ((uint32_t)(now - t_leg) >= cfg->timeout_ms) {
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

		/* --- THE CONTROL STEP, at a fixed rate -------------------- */
		if (!holding && (uint32_t)(now - t_ctl) >= SERVO_STEP_MS) {
			int32_t dt = (int32_t)(now - t_ctl);
			int32_t err = aim - pos;
			int32_t v_target, mag, want;

			/* counts/s, from this step's own interval rather than
			 * the nominal one -- the loop is polled, not timed, so
			 * dt is 5 or 6 ms and using 5 regardless would bias
			 * every velocity by up to a fifth. */
			v_meas = (pos - pos_ctl) * 1000 / dt;

			v_target = clamp32(err * 1000 / (int32_t)cfg->stop_ms,
			                   -cfg->v_cruise, cfg->v_cruise);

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

			if (cfg->pid_ki) {
			/* THE STOCK INNER LOOP -- stock EA9 1.8.0 FUN_00008fc8
			 * + FUN_00008bfc, with the real constants read out of
			 * the stock image's .data at 0x9E94 (Kp 500, Ki 150,
			 * Kd 300, duty ceiling 1280, floor 200).
			 *
			 * The staircase is a SPEED COMMAND, not a duty: rungs
			 * 50/100/250 are counts per stock tick, the stock tick
			 * being 10 ms (the 800 top rung matches the measured
			 * 25 counts/ms cruise).  The velocity error -- command
			 * minus the position actually covered this control
			 * step -- feeds a VELOCITY-FORM PID whose output is an
			 * accumulator: duty RAMPS, it does not jump.  That ramp
			 * is what breaks stiction quickly and then cruises, and
			 * it is the architecture the direct staircase lacked.
			 *
			 * Our control step is SERVO_STEP_MS (5 ms), half the
			 * stock's tick, so the rung values are halved into
			 * counts-per-our-tick and the increments divided by 2
			 * -- the same ramp rate as the stock's per 10 ms. */
				int32_t a = err < 0 ? -err : err;
				int32_t v_cmd;
				int32_t v_act;
				int32_t v_err;
				int32_t dv;
				int32_t dd;
				int32_t inc;

				if (a < 100) {
					v_cmd = a / 2;
				} else if (a < 300) {
					v_cmd = 50;
				} else if (a < 600) {
					v_cmd = 100;
				} else {
					v_cmd = 250;
				}
				if (err < 0) {
					v_cmd = -v_cmd;
				}
				/* the rungs are counts per the stock's 10 ms
				 * tick; v_act below is counts per OUR 5 ms
				 * step.  Convert the command to the same
				 * per-step scale or the PID reads the error
				 * half as large as it is and never saturates
				 * (the 1e2c7a duty-ceiling mystery). */
				v_cmd = v_cmd * SERVO_STEP_MS / 10;

				/* actual travel this step, in counts/step --
				 * the same scale as v_cmd above.  The
				 * (pos - pos_ctl)*1000/dt form reads 3-5x
				 * high when the poll jitter shrinks dt, and
				 * the integral then settles the duty at a
				 * crawl (trail 54f702: duty never left
				 * -768).  No division, no noise.  A single
				 * step's travel is 0-5 counts at crawl, so
				 * the raw delta is mostly quantisation; the
				 * EMA (time constant ~20 ms, the stock's
				 * frame clock) is what the gains expect. */
				v_act = pos - pos_ctl;
				v_actf += (v_act - v_actf) / 4;
				v_err = v_cmd - v_actf;

				dv  = v_err - u_ve1;
				dd  = v_err - 2 * u_ve1 + u_ve2;
				inc = cfg->pid_kp * dv + cfg->pid_ki * v_err
				      + cfg->pid_kd * dd;
				u_pid += inc / 2;
				u_ve2 = u_ve1;
				u_ve1 = v_err;

				/* the stock's two clamps: never below the floor
				 * while nonzero, never past the ceiling */
				if (0 < u_pid && u_pid < cfg->pid_dfloor) {
					u_pid = cfg->pid_dfloor;
				}
				if (-cfg->pid_dfloor < u_pid && u_pid < 0) {
					u_pid = -cfg->pid_dfloor;
				}
				u_pid = clamp32(u_pid, -(int32_t)cfg->duty_max,
				                (int32_t)cfg->duty_max);
				duty = u_pid;
			} else {
				/* THE DIRECT STAIRCASE -- the pre-recovery
				 * fallback, what the host tests were tuned
				 * against.  Rungs scaled by stair_scale,
				 * damped by kv_div.  Selected by pid_ki == 0. */
				int32_t a = err < 0 ? -err : err;
				int32_t sc = (int32_t)cfg->stair_scale;
				int32_t s2;

				if (a < 100) {
					s2 = a / 2;
				} else if (a < 300) {
					s2 = 50;
				} else if (a < 600) {
					s2 = 100;
				} else {
					s2 = 250;
				}
				s2 = s2 * sc / 100;
				duty = (err < 0 ? -s2 : s2)
				       - (cfg->kv_div > 0
				          ? v_meas / (int32_t)cfg->kv_div : 0);
			}

			if (v_target > 0) {
				duty += boost;
			} else if (v_target < 0) {
				duty -= boost;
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

			/* The per-step trace: alternating (duty, v_meas),
			 * signed.  This is what tells an oscillating duty
			 * (peak looks healthy, average collapsed) apart from
			 * a saturated duty the mechanism cannot follow. */
			if (out->trace_n < SERVO_TRACE_N
			    && (out->trace_n == 0
			        || (uint32_t)(now - t_trace) >= SERVO_TRACE_MS)) {
				uint8_t idx = out->trace_n;

				t_trace = now;
				out->trace[idx] =
				        (idx & 1) ? (uint16_t)v_meas
				                  : (uint16_t)duty;
				out->trace_n = (uint8_t)(idx + 1);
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

		/* A CUT LEG CARRIES MOMENTUM.  The trail measured 60..445 counts
		 * of drift within 150 ms of an aborted move (the body's Scan/
		 * Drive/Stop takeover), and the body corrects against the
		 * drifted position -- that feedback is the shot-to-shot front/
		 * back alternation.  So an aborted leg does not let go: it
		 * holds the stopped position actively until the creep dies or
		 * the body asks for something new. */
		/* A CUT LEG CARRIES MOMENTUM.  The trail measured 60..445 counts
		 * of drift within 150 ms of an aborted move (the body's Scan/
		 * Drive/Stop takeover), and the body corrects against the
		 * drifted position -- that feedback is the shot-to-shot front/
		 * back alternation.  The fixed 120 ms hold was NOT enough on
		 * the 35 mm's heavy front group: the trail still showed 413
		 * counts of drift in the relax window after it.  So: hold,
		 * answering the body through the pump hook the whole time (the
		 * old 120 ms bound existed only because the hold blocked the
		 * frame replies -- pumping removes that), until the mechanism
		 * has stood still for 60 ms.  Bounded at 600 ms so a dead
		 * encoder or a fight with the spring cannot hang the leg. */
		if (out->outcome == SERVO_ABORTED) {
			int32_t  ref  = abs_encoder_track();
			uint32_t t_h  = millis();
			uint32_t t_mv = t_h;
			/* TOTAL SETTLE BUDGET.  A stalled mechanism whose
			 * deviation stays past the noise band refreshes t_mv
			 * forever (the review's finding), so every loop here
			 * answers to one deadline, not only to its own
			 * stillness test -- full duty into a stall cannot
			 * outlast this. */
			uint32_t t_settle = t_h;

			while ((uint32_t)(millis() - t_h) < 600u
			       && (uint32_t)(millis() - t_mv) < 60u
			       && (uint32_t)(millis() - t_settle) < 1500u) {
				int32_t p = abs_encoder_track();

				if (p > ref + cfg->noise
				    || p < ref - cfg->noise) {
					t_mv = millis();   /* still moving */
				}
				if (cfg->pump) {
					cfg->pump(p);
				}
				/* ~10 counts of error per duty unit, capped at
				 * the move's own duty_max.  ref stays FIXED:
				 * chasing the position would zero the effort
				 * exactly while the momentum is running. */
				{
					int32_t u = (ref - p) * 10;

					u = clamp32(u, -(int32_t)cfg->duty_max,
					            (int32_t)cfg->duty_max);
					motor_drive((int16_t)u);
				}
			}
			motor_drive(0);
			if (!cfg->end_release) {
				motor_brake();
			}
			/* THE ABORT CREEP CHECK -- the OK path's, adapted.
			 * The trail (e84b80) showed the hold above exiting
			 * "still" and the mechanism then creeping ~300 counts
			 * before the next command: released from the P-hold
			 * the mechanism seeks its own resting point.  So
			 * verify, and if it moved beyond the noise band, hold
			 * again from the NEW position -- up to 4 rounds, each
			 * ending in 60 ms of stillness. */
			{
				uint8_t round;

				for (round = 0; round < 4; round++) {
					int32_t  pre = abs_encoder_track();
					uint32_t t_ver = millis();
					int32_t  q;
					uint32_t now2;

					do {
						q = abs_encoder_track();
						if (cfg->pump) {
							cfg->pump(q);
						}
						now2 = millis();
					} while ((uint32_t)(now2 - t_ver) < 30u);

					if (q <= pre + cfg->noise
					    && q >= pre - cfg->noise) {
						break;
					}
					ref  = q;
					t_h  = millis();
					t_mv = t_h;
					while ((uint32_t)(millis() - t_h) < 600u
					       && (uint32_t)(millis() - t_mv)
					          < 60u
					       && (uint32_t)(millis() - t_settle)
					          < 1500u) {
						int32_t p = abs_encoder_track();

						if (p > ref + cfg->noise
						    || p < ref - cfg->noise) {
							t_mv = millis();
						}
						if (cfg->pump) {
							cfg->pump(p);
						}
						{
							int32_t u = (ref - p) * 10;

							u = clamp32(u,
							    -(int32_t)cfg->duty_max,
							    (int32_t)cfg->duty_max);
							motor_drive((int16_t)u);
						}
					}
					motor_drive(0);
					if (!cfg->end_release) {
						motor_brake();
					}
				}
			}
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
	out->ms         = (uint16_t)(millis() - t0);
}
