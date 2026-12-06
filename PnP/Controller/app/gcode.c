#include "gcode.h"
#include "adc.h"
#include "arc.h"
#include "board.h"
#include "boot.h"
#include "buttons.h"
#include "capture.h"
#include "clock.h"
#include "console.h"
#include "home.h"
#include "jog.h"
#include "motion.h"
#include "probe.h"
#include "pwm.h"
#include "settings.h"
#include "stepgen.h"
#include "tmc.h"
#include "trigger.h"
#include "usb.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_WORDS	24

// What a port is waiting on before it can answer "ok"
#define WAIT_NONE		0
#define WAIT_MOVE		1	// G0/G1/G2/G3 that didn't fit in the step queues yet
#define WAIT_IDLE		2	// M400
#define WAIT_DWELL		3	// G4: motion done, then a timed wait
#define WAIT_HOME		4	// G28: motion done, then home (home.c), axes that cannot home are zeroed
#define WAIT_DISABLE	5	// M18/M84: motion done, then drivers off
#define WAIT_COIL		6	// M106/M107: motion done, then the PWM output
#define WAIT_PROBE		7	// G38.2 / G38.3: motion done, then the vacuum probe (probe.c)

typedef struct {
	uint8_t wait;
	float target[MOTION_AXES];
	uint8_t mask;
	float feed;
	float exit;				// G1 E: exit speed, mm/s, 0 = none
	bool arc;				// the move is a G2 / G3: target X Y, centre at start + (arc_i, arc_j)
	bool arc_ccw;
	float arc_i, arc_j;
	bool idle_seen;			// G4: motion finished, dwell timer running. G28: homing started
	uint32_t dwell_start, dwell_ms;
	uint8_t coil_ch;		// M106/M107 waiting for motion to finish
	ProbeConfig probe;		// G38.x: defaults + the words given
	float probe_z;
	bool probe_g382;		// reaching the target is an error
	float coil_duty;		// 0-1, COIL_PROFILE = on with the channel's strike / hold profile
	int32_t last_line;		// Marlin style line numbers (N..)
	CaptureList caps;		// M240: for the next G0 / G1 / G2 / G3
	bool relative;			// G91. Per port: a terminal's G91 mustn't turn a host's moves relative
	float modal_feed;		// mm/s, set with F (mm/min like Marlin), 0 = FEED_DEFAULT
} gcode_port;

typedef struct {
	char letter;
	bool has_value;
	float value;
} gcode_word;

#define COIL_PROFILE	-1.0f
#define FEED_DEFAULT	50.0f	// mm/s until a port sends F

static gcode_port gp[CON_PORTS];
static bool halted = false;		// after M112 or a step generator fault, until M999

void GcodeReset(uint8_t p) {
	gcode_port *g = &gp[p];

	g->wait = WAIT_NONE;
	g->last_line = 0;
	g->relative = false;
	g->modal_feed = 0;
	CaptureClear(&g->caps);
}

static void ClearCaptures() {
	uint8_t q;
	for (q = 0; q < CON_PORTS; q++) CaptureClear(&gp[q].caps);
}

static void Ok() {
	printf("ok\n");
}

// Split "G1 X10 Y-2.5 F3000" (or "G1X10Y-2.5F3000") into letter/value pairs
static uint8_t Words(const char *s, gcode_word *w) {
	uint8_t n = 0, k;
	char num[24], *end;

	while (*s && n < MAX_WORDS) {
		if (*s >= 'A' && *s <= 'Z') {
			w[n].letter = *s++;
			// Plain decimals only: strtof would read "X1E5" as X = 100000, and E is a word (G1 E)
			while (*s == ' ' || *s == '\t') s++;
			k = 0;
			while (k < sizeof(num) - 1 && (*s == '-' || *s == '+' || *s == '.' || (*s >= '0' && *s <= '9'))) num[k++] = *s++;
			num[k] = '\0';
			w[n].value = strtof(num, &end);
			w[n].has_value = k > 0 && end != num;
			n++;
		} else {
			s++;
		}
	}
	return n;
}

// Axis index for a G-code letter, Marlin's I J K = A B C. -1 if not an axis
static int8_t Axis(char c) {
	uint8_t i;
	if (c == 'I') c = 'A';
	else if (c == 'J') c = 'B';
	else if (c == 'K') c = 'C';
	for (i = 0; i < MOTION_AXES; i++) {
		if (motion_axes[i].name == c) return i;
	}
	return -1;
}

static bool CheckHalt() {
	if (!halted && (!StepRunning() || StepFault() != STEP_OK)) halted = true;
	if (halted) printf("Error:Stopped, send M999 to resume\n");
	return halted;
}

// ---- running commands ----

// Drivers on, but only if every TMC2209 still has its settings and no fault (one that lost
// power is back at full current)
static bool Enable() {
	if (BoardStepperEnabled()) return true;
	if (!TmcReady()) {
		printf("Error:Drivers not ready, steppers stay off\n");
		return false;
	}
	BoardStepperEnable(true);
	return true;
}

static void TryMove(uint8_t p) {
	gcode_port *g = &gp[p];
	bool caps = CapturePending(&g->caps);
	MotionArcInfo arc;
	uint8_t res;

	if (g->arc && caps) res = CaptureArc(p, &g->caps, g->target[0], g->target[1], g->arc_i, g->arc_j, g->arc_ccw, g->feed, g->exit, &arc);
	else if (g->arc) res = MotionArc(g->target[0], g->target[1], g->arc_i, g->arc_j, g->arc_ccw, g->feed, g->exit, &arc);
	else if (caps) res = CaptureMove(p, &g->caps, g->target, g->mask, g->feed, g->exit);
	else res = MotionMoveExit(g->target, g->mask, g->feed, g->exit);

	if (res == MOTION_BUSY) return; // queue full, try again next time round
	g->wait = WAIT_NONE;
	CaptureClear(&g->caps); // they were for this move, whatever happened to it
	if (g->arc && res == MOTION_OK) {
		printf("echo:Arc r:%.3f %.1fdeg %.2fmm limit:%.1fmm/s in:%.1fmm/s\n", (double)arc.r, (double)arc.sweep, (double)arc.len, (double)arc.limit, (double)arc.entry);
	} else if (g->arc && res == MOTION_BAD) {
		printf("Error:G%d: %s, move not made\n", g->arc_ccw ? 3 : 2, ArcWhy());
		Ok();
		return;
	}
	if (res == MOTION_CHECK) printf("Error:M240: %s, move not made\n", CaptureWhy());
	else if (res == MOTION_NOMOVE && caps) printf("Error:M240: the move goes nowhere, captures dropped\n");
	else if (res == MOTION_BAD) printf("Error:Bad move\n");
	else if (res == MOTION_JOG) printf("Error:Jog mode (Xbox controller) has the axes, move ignored\n");
	else if (res == MOTION_FAULT) {
		halted = true;
		printf("Error:Stopped, send M999 to resume\n");
	}
	Ok();
}

// A fault or M112 stops the step generator with the queues still full: they never play out, so
// MotionIdle() stays false until M999 and anything waiting for it would hold its "ok" forever (and
// with it every line after it). Home / probe, once started, see the fault and finish themselves.
static bool StopWait(gcode_port *g) {
	if (StepRunning()) return false;
	switch (g->wait) {
		case WAIT_IDLE:
		case WAIT_DWELL:
		case WAIT_COIL:
		case WAIT_DISABLE:
			return true;
		case WAIT_HOME:
		case WAIT_PROBE:
			return !g->idle_seen;
	}
	return false;
}

void GcodeResume(uint8_t p) {
	gcode_port *g = &gp[p];
	uint8_t i;

	if (StopWait(g)) {
		// M18 / M84 still gets what it asked for, drivers off. So does M107 / M106 S0: a valve or
		// pump has to be switchable off while stopped, M999 is refused while a driver fault stays
		if (g->wait == WAIT_DISABLE) {
			BoardStepperEnable(false);
		} else if (g->wait == WAIT_COIL && g->coil_duty == 0) {
			PwmSet(g->coil_ch, 0);
		} else {
			halted = true;
			printf("Error:Stopped, send M999 to resume\n");
		}
		g->wait = WAIT_NONE;
		Ok();
		return;
	}

	switch (g->wait) {
		case WAIT_MOVE:
			TryMove(p);
			break;
		case WAIT_IDLE:
			if (MotionIdle()) {
				g->wait = WAIT_NONE;
				Ok();
			}
			break;
		case WAIT_DWELL:
			if (!g->idle_seen) {
				if (!MotionIdle()) break;
				g->idle_seen = true;
				g->dwell_start = Millis();
			}
			if (Millis() - g->dwell_start >= g->dwell_ms) {
				g->wait = WAIT_NONE;
				Ok();
			}
			break;
		case WAIT_HOME: {
			uint8_t res, hm;
			if (!g->idle_seen) {
				uint8_t zero = 0, bad = 0;
				if (!MotionIdle() || HomeBusy()) break;
				// Axes with no homing set up at all (no dir) just get zeroed, like before. One that is set
				// up but can't home right now (M914 0, its driver ignored, no switch) is an error: zeroing
				// it where it stands would be a silent wrong position
				hm = g->mask & HomeReadyMask();
				for (i = 0; i < MOTION_AXES; i++) {
					if (!((g->mask >> i) & 1) || ((hm >> i) & 1)) continue;
					if (home_axes[i].dir == 0) zero |= 1 << i;
					else bad |= 1 << i;
				}
				if (bad || JogActive()) {
					for (i = 0; i < MOTION_AXES; i++) {
						if ((bad >> i) & 1) printf("Error:G28: %c can't home (home set / M914 / ignored driver), nothing homed\n", motion_axes[i].name);
					}
					if (JogActive()) printf("Error:G28: jog mode (Xbox controller) has the axes, nothing homed\n");
					g->wait = WAIT_NONE;
					Ok();
					break;
				}
				res = hm ? HomeStart(hm) : HOME_OK;
				if (res == HOME_OK) {
					for (i = 0; i < MOTION_AXES; i++) {
						if ((zero >> i) & 1) MotionSetPosition(i, 0);
					}
				}
				if (res != HOME_OK || hm == 0) {
					if (res != HOME_OK) printf("Error:G28: %s\n", HomeError(res));
					g->wait = WAIT_NONE;
					Ok();
					break;
				}
				g->idle_seen = true;
			}
			if (HomeBusy()) break;
			if (HomeResult() != HOME_OK) printf("Error:G28: %s\n", HomeError(HomeResult()));
			g->wait = WAIT_NONE;
			Ok();
			break;
		}
		case WAIT_DISABLE:
			if (MotionIdle()) {
				BoardStepperEnable(false);
				g->wait = WAIT_NONE;
				Ok();
			}
			break;
		case WAIT_PROBE: {
			const char *code = g->probe_g382 ? "G38.2" : "G38.3";
			if (!g->idle_seen) {
				if (!MotionIdle() || HomeBusy()) break;
				if (ProbeStart(g->probe_z, &g->probe, g->probe_g382) != PROBE_OK) {
					printf("[PRB:E why:%s]\nError:%s: %s\n", ProbeWhy(), code, ProbeWhy());
					g->wait = WAIT_NONE;
					Ok();
					break;
				}
				g->idle_seen = true;
			}
			if (ProbeBusy()) break;
			printf("%s\n", ProbeReport());
			if (ProbeResult() == 'E') printf("Error:%s: %s\n", code, ProbeWhy());
			g->wait = WAIT_NONE;
			Ok();
			break;
		}
		case WAIT_COIL:
			if (!MotionIdle()) break;
			if (g->coil_duty == COIL_PROFILE) PwmOn(g->coil_ch);
			else PwmSet(g->coil_ch, g->coil_duty);
			g->wait = WAIT_NONE;
			Ok();
			break;
	}
}

bool GcodeBusy(uint8_t p) {
	return gp[p].wait != WAIT_NONE;
}

// ---- reports ----

static void ReportAxes(const char *code, float *v) {
	uint8_t i;
	printf("echo:  %s", code);
	for (i = 0; i < MOTION_AXES; i++) printf(" %c%.2f", motion_axes[i].name, (double)v[i]);
	printf("\n");
}

// First driver an axis moves, -1 = none
static int8_t FirstDriver(uint8_t ax) {
	uint8_t d;
	for (d = 0; d < MOTION_DRIVERS; d++) {
		if ((motion_axes[ax].drivers >> d) & 1) return d;
	}
	return -1;
}

static void ReportSettings(uint16_t which) {
	float v[MOTION_AXES];
	uint8_t i;

	if (which == 0 || which == 92) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = motion_axes[i].steps_per_mm;
		ReportAxes("M92", v);
	}
	if (which == 0 || which == 203) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = motion_axes[i].v_max;
		ReportAxes("M203", v);
	}
	if (which == 0 || which == 201) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = motion_axes[i].a_max;
		ReportAxes("M201", v);
	}
	if (which == 0 || which == 204) printf("echo:  M204 S%.2f\n", (double)motion_accel);
	if (which == 0 || which == 205) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = motion_axes[i].j_max;
		ReportAxes("M205", v);
	}
	if (which == 0 || which == 906) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = FirstDriver(i) < 0 ? 0 : tmc_config[FirstDriver(i)].run * 1000;
		ReportAxes("M906", v);
	}
	if (which == 0 || which == 914) {
		for (i = 0; i < MOTION_AXES; i++) v[i] = home_axes[i].sgthrs;
		ReportAxes("M914", v);
	}
	if (which == 0 || which == 241) printf("echo:  M241 W%u H%u S%.4f\n", trig_config.width_us, trig_config.active_high, (double)capture_slack);
	if (which == 0 || which == 790) {
		for (i = 0; i < PWM_CHANNELS; i++) {
			PwmProfile *pr = &pwm_profiles[i];
			printf("echo:  M790 P%u S%.0f T%u H%.0f\n", i, (double)(pr->strike * 100), pr->strike_ms, (double)(pr->hold * 100));
		}
	}
}

// M906 X<mA> ...: run current of every driver on the axis (Marlin units, RMS), or report.
// Hold stays at or under run. Written to the drivers straight away, so only while idle
static void TmcCurrentSetting(gcode_word *w, uint8_t n) {
	uint8_t k, d;
	int8_t ax;
	bool any = false;
	float a;

	for (k = 1; k < n; k++) {
		ax = Axis(w[k].letter);
		if (ax < 0 || !w[k].has_value) continue;
		a = w[k].value / 1000;
		if (a <= 0 || a > TMC_IRMS_MAX) {
			printf("Error:%c current must be > 0 and <= %.0f mA\n", w[k].letter, (double)(TMC_IRMS_MAX * 1000));
			continue;
		}
		if (!MotionIdle()) {
			printf("Error:Not while moving\n");
			return;
		}
		for (d = 0; d < MOTION_DRIVERS; d++) {
			if (!((motion_axes[ax].drivers >> d) & 1)) continue;
			tmc_config[d].run = a;
			if (tmc_config[d].hold > a) tmc_config[d].hold = a;
			if (TmcSetup(d) != TMC_OK) printf("Error:Driver %d didn't take it\n", d);
		}
		any = true;
	}
	if (!any) ReportSettings(906);
}

// M914 X<sgthrs> ...: StallGuard threshold for homing (Marlin's sensorless homing sensitivity), or report
static void StallSetting(gcode_word *w, uint8_t n) {
	uint8_t k;
	int8_t ax;
	bool any = false;

	for (k = 1; k < n; k++) {
		ax = Axis(w[k].letter);
		if (ax < 0 || !w[k].has_value) continue;
		if (w[k].value < 0 || w[k].value > 255) {
			printf("Error:%c must be 0 - 255\n", w[k].letter);
			continue;
		}
		home_axes[ax].sgthrs = (uint8_t)w[k].value;
		any = true;
	}
	if (!any) ReportSettings(914);
}

// M92 / M201 / M203 / M205: set the per axis value for every axis letter given, or report.
// M92 re-reads the positions from the step counts, so only with nothing queued or jogging
static void AxisSetting(uint8_t code, gcode_word *w, uint8_t n) {
	uint8_t k;
	int8_t ax;
	bool any = false;

	if (code == 92 && (!MotionIdle() || JogActive())) {
		for (k = 1; k < n; k++) {
			if (Axis(w[k].letter) >= 0 && w[k].has_value) {
				printf("Error:M92: not while moving\n");
				return;
			}
		}
	}
	for (k = 1; k < n; k++) {
		ax = Axis(w[k].letter);
		if (ax < 0 || !w[k].has_value) continue;
		if (w[k].value <= 0) {
			printf("Error:%c must be > 0\n", w[k].letter);
			continue;
		}
		if (code == 92) motion_axes[ax].steps_per_mm = w[k].value;
		else if (code == 203) motion_axes[ax].v_max = w[k].value;
		else if (code == 201) motion_axes[ax].a_max = w[k].value;
		else motion_axes[ax].j_max = w[k].value;
		any = true;
	}
	if (!any) ReportSettings(code);
	if (any && code == 92) MotionSync(); // positions are counted in steps, re-read them in the new units
}

// M790 P(ch) S(strike %) T(strike ms) H(hold %): strike / hold profile of a coil output, the
// words not given stay as they are. No P = report all. S0 T0 H0 = no profile (M106 S is a duty)
static void CoilProfile(gcode_word *w, uint8_t n) {
	PwmProfile pr;
	float ch = -1;
	uint8_t k;

	for (k = 1; k < n; k++) {
		if (w[k].letter != 'P') continue;
		if (!w[k].has_value) {
			printf("Error:P must be 0-%d\n", PWM_CHANNELS - 1);
			return;
		}
		ch = w[k].value;
	}
	if (ch < 0 && n == 1) {
		ReportSettings(790);
		return;
	}
	if (ch < 0) {
		printf("Error:P must be 0-%d\n", PWM_CHANNELS - 1);
		return;
	}
	if (ch >= PWM_CHANNELS) {
		printf("Error:P must be 0-%d\n", PWM_CHANNELS - 1);
		return;
	}
	pr = pwm_profiles[(uint8_t)ch];
	for (k = 1; k < n; k++) {
		if (!w[k].has_value) continue;
		if (w[k].letter == 'S') pr.strike = w[k].value / 100;
		if (w[k].letter == 'H') pr.hold = w[k].value / 100;
		if (w[k].letter == 'T') {
			if (w[k].value < 0 || w[k].value > 60000) {
				printf("Error:T is 0-60000 ms\n");
				return;
			}
			pr.strike_ms = (uint16_t)w[k].value;
		}
	}
	if (pr.strike < 0 || pr.strike > 1 || pr.hold < 0 || pr.hold > 1) {
		printf("Error:S and H are 0-100 %%\n");
		return;
	}
	pwm_profiles[(uint8_t)ch] = pr; // from the next M106
}

// M240 [P<cam>] D<mm> [D<mm> ...] | S<first> I<spacing> N<count> | R: captures at those distances along
// the next G0 / G1 / G2 / G3 (from its start, along its path, along the curve on an arc). No P = both cameras. Adds to what's pending; any
// error drops everything pending, so a host never runs a sweep with half its captures
static void CaptureCmd(gcode_port *g, gcode_word *w, uint8_t n) {
	uint8_t k, c, cams = (1 << TRIG_CAMS) - 1;
	float first = 0, step = 0;
	int32_t count = -1, i;
	bool ok = true, words = false;

	for (k = 1; k < n; k++) {
		if (w[k].letter == 'R') {
			CaptureClear(&g->caps);
			printf("echo:M240 captures cleared\n");
			return;
		}
		if (w[k].letter == 'P') {
			if (!w[k].has_value || w[k].value < 0 || w[k].value >= TRIG_CAMS) {
				printf("Error:M240: P must be 0-%d (no P = both)\n", TRIG_CAMS - 1);
				return;
			}
			cams = 1 << (uint8_t)w[k].value;
		}
	}
	for (k = 1; k < n && ok; k++) {
		if (!w[k].has_value) continue;
		switch (w[k].letter) {
			case 'D':
				ok = CaptureAdd(&g->caps, cams, w[k].value);
				words = true;
				break;
			case 'S': first = w[k].value; words = true; break;
			case 'I': step = w[k].value; words = true; break;
			case 'N': count = (int32_t)w[k].value; words = true; break;
		}
	}
	if (ok && count >= 0) {
		if (count > 1 && step <= 0) {
			printf("Error:M240: I (spacing) must be > 0 with N > 1, all pending captures dropped\n");
			CaptureClear(&g->caps);
			return;
		}
		for (i = 0; i < count && ok; i++) ok = CaptureAdd(&g->caps, cams, first + i * step);
	}
	if (!ok) {
		printf("Error:M240: distances must be >= 0, at most %d per camera per move, all pending captures dropped\n", CAP_MAX);
		CaptureClear(&g->caps);
		return;
	}
	if (!words) {
		printf("echo:M240 pending");
		for (c = 0; c < TRIG_CAMS; c++) printf(" P%u:%u", c, g->caps.n[c]);
		printf(", at least %" PRIu32 " us apart per camera\n", CaptureGapUs());
	}
}

// M241 W<us> H<0|1> S<mm>: trigger pulse width and active level, capture end slack, or report
static void TriggerSetting(gcode_word *w, uint8_t n) {
	TrigConfig c = trig_config;
	float slack = capture_slack;
	uint8_t k;

	if (n == 1) {
		ReportSettings(241);
		return;
	}
	for (k = 1; k < n; k++) {
		if (!w[k].has_value) continue;
		if (w[k].letter == 'W') {
			if (w[k].value < 2 || w[k].value > TRIG_WIDTH_MAX) {
				printf("Error:M241: W is 2-%d us\n", TRIG_WIDTH_MAX);
				return;
			}
			c.width_us = (uint16_t)w[k].value;
		}
		if (w[k].letter == 'H') {
			if (w[k].value != 0 && w[k].value != 1) {
				printf("Error:M241: H is 1 (pulse high) or 0 (pulse low)\n");
				return;
			}
			c.active_high = (uint8_t)w[k].value;
		}
		if (w[k].letter == 'S') {
			if (!(w[k].value >= 0 && w[k].value <= CAP_SLACK_MAX)) {
				printf("Error:M241: S (capture end slack) is 0-%.1f mm\n", (double)CAP_SLACK_MAX);
				return;
			}
			slack = w[k].value;
		}
	}
	// The pins can't change under a queued pulse; the slack only matters to moves still to come
	if ((c.width_us != trig_config.width_us || c.active_high != trig_config.active_high) && !TrigIdle()) {
		printf("Error:M241: W / H not while captures are queued\n");
		return;
	}
	capture_slack = slack;
	trig_config = c;
	TrigApply();
}

// Probe words onto c: F (mm/min) P S N A D R W V U T L H, Z = target. False on a bad value
static bool ProbeWords(ProbeConfig *c, gcode_word *w, uint8_t n, float *z, bool *has_z) {
	uint8_t k;
	float v;

	if (has_z) *has_z = false;
	for (k = 1; k < n; k++) {
		if (!w[k].has_value) continue;
		v = w[k].value;
		switch (w[k].letter) {
			case 'Z':
				if (z) *z = v;
				if (has_z) *has_z = true;
				break;
			case 'F': c->feed = v / 60; break;
			case 'P': c->ch = v < 0 || v > 255 ? 255 : (uint8_t)v; break;
			case 'S': c->drop = v; break;
			case 'N': c->need = v < 0 || v > 255 ? 0 : (uint8_t)v; break;
			case 'A': c->avg = v < 0 || v > 255 ? 0 : (uint8_t)v; break;
			case 'D': c->blank_ms = v < 0 || v > 60000 ? 0 : (uint16_t)v; break;
			case 'R': c->ref_ms = v < 0 || v > 60000 ? 0 : (uint16_t)v; break;
			case 'W': c->roll_ms = v < 0 || v > 60000 ? 60000 : (uint16_t)v; break;
			case 'V': c->min_vac = v; break;
			case 'U': c->rise = v; break;
			case 'T': c->timeout_ms = v < 0 ? 0 : v > 3600000 ? 3600000 : (uint32_t)v; break;
			case 'L': c->z_lo = v; break;
			case 'H': c->z_hi = v; break;
		}
	}
	return ProbeCheck(c);
}

static void ProbeDefaults(gcode_word *w, uint8_t n) {
	ProbeConfig c = probe_config;
	const ProbeConfig *p = &probe_config;

	if (n > 1) {
		if (!ProbeWords(&c, w, n, NULL, NULL)) {
			printf("Error:M821: %s, nothing changed\n", ProbeWhy());
			return;
		}
		probe_config = c;
	}
	printf("echo:  M821 F%.1f P%u S%.2f N%u A%u D%u R%u W%u V%.2f U%.2f T%" PRIu32 " L%.3f H%.3f\n", (double)(p->feed * 60), p->ch,
		(double)p->drop, p->need, p->avg, p->blank_ms, p->ref_ms, p->roll_ms, (double)p->min_vac, (double)p->rise, p->timeout_ms,
		(double)p->z_lo, (double)p->z_hi);
}

static void Pressure() {
	bool was = AdcRunning();
	uint32_t t;

	if (!was) {
		AdcStart();
		t = Millis();
		while (Millis() - t < 10);
	}
	printf("PRESS0:%.2f PRESS1:%.2f\n", (double)PressKpa(0), (double)PressKpa(1));
	if (!was) AdcStop();
}

// ---- line handling ----

static void Clean(char *s);

static bool LineNumber(uint8_t p, char *s) {
	gcode_port *g = &gp[p];
	char *star = strchr(s, '*');
	uint8_t cs = 0;
	char *c;
	int32_t n;

	char tmp[24];

	if (*s != 'N' && *s != 'n') {
		if (star) *star = '\0'; // checksum without a line number: ignore it
		return true;
	}
	n = strtol(s + 1, &c, 10);
	if (star == NULL) {
		printf("Error:No Checksum with line number, Last Line: %" PRId32 "\nResend: %" PRId32 "\nok\n", g->last_line, g->last_line + 1);
		return false;
	}
	for (c = s; c < star; c++) cs ^= (uint8_t)*c;
	if (cs != (uint8_t)atoi(star + 1)) {
		printf("Error:checksum mismatch, Last Line: %" PRId32 "\nResend: %" PRId32 "\nok\n", g->last_line, g->last_line + 1);
		return false;
	}
	*star = '\0';
	strncpy(tmp, s, sizeof(tmp) - 1);
	tmp[sizeof(tmp) - 1] = '\0';
	Clean(tmp);
	if (n != g->last_line + 1 && strstr(tmp, "M110") == NULL) {
		printf("Error:Line Number is not Last Line Number+1, Last Line: %" PRId32 "\nResend: %" PRId32 "\nok\n", g->last_line, g->last_line + 1);
		return false;
	}
	g->last_line = n;
	// Drop the N word itself
	c = s + 1;
	while (*c == '-' || (*c >= '0' && *c <= '9')) c++;
	memmove(s, c, strlen(c) + 1);
	return true;
}

// Uppercase, comments out (";..." and "(...)")
static void Clean(char *s) {
	char *r = s, *w = s;
	int paren = 0;
	while (*r) {
		char c = *r++;
		if (c == ';') break;
		if (c == '(') paren++;
		else if (c == ')') {
			if (paren) paren--;
		} else if (!paren) {
			*w++ = (c >= 'a' && c <= 'z') ? c - 32 : c;
		}
	}
	*w = '\0';
}

bool GcodeEmergency(const char *line) {
	char buf[24];
	strncpy(buf, line, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	Clean(buf);
	char *s = buf;
	while (*s == ' ') s++;
	if (*s == 'N') {
		s++;
		while (*s == '-' || (*s >= '0' && *s <= '9')) s++;
		while (*s == ' ') s++;
	}
	return strncmp(s, "M112", 4) == 0 && !(s[4] >= '0' && s[4] <= '9');
}

void GcodeLine(uint8_t p, char *line) {
	gcode_port *g = &gp[p];
	gcode_word w[MAX_WORDS];
	char buf[128];
	uint8_t n, k, i, res;
	int8_t ax;
	int code;

	if (strlen(line) >= sizeof(buf)) {
		printf("Error:Line too long (over %u characters), not run\n", (unsigned)sizeof(buf) - 1);
		Ok();
		return;
	}
	strcpy(buf, line);
	{
		char *s = buf;
		while (*s == ' ') s++;
		memmove(buf, s, strlen(s) + 1);
	}
	// Checksum over what the host sent, before the comments go and it's uppercased (Marlin)
	if (!LineNumber(p, buf)) return;
	Clean(buf);

	n = Words(buf, w);
	if (n == 0) {
		Ok(); // empty line or just a comment
		return;
	}
	if ((w[0].letter == 'G' || w[0].letter == 'M') && !w[0].has_value) {
		printf("echo:Unknown command: \"%s\"\n", line);
		Ok();
		return;
	}
	code = (int)w[0].value;

	if (w[0].letter == 'G') {
		switch (code) {
			case 0:
			case 1:
				if (CheckHalt()) {
					CaptureClear(&g->caps);
					break;
				}
				for (i = 0; i < MOTION_AXES; i++) g->target[i] = MotionPosition(i);
				g->mask = 0;
				g->exit = 0;
				g->arc = false;
				for (k = 1; k < n; k++) {
					if (w[k].letter == 'F' && w[k].has_value && w[k].value > 0) g->modal_feed = w[k].value / 60; // mm/min -> mm/s
					if (w[k].letter == 'E' && w[k].has_value && w[k].value > 0) g->exit = w[k].value; // mm/s, not modal
					ax = Axis(w[k].letter);
					if (ax < 0 || !w[k].has_value) continue;
					g->target[ax] = g->relative ? g->target[ax] + w[k].value : w[k].value;
					g->mask |= 1 << ax;
				}
				if (g->mask == 0) break; // just a feed change, M240 captures stay for the move
				if (!Enable()) { // Marlin enables the drivers on a move
					CaptureClear(&g->caps);
					break;
				}
				g->feed = g->modal_feed > 0 ? g->modal_feed : FEED_DEFAULT;
				g->wait = WAIT_MOVE;
				TryMove(p);
				return;
			case 2:
			case 3: {
				// G2 / G3 X Y I J | R [F] [E], XY plane. I J: the centre from the start, always relative
				bool has_ij = false, has_r = false, bad = false;
				float r = 0;
				double ci, cj;

				if (CheckHalt()) {
					CaptureClear(&g->caps);
					break;
				}
				g->target[0] = MotionPosition(0);
				g->target[1] = MotionPosition(1);
				g->mask = 1 << 0 | 1 << 1;
				g->exit = 0;
				g->arc_i = 0;
				g->arc_j = 0;
				for (k = 1; k < n; k++) {
					char c = w[k].letter;
					if (!w[k].has_value) {
						bad = true;
						continue;
					}
					if (c == 'F' && w[k].value > 0) g->modal_feed = w[k].value / 60;
					else if (c == 'E') g->exit = w[k].value > 0 ? w[k].value : 0;
					else if (c == 'X') g->target[0] = g->relative ? g->target[0] + w[k].value : w[k].value;
					else if (c == 'Y') g->target[1] = g->relative ? g->target[1] + w[k].value : w[k].value;
					else if (c == 'I') { g->arc_i = w[k].value; has_ij = true; }
					else if (c == 'J') { g->arc_j = w[k].value; has_ij = true; }
					else if (c == 'R') { r = w[k].value; has_r = true; }
					else if (c != 'F') bad = true;
				}
				if (bad) {
					printf("Error:G%d takes X Y I J or R, F, E (with values), XY plane only. Move not made\n", code);
					CaptureClear(&g->caps);
					break;
				}
				if (has_ij == has_r || (has_r && r == 0)) {
					printf("Error:G%d needs I / J (the centre) or R, not both\n", code);
					CaptureClear(&g->caps);
					break;
				}
				if (has_r) {
					if (!ArcCentreR(MotionPosition(0), MotionPosition(1), g->target[0], g->target[1], r, code == 3, &ci, &cj)) {
						printf("Error:G%d: %s, move not made\n", code, ArcWhy());
						CaptureClear(&g->caps);
						break;
					}
					g->arc_i = (float)ci;
					g->arc_j = (float)cj;
				}
				if (!Enable()) {
					CaptureClear(&g->caps);
					break;
				}
				g->arc = true;
				g->arc_ccw = code == 3;
				g->feed = g->modal_feed > 0 ? g->modal_feed : FEED_DEFAULT;
				g->wait = WAIT_MOVE;
				TryMove(p);
				return;
			}
			case 4:
				g->dwell_ms = 0;
				for (k = 1; k < n; k++) {
					float ms = w[k].letter == 'P' ? w[k].value : w[k].letter == 'S' ? w[k].value * 1000 : -1;
					if (ms < 0 || !w[k].has_value) continue;
					g->dwell_ms = ms > 3600000 ? 3600000 : (uint32_t)ms;
				}
				g->idle_seen = false;
				g->wait = WAIT_DWELL;
				GcodeResume(p);
				return;
			case 20:
				printf("Error:Inches aren't supported, use G21\n");
				break;
			case 21:
				break;
			case 28:
				if (CheckHalt()) break;
				g->mask = 0;
				for (k = 1; k < n; k++) {
					ax = Axis(w[k].letter);
					if (ax >= 0) g->mask |= 1 << ax;
				}
				if (g->mask == 0) g->mask = (1 << MOTION_AXES) - 1;
				g->idle_seen = false;
				g->wait = WAIT_HOME;
				GcodeResume(p);
				return;
			case 38: {
				int sub = (int)lroundf(w[0].value * 10) % 10;
				bool has_z;
				if (sub != 2 && sub != 3) {
					printf("Error:G38.%d isn't supported, G38.2 / G38.3 (vacuum probe)\n", sub);
					break;
				}
				if (CheckHalt()) break;
				g->probe = probe_config;
				g->probe_z = MotionPosition(Axis('Z'));
				if (!ProbeWords(&g->probe, w, n, &g->probe_z, &has_z)) {
					printf("[PRB:E why:%s]\nError:G38.%d: %s\n", ProbeWhy(), sub, ProbeWhy());
					break;
				}
				if (!has_z) {
					printf("[PRB:E why:no Z target]\nError:G38.%d: no Z target\n", sub);
					break;
				}
				if (g->relative) g->probe_z += MotionPosition(Axis('Z'));
				if (!Enable()) break;
				g->probe_g382 = sub == 2;
				g->idle_seen = false;
				g->wait = WAIT_PROBE;
				GcodeResume(p);
				return;
			}
			case 90:
				g->relative = false;
				break;
			case 91:
				g->relative = true;
				break;
			case 92:
				// The planner's position is stale while jogging: it's re-read from the steps when the jog ends
				if (JogActive()) {
					printf("Error:Jog mode (Xbox controller) has the axes, G92 ignored\n");
					break;
				}
				for (k = 1; k < n; k++) {
					ax = Axis(w[k].letter);
					if (ax >= 0 && w[k].has_value) MotionSetPosition(ax, w[k].value);
				}
				break;
			default:
				printf("echo:Unknown command: \"%s\"\n", line);
				break;
		}
		Ok();
		return;
	}

	if (w[0].letter == 'M') {
		switch (code) {
			case 17:
				Enable();
				break;
			case 18:
			case 84:
				// The jog counts steps as it goes, with the drivers off they'd never happen
				if (JogActive() && StepRunning()) {
					printf("Error:Jog mode (Xbox controller) has the axes, drivers stay on\n");
					break;
				}
				g->wait = WAIT_DISABLE;
				GcodeResume(p);
				return;
			case 92:
			case 201:
			case 203:
			case 205:
				AxisSetting(code, w, n);
				break;
			case 105:
				printf("ok T:0.00 /0.00\n"); // no heaters, but hosts poll this
				return;
			case 106:
			case 107: {
				// After the moves before it, like G4: a valve opens with the nozzle down, not on the way
				float ch = 0, s = 255;
				bool bad = false;
				for (k = 1; k < n; k++) {
					if (w[k].letter != 'P' && w[k].letter != 'S') continue;
					if (!w[k].has_value) bad = true;
					else if (w[k].letter == 'P') ch = w[k].value;
					else s = w[k].value;
				}
				if (bad) {
					printf("Error:P and S need a value\n");
					break;
				}
				if (ch < 0 || ch >= PWM_CHANNELS) {
					printf("Error:P must be 0-%d\n", PWM_CHANNELS - 1);
					break;
				}
				g->coil_ch = (uint8_t)ch;
				// A channel with a strike / hold profile is just on / off, S is ignored
				if (code == 107 || s <= 0) g->coil_duty = 0;
				else if (PwmProfiled(g->coil_ch)) g->coil_duty = COIL_PROFILE;
				else g->coil_duty = s > 255 ? 1 : s / 255;
				g->wait = WAIT_COIL;
				GcodeResume(p);
				return;
			}
			case 110:
				for (k = 1; k < n; k++) {
					if (w[k].letter == 'N') g->last_line = (int32_t)w[k].value;
				}
				break;
			case 112: {
				uint8_t q;
				StepAbort();
				ProbeAbort();
				PwmAllOff();
				ClearCaptures(); // pending M240s were for moves that won't happen
				halted = true;
				// Anything waiting on any port is dropped
				for (q = 0; q < CON_PORTS; q++) {
					if (q != p && gp[q].wait != WAIT_NONE) {
						uint8_t mask = ConsoleOutMask();
						gp[q].wait = WAIT_NONE;
						ConsoleOut(1 << q);
						printf("Error:Emergency stop (M112)\nok\n");
						ConsoleOut(mask);
					}
				}
				// This port's own command still owes its "ok" too
				if (g->wait != WAIT_NONE) printf("Error:Emergency stop (M112)\nok\n");
				g->wait = WAIT_NONE;
				printf("Error:Emergency stop (M112), send M999 to resume\n");
				break;
			}
			case 114:
				for (i = 0; i < MOTION_AXES; i++) printf("%c:%.3f ", motion_axes[i].name, (double)MotionPosition(i));
				printf("Count");
				for (i = 0; i < MOTION_AXES; i++) printf(" %c:%" PRId32, motion_axes[i].name, (int32_t)MotionCount(i));
				printf("\n");
				break;
			case 115: {
				const uint32_t *uid = (const uint32_t *)UID_BASE;
				printf("FIRMWARE_NAME:PnP-Controller (Marlin dialect) PROTOCOL_VERSION:1.0 MACHINE_TYPE:PnP EXTRUDER_COUNT:0 AXIS_COUNT:%d UUID:%08" PRIX32 "%08" PRIX32 "%08" PRIX32 "\n",
					MOTION_AXES, uid[0], uid[1], uid[2]);
				break;
			}
			case 119: {
				uint8_t st = ButtonsState();
				printf("Reporting endstop status\n");
				for (i = 0; i < BUTTONS; i++) printf("btn%d: %d\n", i + 1, (st >> i) & 1);
				break;
			}
			case 204:
				for (k = 1; k < n; k++) {
					if ((w[k].letter == 'S' || w[k].letter == 'P' || w[k].letter == 'T') && w[k].has_value) {
						motion_accel = w[k].value;
					}
				}
				if (n == 1) ReportSettings(204);
				break;
			case 240:
				CaptureCmd(g, w, n);
				break;
			case 241:
				TriggerSetting(w, n);
				break;
			case 400:
				g->wait = WAIT_IDLE;
				GcodeResume(p);
				return;
			case 500:
				res = SettingsSave();
				if (res == SET_OK) printf("echo:Settings Stored\n");
				else printf("Error:Settings not saved: %s\n", SettingsError(res));
				break;
			case 501:
				res = SettingsLoad();
				if (res == SET_OK) printf("echo:Stored settings retrieved\n");
				else printf("Error:Settings not loaded: %s\n", SettingsError(res));
				break;
			case 502:
				res = SettingsDefaults();
				if (res == SET_OK) printf("echo:Hardcoded Default Settings Loaded\n");
				else printf("Error:%s\n", SettingsError(res));
				break;
			case 503:
				ReportSettings(0);
				break;
			case 790:
				CoilProfile(w, n);
				break;
			case 800:
				Pressure();
				break;
			case 821:
				ProbeDefaults(w, n);
				break;
			case 820: { // G1 E junctions: what the moves really did. R = reset the counters
				MotionJunctions s;
				for (k = 1; k < n; k++) {
					if (w[k].letter == 'R') MotionJunctionsReset();
				}
				MotionJunctionStats(&s);
				printf("echo:Junctions asked:%" PRIu32 " full:%" PRIu32 " limited:%" PRIu32 " late:%" PRIu32 " corner:%" PRIu32
					" last:%.2f/%.2f from:%" PRIu32 "/%" PRIu32 "/%" PRIu32 "\n", s.asked, s.full, s.limited, s.late, s.corner,
					(double)s.last_used, (double)s.last_asked, s.from_phase[0], s.from_phase[1], s.from_phase[2]);
				break;
			}
			case 906:
				TmcCurrentSetting(w, n);
				break;
			case 914:
				StallSetting(w, n);
				break;
			case 997: { // firmware update: reboot into the USB bootloader, like diags boot
				uint32_t t;
				StepAbort();
				PwmAllOff();
				printf("echo:Rebooting to USB bootloader\n");
				t = Millis();
				while (Millis() - t < 50) UsbTask();
				UsbDetach();
				t = Millis();
				while (Millis() - t < 20);
				BootToLoader();
				break;
			}
			case 999:
				// A fault with no command since leaves halted false, the step generator is still stopped
				if (halted || !StepRunning()) {
					if (!TmcReady()) {
						printf("Error:Driver fault still there, not resuming\n");
						break;
					}
					StepRecover();
					MotionSync();
					ClearCaptures();
					halted = false;
					printf("echo:Resumed\n");
				}
				break;
			default:
				printf("echo:Unknown command: \"%s\"\n", line);
				break;
		}
		Ok();
		return;
	}

	if (w[0].letter == 'T') {
		Ok(); // one tool
		return;
	}

	printf("echo:Unknown command: \"%s\"\n", line);
	Ok();
}
