#include "capture.h"
#include "arc.h"
#include "clock.h"
#include "console.h"
#include "mpu.h"
#include "stepgen.h"

#include <math.h>
#include <stdio.h>

#define RECS			256		// power of 2, more than can be queued at once (TRIG_CAMS * TRIG_QUEUE)
#define GAP_SPARE_US	100

_Static_assert(RECS >= TRIG_CAMS * TRIG_QUEUE && (RECS & (RECS - 1)) == 0, "capture records");

// What a queued pulse was for, for its report
typedef struct {
	uint8_t port, cam, n, axes;
	float d;
	float pos[MOTION_AXES];
	uint64_t at;				// when it's queued for (moves if a junction re-times it)
} rec;

static rec recs[RECS] RAM_D1;	// only the main loop reads it, no need for DTCM
static uint16_t rec_next;
static uint64_t last_at[TRIG_CAMS];			// last pulse queued per camera

// The newest move with captures: a G1 E junction into it re-times the ones on its re-planned end
static uint16_t move_ref[TRIG_CAMS][CAP_MAX];
static uint8_t move_n[TRIG_CAMS];
static double move_len;
static uint64_t move_prev_at[TRIG_CAMS];	// last pulse before that move

// Re-timed but not committed yet (Rejoin check -> commit)
static bool rj_pending;
static uint64_t rj_at[TRIG_CAMS][CAP_MAX];
static uint64_t rj_last_at[TRIG_CAMS];

// Planning a move with captures (Check -> CaptureMove)
static const CaptureList *plan_list;
static uint64_t plan_at[TRIG_CAMS][CAP_MAX];
static double plan_len;
static char why[112];

float capture_slack = CAP_SLACK_DEFAULT;

void CaptureClear(CaptureList *l) {
	uint8_t c;
	for (c = 0; c < TRIG_CAMS; c++) l->n[c] = 0;
}

bool CapturePending(const CaptureList *l) {
	uint8_t c;
	for (c = 0; c < TRIG_CAMS; c++) {
		if (l->n[c]) return true;
	}
	return false;
}

bool CaptureAdd(CaptureList *l, uint8_t cams, float d) {
	uint8_t c;

	if (!isfinite(d) || d < 0) return false;
	for (c = 0; c < TRIG_CAMS; c++) {
		if ((cams >> c) & 1 && l->n[c] >= CAP_MAX) return false;
	}
	for (c = 0; c < TRIG_CAMS; c++) {
		if ((cams >> c) & 1) l->d[c][l->n[c]++] = d;
	}
	return true;
}

// The next pulse is armed by the first step refill after the last one ends, and refills are STEP_HALF
// ticks apart
uint32_t CaptureGapUs() {
	return trig_config.width_us + STEP_HALF + GAP_SPARE_US;
}

const char *CaptureWhy() {
	return why;
}

static uint64_t Gap() {
	return (uint64_t)CaptureGapUs() * TRIG_TICK_CLK;
}

static void Sort(float *d, uint8_t n) {
	uint8_t i, j;
	float x;

	for (i = 1; i < n; i++) {
		x = d[i];
		for (j = i; j > 0 && d[j - 1] > x; j--) d[j] = d[j - 1];
		d[j] = x;
	}
}

// MotionJoinCheck for a move with captures. The re-planned end 'rem' starts at 'tick' where the move
// is at u0 and covers u0..1 of it. Everything before 'tick' plays as planned, so only captures from
// there on move. They're > 2 refills ahead (REPLAN_TICKS), so none is armed yet and they can be taken
// back. Too close once re-timed = no junction, the move stops where it was going to
static bool Rejoin(uint64_t tick, double u0, const SCurve *rem, bool commit) {
	uint64_t from = tick * TRIG_TICK_CLK, prev, at;
	uint32_t n;
	uint8_t c, k;
	double u;
	rec *r;

	if (rem == NULL) { // junction given up after the check: the old times stand
		rj_pending = false;
		return true;
	}
	if (commit) {
		if (!rj_pending) return true;
		for (c = 0; c < TRIG_CAMS; c++) {
			n = TrigUnqueue(c, from);
			for (k = move_n[c] - n; k < move_n[c]; k++) {
				r = &recs[move_ref[c][k]];
				r->at = rj_at[c][k];
				TrigQueue(c, r->at, move_ref[c][k]);
			}
			last_at[c] = rj_last_at[c];
		}
		rj_pending = false;
		return true;
	}

	for (c = 0; c < TRIG_CAMS; c++) {
		prev = move_prev_at[c];
		for (k = 0; k < move_n[c]; k++) {
			r = &recs[move_ref[c][k]];
			if (r->at < from) {
				prev = r->at;
				continue;
			}
			u = r->d >= move_len ? 1 : r->d / move_len;
			u = (u - u0) / (1 - u0);
			at = from + (uint64_t)llround(SCurveTimeAt(rem, u < 0 ? 0 : u) * TRIG_TICK_CLK);
			if (prev && at < prev + Gap()) return false;
			rj_at[c][k] = at;
			prev = at;
		}
		rj_last_at[c] = move_n[c] ? prev : last_at[c];
	}
	rj_pending = true;
	return true;
}

// MotionPlanCheck: every distance -> a time on this plan, all inside the move and far enough apart
static bool Check(const SCurve *sc, uint64_t start, double len) {
	uint64_t prev, at;
	uint8_t c, k;
	float d;

	plan_len = len;
	for (c = 0; c < TRIG_CAMS; c++) {
		prev = rj_pending ? rj_last_at[c] : last_at[c]; // a junction just re-timed the last move's
		for (k = 0; k < plan_list->n[c]; k++) {
			d = plan_list->d[c][k];
			if (d > len + capture_slack + 1e-4) {
				snprintf(why, sizeof(why), "P%u d:%.4f is past the end of the move (%.4f, M241 S%.4f slack)", c, (double)d, len, (double)capture_slack);
				return false;
			}
			at = start * TRIG_TICK_CLK + (uint64_t)llround(SCurveTimeAt(sc, d >= len ? 1 : d / len) * TRIG_TICK_CLK);
			if (prev && at < prev + Gap()) {
				snprintf(why, sizeof(why), "P%u d:%.3f comes %.0f us after the capture before it, needs >= %" PRIu32 " us (M241 W + %d)",
					c, (double)d, at > prev ? (double)(at - prev) / TRIG_TICK_CLK : 0.0, CaptureGapUs(), STEP_HALF + GAP_SPARE_US);
				return false;
			}
			plan_at[c][k] = at;
			prev = at;
		}
	}
	return true;
}

// Before planning a move with captures. MOTION_BUSY while the trigger queues are too full
static uint8_t Prepare(CaptureList *l, float *from) {
	uint8_t c, i;

	for (c = 0; c < TRIG_CAMS; c++) {
		if (TrigFree(c) < l->n[c]) return MOTION_BUSY; // last sweep's still going
	}
	// Nothing queued or firing: the last pulses are done, or were dropped by a stop, so they're
	// no gap to keep. After an abort they're still in the future and would refuse everything
	if (TrigIdle()) {
		for (c = 0; c < TRIG_CAMS; c++) {
			last_at[c] = 0;
			move_n[c] = 0;
		}
	}
	for (c = 0; c < TRIG_CAMS; c++) Sort(l->d[c], l->n[c]);
	for (i = 0; i < MOTION_AXES; i++) from[i] = MotionPosition(i);
	why[0] = '\0';
	rj_pending = false;
	plan_list = l;
	return MOTION_OK;
}

// Queued: the trigger pulses and their reports. Positions on the straight line from where it was to
// where the planner has it now, or on the arc
static void Record(uint8_t port, CaptureList *l, const float *from, const ArcPath *arc) {
	float to[MOTION_AXES], f;
	uint8_t c, k, i, axes = 0;
	double x, y, dx, dy;
	rec *r;

	for (i = 0; i < MOTION_AXES; i++) {
		to[i] = MotionPosition(i);
		if (to[i] != from[i]) axes |= 1 << i;
	}
	if (arc) axes |= 1 << 0 | 1 << 1; // a half turn ends at the X it started at
	move_len = plan_len;
	for (c = 0; c < TRIG_CAMS; c++) {
		move_prev_at[c] = last_at[c];
		move_n[c] = l->n[c];
		for (k = 0; k < l->n[c]; k++) {
			r = &recs[rec_next];
			r->port = port;
			r->cam = c;
			r->n = k;
			r->axes = axes;
			r->d = l->d[c][k];
			r->at = plan_at[c][k];
			f = (float)(r->d / plan_len);
			if (f > 1) f = 1;
			for (i = 0; i < MOTION_AXES; i++) r->pos[i] = from[i] + f * (to[i] - from[i]);
			if (arc) {
				ArcPoint(arc, f, &x, &y, &dx, &dy);
				r->pos[0] = (float)x;
				r->pos[1] = (float)y;
			}
			TrigQueue(c, r->at, rec_next); // room checked above
			move_ref[c][k] = rec_next;
			last_at[c] = r->at;
			rec_next = (rec_next + 1) & (RECS - 1);
		}
	}
}

uint8_t CaptureMove(uint8_t port, CaptureList *l, const float *target, uint8_t mask, float feed, float exit) {
	float from[MOTION_AXES];
	uint8_t res = Prepare(l, from);

	if (res != MOTION_OK) return res;
	res = MotionMovePlanned(target, mask, feed, exit, Check, Rejoin);
	plan_list = NULL;
	rj_pending = false;
	if (res == MOTION_OK) Record(port, l, from, NULL);
	return res;
}

uint8_t CaptureArc(uint8_t port, CaptureList *l, float x, float y, float ci, float cj, bool ccw, float feed, float exit, MotionArcInfo *info) {
	float from[MOTION_AXES];
	ArcPath path;
	uint8_t res = Prepare(l, from);

	if (res != MOTION_OK) return res;
	res = MotionArcPlanned(x, y, ci, cj, ccw, feed, exit, info, Check, Rejoin);
	plan_list = NULL;
	rj_pending = false;
	if (res != MOTION_OK) return res;
	// The same arc the planner made: from where it was to where it has X Y now
	if (ArcSetup(&path, from[0], from[1], MotionPosition(0), MotionPosition(1), ci, cj, ccw)) Record(port, l, from, &path);
	else Record(port, l, from, NULL);
	return MOTION_OK;
}

void CaptureTask() {
	static const char *status[] = { "fired", "missed", "dropped" };
	uint8_t mask = ConsoleOutMask(), i;
	TrigEvent e;
	const rec *r;

	while (TrigEventGet(&e)) {
		r = &recs[e.ref & (RECS - 1)];
		ConsoleOut(1 << r->port);
		printf("[CAP:P%u n:%u d:%.3f", r->cam, r->n, (double)r->d);
		for (i = 0; i < MOTION_AXES; i++) {
			if ((r->axes >> i) & 1) printf(" %c:%.3f", motion_axes[i].name, (double)r->pos[i]);
		}
		printf(" %s]\n", e.status <= TRIG_DROPPED ? status[e.status] : "?");
	}
	ConsoleOut(mask);
}
