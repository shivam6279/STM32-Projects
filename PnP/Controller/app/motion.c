#include "motion.h"
#include "arc.h"
#include "scurve.h"
#include "stepgen.h"
#include "trigger.h"

#include <math.h>
#include <stdio.h>

// Moves are scheduled this far ahead of what the step generator is filling, so a segment is
// never already in the past when it lands in the queue (2 half buffers = ~1ms).
#define LEAD_TICKS		(2 * STEP_HALF)
// Step rate limits, steps/tick. The pins could do 0.5 per driver; the real limit is the refill
// ISR, which costs ~1.1us per S-curve step on the M7 ('step bench': 8 drivers at 700k steps/s
// total took 407 of the 512us budget). 500k keeps the worst case around 60% so comms still get
// CPU. Moves run one at a time, so per move total = machine total. Every driver counts, so a
// ganged axis costs twice.
#define MAX_STEP_RATE	(MOTION_MAX_STEP_HZ / (double)STEP_TICK_HZ)	// steps/tick per driver
#define STEP_BUDGET		0.5		// all drivers together, 500k steps/s

_Static_assert(MOTION_DRIVERS == STEP_AXES, "one motion driver per step generator channel");

// Driver 0 + 1 Y gantry, 2 X, 3 Z, 4 toolhead 1 (A, rotation), 5 toolhead 2 (B), 6 / 7 spare (U, C)
// X Y Z: 1.8deg steppers, GT2 belt, 20 tooth pulley = 40mm/rev. 200 * 16 microsteps (tmc_config) /
// 40 = 80 steps/mm. A B: tool rotation, units are degrees. 1.8deg steppers, direct drive:
// 200 * 16 / 360 = 8.889 steps/deg. X Y Z accel / jerk cut to 65% (2026-11-04). A B: NEMA8, only
// a nozzle with an SMT part on it, so faster. TODO tune on the machine (missed steps / part slip).
// C U steps/mm and the X Y Z speed are still placeholders
static const MotionAxis defaults[MOTION_AXES] = {
	{ 'X', 1 << 2,			80, 300, 1950, 65000 },
	{ 'Y', 1 << 0 | 1 << 1,	80, 300, 1950, 65000 },
	{ 'Z', 1 << 3,			80, 300, 1950, 65000 },
	{ 'A', 1 << 4,			200 * 16 / 360.0f, 1000, 20000, 1000000 },
	{ 'B', 1 << 5,			200 * 16 / 360.0f, 1000, 20000, 1000000 },
	{ 'C', 1 << 7,			80, 300, 3000, 100000 },
	{ 'U', 1 << 6,			80, 300, 3000, 100000 },
};
// Bit per driver. Driver 0 faces driver 1 across the gantry, so it turns the other way.
// TODO the rest from the real directions once each motor has been checked
#define INVERT_DEFAULT	(1 << 0)

MotionAxis motion_axes[MOTION_AXES];
uint8_t motion_invert = INVERT_DEFAULT;
float motion_accel = 0;

static int64_t pos_steps[MOTION_AXES];	// planned position, steps
static int64_t pos_offset[MOTION_AXES];	// G92 shift between planned steps and the step generator
static uint64_t timeline_end;			// tick the last planned move finishes at
static uint64_t last_start;
static SCurve last_plan;
static bool locked;						// jog mode has the axes

// ---- junctions (G1 .. E): a move that runs into the next one at speed ----
// Every move is queued ending at rest, so whatever is in the step queues always stops by itself.
// When the next G1 comes and carries straight on, the part of the last move that hasn't played
// yet (from a point where its accel is 0: its start, cruise or decel) is taken back and queued
// again ending at the junction speed, and the new move starts at that speed and ends at rest.
// If it comes too late (that point has played), turns, or there isn't room, the last move just
// stops like any other.
#define JUNCTION_DIFF	0.0175	// largest change in any axis' share of the direction (~1 deg), more = a corner
#define JUNCTION_JUMP	1.0		// mm/s, largest step in any one axis' speed at the junction
#define JUNCTION_MIN	0.01	// mm/s, slower than this is a stop
#define REPLAN_TICKS	(LEAD_TICKS + 2 * STEP_HALF)	// a queued piece starting this far ahead can be swapped
#define ARC_LEAD		(4 * LEAD_TICKS)	// an arc from rest starts this far ahead: room to work out its pieces

typedef struct {
	bool open;				// last thing on the timeline, can still be re-planned
	float exit;				// exit speed asked for, mm/s, 0 = none
	uint8_t moving;			// axes
	int64_t d[MOTION_AXES];	// steps, signed
	double dir1[MOTION_AXES];	// each axis' share of the path at its end (a line's direction, an arc's tangent)
	double len;				// path length (mm, degrees for a rotary only move)
	double v, a, j;			// its normalized limits
	SCurve sc;
	uint64_t start;
	MotionJoinCheck rejoin;	// told before / when its end is re-planned
	bool arc;				// G2 / G3: its pieces come from arc.c
	ArcPath path;
	uint32_t pieces;
	uint8_t first[SCURVE_PHASES + 1];	// arc: first piece at each phase start
	int64_t cnt[SCURVE_PHASES + 1][2];	// arc: X Y step positions there
} Planned;

// A move about to be planned: a line or an arc
typedef struct {
	int64_t d[MOTION_AXES];		// steps, signed (end - start)
	uint8_t moving;
	double len;					// path length
	double span[MOTION_AXES];	// most steps an axis covers per u (speed limits)
	double dir0[MOTION_AXES];	// each axis' share of the path at the start
	double dir1[MOTION_AXES];	// and at the end
	const ArcPath *arc;			// NULL = a line
	double v_cap;				// mm/s, extra path speed limit (centripetal), 0 = none
} Geom;

#define J_OK		0
#define J_CORNER	1
#define J_LATE		2
#define J_LIMITED	3

typedef struct {
	uint32_t phase;			// re-planned from the start of this phase (0, 3 or 4)
	uint64_t tick;			// which starts here
	double u;				// and at this u
	double vj;				// junction speed, mm/s
	SCurve rem;				// the rest of the last move, from there to the junction
} Join;

static Planned last;
static MotionJunctions junc;
static ArcPieces arc_new, arc_rem;	// a new arc's segments, and an arc's re-planned rest

static uint8_t Bits(uint8_t m) {
	uint8_t n = 0;
	for (; m; m &= m - 1) n++;
	return n;
}

// First driver of an axis: that's where its position is read from
static uint8_t Primary(uint8_t axis) {
	uint8_t d;
	for (d = 0; d < MOTION_DRIVERS; d++) {
		if ((motion_axes[axis].drivers >> d) & 1) return d;
	}
	return 0;
}

// Driver's step count in the axis' direction
static int64_t DriverPos(uint8_t drv) {
	int64_t p = StepPosition(drv);
	return (motion_invert >> drv) & 1 ? -p : p;
}

int8_t MotionAxisOf(uint8_t drv) {
	uint8_t i;
	for (i = 0; i < MOTION_AXES; i++) {
		if ((motion_axes[i].drivers >> drv) & 1) return i;
	}
	return -1;
}

const char *MotionDriverName(uint8_t drv) {
	static char names[MOTION_DRIVERS][6];	// letter + up to 3 digits
	int8_t i = drv < MOTION_DRIVERS ? MotionAxisOf(drv) : -1;
	uint8_t d, k = 1;

	if (i < 0) return "-";
	if (Bits(motion_axes[i].drivers) == 1) {
		snprintf(names[drv], sizeof(names[drv]), "%c", motion_axes[i].name);
	} else {
		for (d = 0; d < drv; d++) k += (motion_axes[i].drivers >> d) & 1;
		snprintf(names[drv], sizeof(names[drv]), "%c%d", motion_axes[i].name, k);
	}
	return names[drv];
}

void MotionDefaults() {
	uint8_t i;
	for (i = 0; i < MOTION_AXES; i++) motion_axes[i] = defaults[i];
	motion_invert = INVERT_DEFAULT;
	motion_accel = 0;
}

// Nothing can join the last move any more. 'cut': it asked for an exit speed and something
// other than a G1 came next, that counts as late.
static void Close(bool cut) {
	if (cut && last.open && last.exit > 0) {
		junc.asked++;
		junc.late++;
		junc.last_asked = last.exit;
		junc.last_used = 0;
	}
	last.open = false;
}

void MotionSync() {
	uint8_t i;
	Close(false);
	for (i = 0; i < MOTION_AXES; i++) pos_steps[i] = DriverPos(Primary(i)) + pos_offset[i];
	timeline_end = 0;
}

void MotionInit() {
	uint8_t i;
	MotionDefaults();
	for (i = 0; i < MOTION_AXES; i++) {
		pos_steps[i] = 0;
		pos_offset[i] = 0;
	}
	timeline_end = 0;
	last.open = false;
	MotionJunctionsReset();
}

void MotionJunctionsReset() {
	MotionJunctions z = { 0 };
	junc = z;
}

void MotionJunctionStats(MotionJunctions *s) {
	*s = junc;
}

// Rest of the last move from vb (at u) to vj, and the new move from vj, both inside their limits
static bool JoinOk(Join *jn, double vb, double vj, double len, double v, double a, double j) {
	SCurve nx;
	double dr = 1 - jn->u;

	jn->vj = vj;
	return SCurvePlanV(&jn->rem, vb / dr, vj / last.len / STEP_TICK_HZ / dr, last.v / dr, last.a / dr, last.j / dr)
		&& SCurvePlanV(&nx, vj / len / STEP_TICK_HZ, 0, v, a, j);
}

// Junction with the last move: speed and where to re-plan it from. J_OK, or why it has to stop
static uint8_t Junction(Join *jn, const Geom *gm, double v, double a, double j) {
	double diff = 0, cap, lim, vb = 0, lo, hi, mid, len = gm->len;
	uint32_t ph, t = 0, k, ahead;
	uint8_t i;

	// Direction: each axis' share of the path at the end of the last move and the start of this
	// one. Straight on (or along an arc's tangent) = the same shares.
	for (i = 0; i < MOTION_AXES; i++) {
		if (!(((gm->moving | last.moving) >> i) & 1)) continue;
		if (fabs(last.dir1[i] - gm->dir0[i]) > diff) diff = fabs(last.dir1[i] - gm->dir0[i]);
	}
	if (diff > JUNCTION_DIFF) return J_CORNER;

	// As asked, but inside both moves' speed limits and the speed step the turn leaves
	cap = last.exit;
	lim = last.v * last.len * STEP_TICK_HZ;
	if (lim < cap) cap = lim;
	lim = v * len * STEP_TICK_HZ;
	if (lim < cap) cap = lim;
	if (diff > 0) {
		lim = JUNCTION_JUMP / diff;
		if (lim < cap) cap = lim;
	}

	// Earliest accel 0 point of the last move that is far enough ahead to swap what follows it.
	// Arc pieces take a while to work out (~0.5-2ms on the M7): more margin with one either side
	ahead = REPLAN_TICKS + (last.arc || gm->arc ? ARC_LEAD : 0);
	for (ph = 0; ph <= 4; ph++) {
		if (ph == 1 || ph == 2) continue;
		SCurveAt(&last.sc, ph, &jn->u, &vb, &t);
		if (last.start + t >= StepNow() + ahead) break;
	}
	if (ph > 4 || jn->u >= 1) return J_LATE;
	jn->phase = ph;
	jn->tick = last.start + t;

	// Fastest both can do: the last move still has to get there from vb, and the new one is
	// queued ending at rest so it has to be able to stop from vj
	if (!JoinOk(jn, vb, cap, len, v, a, j)) {
		lo = 0;
		hi = cap;
		for (k = 0; k < 16; k++) { // to 1/65536 of cap: plenty, and cheap enough to stay ahead of REPLAN_TICKS
			mid = (lo + hi) / 2;
			if (JoinOk(jn, vb, mid, len, v, a, j)) lo = mid;
			else hi = mid;
		}
		if (lo < JUNCTION_MIN || !JoinOk(jn, vb, lo, len, v, a, j)) return J_LIMITED;
	}
	return J_OK;
}

// Room for a move's segments: n on every driver of 'axes', and with a junction the re-planned rest
// of the last move too (n_rem on its axes, after the n_un it takes back)
static bool Room(uint8_t axes, uint32_t n, uint8_t old, uint32_t n_rem, uint32_t n_un) {
	uint8_t i, drv;
	uint32_t need, freed;

	for (i = 0; i < MOTION_AXES; i++) {
		if (!(((axes | old) >> i) & 1)) continue;
		need = ((axes >> i) & 1 ? n : 0) + ((old >> i) & 1 ? n_rem : 0);
		freed = (old >> i) & 1 ? n_un : 0;
		for (drv = 0; drv < MOTION_DRIVERS; drv++) {
			if ((motion_axes[i].drivers >> drv) & 1 && StepQueueFree(drv) + freed < need) return false;
		}
	}
	return true;
}

// The junction decided: counters
static void Decided(uint8_t why, double vj) {
	junc.asked++;
	junc.last_asked = last.exit;
	junc.last_used = why == J_OK ? (float)vj : 0;
	if (why == J_OK) {
		if (vj >= last.exit * 0.999) junc.full++;
		else junc.limited++;
	} else if (why == J_CORNER) {
		junc.corner++;
	} else if (why == J_LATE) {
		junc.late++;
	} else {
		junc.limited++;
	}
}

// The re-time callback was asked about a junction that isn't happening after all
static void Forget(bool join) {
	if (join && last.rejoin) last.rejoin(0, 0, NULL, false);
}

static void QueueDrivers(uint8_t axis, const StepSegment *seg, uint32_t n) {
	uint8_t drv;
	uint32_t k;
	StepSegment s;

	for (drv = 0; drv < MOTION_DRIVERS; drv++) {
		if (!((motion_axes[axis].drivers >> drv) & 1)) continue;
		for (k = 0; k < n; k++) {
			s = seg[k];
			s.dir = s.dir != ((motion_invert >> drv) & 1);
			StepQueue(drv, &s);
		}
	}
}

// Plans and queues one move (a line or an arc), joining the last one if it can. *vin = the speed
// it starts at (mm/s, 0 = from rest)
static uint8_t Plan(const Geom *gm, float feed, float exit, MotionPlanCheck check, MotionJoinCheck rejoin, double *vin) {
	double v, a, j, lim, spt, total = 0, spm[2];
	uint8_t i, why = J_OK;
	uint64_t start, end;
	SCurve sc, rest;
	StepSegment seg[SCURVE_PHASES];
	uint32_t n, n_new, n_rem = 0, n_un = 0, steps, tries = 0;
	int64_t c0[2];
	Join jn;
	bool want, join = false;

	*vin = 0;
	jn.vj = 0;
	if (feed <= 0) return MOTION_BAD;
	if (!StepRunning()) return MOTION_FAULT;
	if (locked) return MOTION_JOG;

	// Path limits on the normalized path (u = 0..1, per tick). Start from the feed, then every
	// moving axis can only lower them: an axis covering 'span' steps per u goes span times as fast
	// as u (a line: its steps. An arc: up to the whole length, the tangent can point along it)
	v = feed / gm->len / STEP_TICK_HZ;
	if (gm->v_cap > 0) {
		lim = gm->v_cap / gm->len / STEP_TICK_HZ;
		if (lim < v) v = lim;
	}
	a = 1e30;
	j = 1e30;
	for (i = 0; i < MOTION_AXES; i++) {
		if (!((gm->moving >> i) & 1)) continue;
		spt = motion_axes[i].steps_per_mm / gm->span[i];	// (steps/mm) / steps
		lim = motion_axes[i].v_max * spt / STEP_TICK_HZ;
		if (lim < v) v = lim;
		lim = MAX_STEP_RATE / gm->span[i];
		if (lim < v) v = lim;
		lim = motion_axes[i].a_max * spt / ((double)STEP_TICK_HZ * STEP_TICK_HZ);
		if (lim < a) a = lim;
		lim = motion_axes[i].j_max * spt / ((double)STEP_TICK_HZ * STEP_TICK_HZ * STEP_TICK_HZ);
		if (lim < j) j = lim;
		total += gm->span[i] * Bits(motion_axes[i].drivers);
	}
	// Path acceleration (M204) on top of the per axis limits
	if (motion_accel > 0) {
		lim = motion_accel / gm->len / ((double)STEP_TICK_HZ * STEP_TICK_HZ);
		if (lim < a) a = lim;
	}
	// Total step rate: every driver runs at span * u' at most
	lim = STEP_BUDGET / total;
	if (lim < v) v = lim;
	if (!SCurvePlan(&rest, v, a, j)) return MOTION_BAD;
	spm[0] = motion_axes[0].steps_per_mm;
	spm[1] = motion_axes[1].steps_per_mm;

	// Run into it from the last move? Nothing is counted until the move is really queued: a full
	// queue means coming back here
	want = last.open && last.exit > 0 && exit >= 0;
	if (want) {
		why = Junction(&jn, gm, v, a, j);
		join = why == J_OK;
		if (join && !SCurvePlanV(&sc, jn.vj / gm->len / STEP_TICK_HZ, 0, v, a, j)) return MOTION_BAD;
		// The planning took time: is the piece to swap still far enough ahead?
		if (join && jn.tick < StepNow() + LEAD_TICKS) {
			why = J_LATE;
			join = false;
		}
		// What was timed on the last move's end has to fit the new end too (captures not too close)
		if (join && last.rejoin && !last.rejoin(jn.tick, jn.u, &jn.rem, false)) {
			why = J_LIMITED;
			join = false;
		}
	}

	while (1) {
		if (!join) sc = rest;
		// Start after the last move (or what's left of it once re-planned), and never in the past.
		// Known before anything is queued, so the check can still turn the move down
		start = StepNow() + LEAD_TICKS;
		end = join ? jn.tick + jn.rem.total : timeline_end;
		if (end > start) start = end;
		if (gm->arc && start < StepNow() + ARC_LEAD) start = StepNow() + ARC_LEAD; // its pieces take a while to work out
		if (check && !check(&sc, start, gm->len)) {
			Forget(join);
			return MOTION_CHECK;
		}

		// Segments: what this move needs, and with a junction what the last one's new end needs
		// against what it gives back
		if (gm->arc) {
			c0[0] = pos_steps[0];
			c0[1] = pos_steps[1];
			if (!ArcSegments(gm->arc, &sc, 0, 1, start, spm, c0, &arc_new)) {
				Forget(join);
				return MOTION_BAD;
			}
			n_new = arc_new.n;
		} else {
			n_new = SCurvePhasesFrom(&sc, 0);
		}
		if (join) {
			if (last.arc) {
				if (!ArcSegments(&last.path, &jn.rem, jn.u, 1, jn.tick, spm, last.cnt[jn.phase], &arc_rem)) {
					Forget(join);
					why = J_LIMITED;
					join = false;
					continue;
				}
				n_rem = arc_rem.n;
				n_un = last.pieces - last.first[jn.phase];
			} else {
				n_rem = SCurvePhasesFrom(&jn.rem, 0);
				n_un = SCurvePhasesFrom(&last.sc, jn.phase);
			}
		}
		// The checks (capture re-timing) and the arc pieces took time: still far enough ahead to
		// swap? Past this the fill could already have the old end, and it would play as well as
		// the new one. And a move starting from now must not have started yet
		if (join && jn.tick < StepNow() + LEAD_TICKS) {
			Forget(join);
			why = J_LATE;
			join = false;
			continue;
		}
		if (start < StepNow() + LEAD_TICKS) {
			Forget(join);
			if (++tries > 3) return MOTION_BUSY; // try again next time round
			continue;
		}
		if (Room(gm->moving, n_new, join ? last.moving : 0, n_rem, n_un)) break;
		// Full: wait while the last move can still be joined, else it stops and this waits for room
		if (join && last.start + last.sc.total >= StepNow() + REPLAN_TICKS) {
			Forget(join);
			return MOTION_BUSY;
		}
		if (!join) return MOTION_BUSY;
		Forget(join);
		why = J_LATE;
		join = false;
	}

	if (want) Decided(why, jn.vj);
	else Close(true);

	if (join) {
		for (i = 0; i < MOTION_AXES; i++) {
			if (!((last.moving >> i) & 1)) continue;
			uint8_t drv;
			for (drv = 0; drv < MOTION_DRIVERS; drv++) {
				if ((motion_axes[i].drivers >> drv) & 1) StepUnqueue(drv, jn.tick);
			}
			if (last.arc) {
				QueueDrivers(i, arc_rem.seg[i], arc_rem.n);
			} else {
				steps = (uint32_t)(last.d[i] < 0 ? -last.d[i] : last.d[i]);
				n = SCurveSegmentsPart(&jn.rem, jn.u * steps, (1 - jn.u) * steps, last.d[i] > 0, jn.tick, seg);
				QueueDrivers(i, seg, n);
			}
		}
		timeline_end = jn.tick + jn.rem.total;
		if (last.rejoin) last.rejoin(jn.tick, jn.u, &jn.rem, true);
		junc.from_phase[jn.phase == 0 ? 0 : jn.phase == 3 ? 1 : 2]++;
		*vin = jn.vj;
	}

	for (i = 0; i < MOTION_AXES; i++) {
		if (!((gm->moving >> i) & 1)) continue;
		if (gm->arc) {
			QueueDrivers(i, arc_new.seg[i], arc_new.n);
		} else {
			steps = (uint32_t)(gm->d[i] < 0 ? -gm->d[i] : gm->d[i]);
			n = SCurveSegments(&sc, steps, gm->d[i] > 0, start, seg);
			QueueDrivers(i, seg, n);
		}
		pos_steps[i] += gm->d[i];
	}
	timeline_end = start + sc.total;
	last_start = start;
	last_plan = sc;

	// This one can be run into by the next move (and asks for exit speed 'exit')
	last.open = exit >= 0;
	last.rejoin = rejoin;
	last.exit = exit > 0 ? exit : 0;
	last.moving = gm->moving;
	for (i = 0; i < MOTION_AXES; i++) {
		last.d[i] = gm->d[i];
		last.dir1[i] = gm->dir1[i];
	}
	last.len = gm->len;
	last.v = v;
	last.a = a;
	last.j = j;
	last.sc = sc;
	last.start = start;
	last.arc = gm->arc != NULL;
	if (last.arc) {
		last.path = *gm->arc;
		last.pieces = arc_new.n;
		for (n = 0; n <= SCURVE_PHASES; n++) {
			last.first[n] = arc_new.first[n];
			last.cnt[n][0] = arc_new.cnt[n][0];
			last.cnt[n][1] = arc_new.cnt[n][1];
		}
	}
	return MOTION_OK;
}

uint8_t MotionMove(const float *target, uint8_t mask, float feed) {
	return MotionMoveExit(target, mask, feed, -1);
}

uint8_t MotionMoveExit(const float *target, uint8_t mask, float feed, float exit) {
	return MotionMovePlanned(target, mask, feed, exit, NULL, NULL);
}

uint8_t MotionMovePlanned(const float *target, uint8_t mask, float feed, float exit, MotionPlanCheck check, MotionJoinCheck rejoin) {
	Geom gm;
	double rot = 0, mm[MOTION_AXES], len = 0, vin;
	uint8_t i;

	// Steps each axis has to go, and the path length. The length is X Y Z only, so F is mm/s and
	// rotary axes just finish with them (still held to their own limits). A rotary only move
	// uses the degrees instead, F is deg/s then.
	gm.moving = 0;
	gm.arc = NULL;
	gm.v_cap = 0;
	for (i = 0; i < MOTION_AXES; i++) {
		gm.d[i] = 0;
		gm.span[i] = 0;
		gm.dir0[i] = 0;
		mm[i] = 0;
		if (!((mask >> i) & 1) || motion_axes[i].drivers == 0) continue;
		gm.d[i] = llround((double)target[i] * motion_axes[i].steps_per_mm) - pos_steps[i];
		if (gm.d[i] == 0) continue;
		mm[i] = gm.d[i] / (double)motion_axes[i].steps_per_mm;
		if (i < MOTION_LINEAR) len += mm[i] * mm[i];
		else rot += mm[i] * mm[i];
		gm.span[i] = (double)(gm.d[i] < 0 ? -gm.d[i] : gm.d[i]);
		gm.moving |= 1 << i;
	}
	if (!gm.moving) return MOTION_NOMOVE;
	gm.len = sqrt(len > 0 ? len : rot);
	// Direction: each axis' share of the path, the same all the way along a line
	for (i = 0; i < MOTION_AXES; i++) {
		gm.dir0[i] = mm[i] / gm.len;
		gm.dir1[i] = gm.dir0[i];
	}
	return Plan(&gm, feed, exit, check, rejoin, &vin);
}

uint8_t MotionArc(float x, float y, float ci, float cj, bool ccw, float feed, float exit, MotionArcInfo *info) {
	return MotionArcPlanned(x, y, ci, cj, ccw, feed, exit, info, NULL, NULL);
}

uint8_t MotionArcPlanned(float x, float y, float ci, float cj, bool ccw, float feed, float exit, MotionArcInfo *info, MotionPlanCheck check, MotionJoinCheck rejoin) {
	ArcPath path;
	Geom gm;
	double spx = motion_axes[0].steps_per_mm, spy = motion_axes[1].steps_per_mm, acc, rmin, tx, ty, vin;
	int64_t ex, ey;
	uint8_t i, res;

	if (motion_axes[0].drivers == 0 || motion_axes[1].drivers == 0) {
		ArcFail("X or Y has no driver");
		return MOTION_BAD;
	}
	ex = llround((double)x * spx);
	ey = llround((double)y * spy);
	if (!ArcSetup(&path, pos_steps[0] / spx, pos_steps[1] / spy, ex / spx, ey / spy, ci, cj, ccw)) return MOTION_BAD;

	for (i = 0; i < MOTION_AXES; i++) {
		gm.d[i] = 0;
		gm.span[i] = 0;
		gm.dir0[i] = 0;
		gm.dir1[i] = 0;
	}
	// Both always move (a half turn ends at the X it started at)
	gm.moving = 1 << 0 | 1 << 1;
	gm.d[0] = ex - pos_steps[0];
	gm.d[1] = ey - pos_steps[1];
	gm.len = path.len;
	gm.span[0] = path.len * spx;
	gm.span[1] = path.len * spy;
	ArcTangent(&path, 0, &tx, &ty);
	gm.dir0[0] = tx;
	gm.dir0[1] = ty;
	ArcTangent(&path, 1, &tx, &ty);
	gm.dir1[0] = tx;
	gm.dir1[1] = ty;
	gm.arc = &path;
	// Centripetal: v^2 / r inside the path acceleration (M204), else the X / Y limit
	acc = motion_axes[0].a_max < motion_axes[1].a_max ? motion_axes[0].a_max : motion_axes[1].a_max;
	if (motion_accel > 0) acc = motion_accel;
	rmin = path.r0 < path.r1 ? path.r0 : path.r1;
	gm.v_cap = sqrt(acc * rmin);

	ArcFail("bad speed or axis limits");
	res = Plan(&gm, feed, exit, check, rejoin, &vin);
	if (info) {
		info->r = (float)path.r0;
		info->sweep = (float)(path.sweep * 180 / 3.14159265358979323846);
		info->len = (float)path.len;
		info->limit = res == MOTION_OK ? (float)(last.v * last.len * STEP_TICK_HZ) : 0;
		info->entry = (float)vin;
	}
	return res;
}

// Test stepping on one driver: one constant rate segment, no S-curve, queued after whatever is
// planned so it shares the timeline with normal moves. Raw: + = DIR high, the invert setting
// isn't used. If it's the driver an axis reads its position from, the axis follows.
// On a ganged axis this moves one side only (Y1 without Y2 racks the gantry).
uint8_t MotionSteps(uint8_t drv, int32_t steps, float rate) {
	StepSegment s;
	uint32_t n, period;
	uint64_t start;
	int8_t i;

	if (drv >= MOTION_DRIVERS || rate <= 0) return MOTION_BAD;
	if (!StepRunning()) return MOTION_FAULT;
	if (locked) return MOTION_JOG;
	if (steps == 0) return MOTION_NOMOVE;
	period = (uint32_t)lroundf(STEP_TICK_HZ / rate);
	if (period < 1 / MAX_STEP_RATE) return MOTION_BAD;
	if (StepQueueFree(drv) < 1) return MOTION_BUSY;
	Close(true);

	start = StepNow() + LEAD_TICKS;
	if (timeline_end > start) start = timeline_end;
	n = steps < 0 ? -steps : steps;
	if ((uint64_t)n * period > 0xFFFFFFFF) return MOTION_BAD; // duration is 32 bit ticks (~71 min)
	StepSegConst(&s, start, n, period, steps > 0);
	StepQueue(drv, &s);
	i = MotionAxisOf(drv);
	if (i >= 0 && Primary(i) == drv) pos_steps[i] += (motion_invert >> drv) & 1 ? -steps : steps;
	timeline_end = start + s.duration;
	return MOTION_OK;
}

void MotionLock(bool lock) {
	if (lock) Close(true);
	locked = lock;
}

bool MotionIdle() {
	uint8_t d;
	for (d = 0; d < MOTION_DRIVERS; d++) {
		if (!StepAxisIdle(d)) return false;
	}
	return TrigIdle(); // camera triggers still to fire belong to the move
}

float MotionPosition(uint8_t axis) {
	if (axis >= MOTION_AXES) return 0;
	return pos_steps[axis] / motion_axes[axis].steps_per_mm;
}

int64_t MotionCount(uint8_t axis) {
	return axis < MOTION_AXES ? DriverPos(Primary(axis)) : 0;
}

float MotionActual(uint8_t axis) {
	if (axis >= MOTION_AXES) return 0;
	return (DriverPos(Primary(axis)) + pos_offset[axis]) / motion_axes[axis].steps_per_mm;
}

void MotionSetPosition(uint8_t axis, float mm) {
	int64_t s;
	if (axis >= MOTION_AXES) return;
	Close(true);
	s = llround((double)mm * motion_axes[axis].steps_per_mm);
	// Planned position becomes s; the generator's count keeps going, the offset lines them up
	pos_offset[axis] += s - pos_steps[axis];
	pos_steps[axis] = s;
}

uint32_t MotionLastTime() {
	return last_plan.total;
}

uint64_t MotionLastStart() {
	return last_start;
}

void MotionLastPlan(SCurve *s) {
	*s = last_plan;
}
