// Host test for G2 / G3 arcs: arc.c pieces played by the real stepgen_fill, through motion.c.
//
// - geometry: I/J and R centres, radius mismatch refused
// - one half turn from rest: every step on the circle, ends on the target steps, X turns round
// - full circle, quarter arcs both ways, a big radius
// - the bed-scan snake: row G1 E -> G3 E -> row G1 E -> G2 E -> row, joined at speed all along
//   (never a gap in the steps), junction counters, ends on the target
// - the next row coming once the arc is already playing: its end re-planned from the decel start
//
// Build/run: make -C test/host arc
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "arc.h"
#include "motion.h"
#include "scurve.h"
#include "stepgen.h"
#include "stepgen_fill.h"

#define HALF		512
#define DIR_SETUP	2
#define SPM			80.0
#define PI			3.14159265358979323846

static int failures;

#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		if (failures++ < 30) { \
			printf("FAIL %s:%d: ", __FILE__, __LINE__); \
			printf(__VA_ARGS__); \
			printf("\n"); \
		} \
	} \
} while (0)

// ---- stand-ins for the hardware half of stepgen.c ----
static StepGen g;
bool StepQueue(uint32_t axis, const StepSegment *seg) {
	bool ok = StepFillQueue(&g, axis, seg);
	CHECK(ok, "segment refused on axis %u (v0 %g, duration %u)", axis, seg->v0, seg->duration);
	return ok;
}
uint32_t StepUnqueue(uint32_t axis, uint64_t from) { return StepFillUnqueue(&g, axis, from); }
uint32_t StepQueueFree(uint32_t axis) { return StepFillQueueFree(&g, axis); }
bool StepAxisIdle(uint32_t axis) { return StepFillAxisIdle(&g, axis); }
uint64_t StepNow() { return g.tick; }
int64_t StepPosition(uint32_t axis) { return g.axis[axis].position; }
bool StepRunning() { return true; }
bool TrigIdle() { return true; }

// ---- simulated port: X (driver 0) and Y (driver 1) positions from the pins ----
static uint32_t odr;
static int64_t now, pos[2], last_step, max_gap, first_step;
static int step_seen;
static int64_t *times;			// every X / Y step, for the gap check
static uint32_t n_times, cap_times;
static double cx, cy, r_lo, r_hi, max_off;	// the circle being checked, radius band allowed
static bool on_circle;

static void Tick() {
	uint32_t buf[HALF], k;
	int i;
	StepFillWords(&g, buf, HALF);
	for (k = 0; k < HALF; k++, now++) {
		uint32_t before = odr;
		odr |= buf[k] & 0xFFFF;
		odr &= ~(buf[k] >> 16);
		for (i = 0; i < 2; i++) {
			if ((odr >> i) & 1 && !((before >> i) & 1)) {
				pos[i] += (odr >> (i + 8)) & 1 ? 1 : -1;
				if (n_times == cap_times) {
					cap_times = cap_times ? cap_times * 2 : 65536;
					times = realloc(times, cap_times * sizeof(int64_t));
				}
				times[n_times++] = now;
				if (!step_seen) first_step = now;
				step_seen = 1;
				last_step = now;
				if (on_circle) {
					double r = hypot(pos[0] / SPM - cx, pos[1] / SPM - cy), off = 0;
					if (r < r_lo) off = r_lo - r;
					if (r > r_hi) off = r - r_hi;
					if (off > max_off) max_off = off;
				}
			}
		}
	}
}

static bool AllIdle() {
	uint32_t i;
	for (i = 0; i < STEP_AXES; i++) {
		if (!StepFillAxisIdle(&g, i)) return false;
	}
	return true;
}

static void RunUntilIdle() {
	while (!AllIdle()) Tick();
	Tick();
	Tick();
}

static void Setup() {
	uint32_t i, step_mask[STEP_AXES], dir_mask[STEP_AXES];
	for (i = 0; i < STEP_AXES; i++) {
		step_mask[i] = 1u << i;
		dir_mask[i] = 1u << (i + 8);
	}
	StepFillInit(&g, step_mask, dir_mask, DIR_SETUP);
	MotionInit();
	for (i = 0; i < MOTION_AXES; i++) motion_axes[i].drivers = 1 << i;
	motion_invert = 0;
	motion_accel = 1400;
	odr = 0;
	now = 0;
	pos[0] = pos[1] = 0;
	step_seen = 0;
	max_gap = 0;
	max_off = 0;
	on_circle = false;
	n_times = 0;
}

// Longest gap between steps, leaving out the speed up from rest at the start and the stop at the
// end (the first step from rest takes (6 / jerk)^(1/3), ~10 ms)
static int64_t Gap() {
	uint32_t k;
	int64_t gmax = 0;
	if (n_times < 2) return 0;
	for (k = 1; k < n_times; k++) {
		if (times[k - 1] < times[0] + 100000 || times[k] > times[n_times - 1] - 100000) continue;
		if (times[k] - times[k - 1] > gmax) gmax = times[k] - times[k - 1];
	}
	return gmax;
}

// Steps lag the true position by up to one (the count is floor going up, ceil going down), so a
// step position is up to a step's diagonal off the circle, plus the cubic's own error
static void Circle(double x, double y, double r) {
	double band = sqrt(2.0) / SPM + ARC_TOL;
	cx = x;
	cy = y;
	r_lo = r - band;
	r_hi = r + band;
	on_circle = true;
}

static void Line(float x, float y, float f, float e) {
	float t[MOTION_AXES] = { 0 };
	uint8_t res;
	t[0] = x;
	t[1] = y;
	while ((res = MotionMoveExit(t, 3, f, e)) == MOTION_BUSY) Tick();
	CHECK(res == MOTION_OK, "line to %.3f %.3f: %u", x, y, res);
}

static void Arc(float x, float y, float i, float j, bool ccw, float f, float e, MotionArcInfo *info) {
	uint8_t res;
	while ((res = MotionArc(x, y, i, j, ccw, f, e, info)) == MOTION_BUSY) Tick();
	CHECK(res == MOTION_OK, "arc to %.3f %.3f: %u (%s)", x, y, res, ArcWhy());
}

static bool At(double x, double y) {
	return pos[0] == llround(x * SPM) && pos[1] == llround(y * SPM)
		&& llround(MotionPosition(0) * SPM) == pos[0] && llround(MotionPosition(1) * SPM) == pos[1];
}

// ---- 1: geometry ----
static void TestGeometry() {
	ArcPath p;
	double i, j;
	int start = failures;

	CHECK(ArcSetup(&p, 0, 0, 0, 10, 0, 5, true), "half circle CCW");
	CHECK(fabs(p.sweep + PI) < 1e-9 || fabs(p.sweep - PI) < 1e-9, "sweep %f", p.sweep);
	// Start (0,0), centre (0,5), end (0,10). CCW from angle -90 deg goes through +X
	CHECK(fabs(p.sweep - PI) < 1e-9, "CCW sweep +180, got %f", p.sweep * 180 / PI);
	CHECK(ArcSetup(&p, 0, 0, 0, 10, 0, 5, false) && fabs(p.sweep + PI) < 1e-9, "CW sweep -180");
	CHECK(fabs(p.len - 5 * PI) < 1e-9, "length %f", p.len);
	CHECK(ArcSetup(&p, 0, 0, 0, 0, 5, 0, true) && fabs(p.sweep - 2 * PI) < 1e-9, "full circle");
	CHECK(!ArcSetup(&p, 0, 0, 0, 11, 0, 5, true), "end 1 mm off the circle refused");
	CHECK(!ArcSetup(&p, 0, 0, 1, 1, 0, 0, true), "centre on the start refused");
	CHECK(ArcSetup(&p, 0, 0, 0, 10.02, 0, 5, true), "end 0.02 mm off accepted (blended)");

	CHECK(ArcCentreR(0, 0, 10, 0, 5, true, &i, &j) && fabs(i - 5) < 1e-9 && fabs(j) < 1e-6, "R half circle: %f %f", i, j);
	// Quarter: (0,0) -> (10,10) R10. CCW shorter way: centre left of the chord = (0,10)
	CHECK(ArcCentreR(0, 0, 10, 10, 10, true, &i, &j) && fabs(i) < 1e-9 && fabs(j - 10) < 1e-9, "R CCW quarter: %f %f", i, j);
	CHECK(ArcCentreR(0, 0, 10, 10, 10, false, &i, &j) && fabs(i - 10) < 1e-9 && fabs(j) < 1e-9, "R CW quarter: %f %f", i, j);
	CHECK(ArcCentreR(0, 0, 10, 10, -10, true, &i, &j) && fabs(i - 10) < 1e-9 && fabs(j) < 1e-9, "R<0 = the long way");
	CHECK(ArcSetup(&p, 0, 0, 10, 10, 10, 0, true) && fabs(p.sweep - 1.5 * PI) < 1e-9, "R<0 CCW is 270 deg");
	CHECK(!ArcCentreR(0, 0, 10, 0, 4, true, &i, &j), "R too small refused");
	CHECK(!ArcCentreR(0, 0, 0, 0, 4, true, &i, &j), "R full circle refused");
	printf("%-56s %s\n", "geometry: I/J, R, full circle, bad ends", failures == start ? "PASS" : "FAIL");
}

// ---- 2: single arcs from rest ----
static void OneArc(const char *name, float x0, float y0, float x1, float y1, float i, float j, bool ccw, float f) {
	MotionArcInfo info;
	int start = failures;

	Setup();
	Line(x0, y0, 200, -1);
	RunUntilIdle();
	CHECK(At(x0, y0), "%s: at the start", name);
	Circle(x0 + i, y0 + j, hypot(i, j));
	Arc(x1, y1, i, j, ccw, f, -1, &info);
	CHECK(info.entry == 0, "%s: from rest", name);
	RunUntilIdle();
	CHECK(At(x1, y1), "%s: ends on target: %lld %lld, want %lld %lld", name, (long long)pos[0], (long long)pos[1], llround(x1 * SPM), llround(y1 * SPM));
	CHECK(max_off < 1e-9, "%s: off the circle by %.4f mm", name, max_off);
	CHECK(StepLate(0) == 0 && StepLate(1) == 0, "%s: late segments", name);
	printf("%-56s %s (%.1f mm/s limit, r %.2f, %.0f deg)\n", name, failures == start ? "PASS" : "FAIL", info.limit, info.r, info.sweep);
}

uint32_t StepLate(uint32_t axis) { return g.axis[axis].late; }

// ---- 3: the snake ----
// Rows along X at 200 mm/s, 15.85 mm apart, joined by half turns (r 7.925): G3 at the right end
// (going +X, turning towards +Y), G2 at the left end (going -X, turning towards +Y)
static void TestSnake(bool late_rows) {
	MotionJunctions s;
	MotionArcInfo info[4];
	const float r = 7.925f, x0 = 20, x1 = 220;
	float y = 30;
	int start = failures, k;
	SCurve pl;
	double u, v;
	uint32_t t3;
	uint64_t at;

	Setup();
	Line(x0, y, 200, -1);
	RunUntilIdle();
	MotionJunctionsReset();
	n_times = 0;
	for (k = 0; k < 4; k++) {
		bool right = (k % 2) == 0;
		Line(right ? x1 : x0, y, 200, 200);
		Arc(right ? x1 : x0, y + 2 * r, 0, r, right, 200, 200, &info[k]);
		if (late_rows) {
			// Let it get into the arc's cruise before the next row comes: the arc's end has to be
			// re-planned from its decel start
			at = MotionLastStart();
			MotionLastPlan(&pl);
			SCurveAt(&pl, 3, &u, &v, &t3);
			while (g.tick + 1500 < at + t3) Tick();
		}
		y += 2 * r;
	}
	Line(x1, y, 200, 0);
	RunUntilIdle();

	MotionJunctionStats(&s);
	max_gap = Gap();
	CHECK(At(x1, y), "snake ends on target: %lld %lld", (long long)pos[0], (long long)pos[1]);
	// Row -> arc and arc -> row both get the arc's ~105 mm/s, not the 200 asked: "limited", but joined
	CHECK(s.asked == 8 && s.full + s.limited == 8 && s.corner == 0 && s.late == 0 && s.from_phase[0] + s.from_phase[1] + s.from_phase[2] == 8,
		"junctions: asked %u full %u limited %u late %u corner %u", s.asked, s.full, s.limited, s.late, s.corner);
	// Never stopped: from the first step to the last, no gap longer than a step at a slow crawl
	CHECK(max_gap < 400, "longest gap between X/Y steps %lld ticks: it stopped somewhere", (long long)max_gap);
	for (k = 0; k < 4; k++) {
		CHECK(info[k].limit > 100 && info[k].limit < 110, "arc %d limit %.1f mm/s, want ~105 (sqrt(1400 * 7.925))", k, info[k].limit);
		CHECK(info[k].entry > 50, "arc %d entered at %.1f mm/s", k, info[k].entry);
	}
	if (late_rows) CHECK(s.from_phase[2] >= 4, "arcs re-planned from their decel: %u", s.from_phase[2]);
	printf("%-56s %s (in %.1f mm/s, out %.1f, gap %lld us, from phase %u/%u/%u)\n",
		late_rows ? "snake, rows sent while the arc plays" : "snake: rows + half turns, never stops",
		failures == start ? "PASS" : "FAIL", info[0].entry, s.last_used, (long long)max_gap, s.from_phase[0], s.from_phase[1], s.from_phase[2]);
}

// ---- 4: refused ----
static void TestRefused() {
	MotionArcInfo info;
	int start = failures;
	uint32_t free0;

	Setup();
	Line(10, 10, 100, -1);
	RunUntilIdle();
	free0 = StepFillQueueFree(&g, 0);
	CHECK(MotionArc(10, 30, 0, 5, true, 50, -1, &info) == MOTION_BAD, "end off the circle");
	CHECK(StepFillQueueFree(&g, 0) == free0 && MotionPosition(0) == 10 && MotionPosition(1) == 10, "nothing queued, position kept");
	CHECK(strstr(ArcWhy(), "isn't on the arc") != NULL, "why: %s", ArcWhy());
	// A corner into an arc (tangent off by 90 deg) stops like any corner
	MotionJunctionsReset();
	Line(30, 10, 100, 100);
	Arc(30, 20, -5, 5, true, 100, 0, &info); // tangent at (30,10) round (25,15) CCW is (+1,+1)/sqrt2
	RunUntilIdle();
	{
		MotionJunctions s;
		MotionJunctionStats(&s);
		CHECK(s.corner == 1 && info.entry == 0, "corner into the arc: corner %u, entry %.1f", s.corner, info.entry);
	}
	printf("%-56s %s\n", "refused: off the circle, corner into an arc", failures == start ? "PASS" : "FAIL");
}

int main() {
	TestGeometry();
	OneArc("half turn r 7.925 CCW (X turns round)", 50, 30, 50, 45.85f, 0, 7.925f, true, 200);
	OneArc("half turn r 7.925 CW", 50, 30, 50, 45.85f, 0, 7.925f, false, 200);
	OneArc("quarter CCW r 20", 50, 30, 70, 50, 0, 20, true, 150);
	OneArc("full circle r 10", 50, 30, 50, 30, 10, 0, false, 100);
	OneArc("270 deg r 100, slow feed", 150, 150, 50, 50, -100, 0, true, 30);
	TestSnake(false);
	TestSnake(true);
	TestRefused();
	printf(failures ? "%d FAILURES\n" : "ALL PASS (0 failures)\n", failures);
	return failures ? 1 : 0;
}
