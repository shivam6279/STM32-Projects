// Host test for capture.c: M240 distances -> trigger times, with and without G1 E junctions.
// Every queued pulse time is checked against the step segments really in the queues: at that time
// the axis has to be at the capture's distance. A junction re-plans the end of a move with
// captures, so the ones there get re-timed; if that would put two too close, there's no junction.
//
// Build/run: make -C test/host capture
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "arc.h"
#include "capture.h"
#include "clock.h"
#include "motion.h"
#include "stepgen.h"
#include "stepgen_fill.h"
#include "trigger.h"

#define DIR_SETUP	2
#define CLK			((double)TRIG_TICK_CLK)
#define TOL_MM		1e-4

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

// ---- stand-ins: step generator ----
static StepGen g;
// Every segment driver 0 got (and didn't have taken back), so positions can be worked out after
// the queue has played (moves that need more room than the queue has)
static StepSegment hist[2][1024];	// X, Y
static uint32_t n_hist[2];
bool StepQueue(uint32_t axis, const StepSegment *seg) {
	bool ok = StepFillQueue(&g, axis, seg);
	if (ok && axis < 2 && n_hist[axis] < 1024) hist[axis][n_hist[axis]++] = *seg;
	return ok;
}
uint32_t StepUnqueue(uint32_t axis, uint64_t from) {
	if (axis < 2) {
		while (n_hist[axis] > 0 && hist[axis][n_hist[axis] - 1].start >= from) n_hist[axis]--;
	}
	return StepFillUnqueue(&g, axis, from);
}
uint32_t StepQueueFree(uint32_t axis) { return StepFillQueueFree(&g, axis); }
bool StepAxisIdle(uint32_t axis) { return StepFillAxisIdle(&g, axis); }
uint64_t StepNow() { return g.tick; }
int64_t StepPosition(uint32_t axis) { return g.axis[axis].position; }
bool StepRunning() { return true; }

// ---- stand-ins: trigger queues (same rules as trigger.c, nothing fires) ----
TrigConfig trig_config = { 100, 1 };
typedef struct { uint64_t at; uint16_t ref; } tq_entry;
static tq_entry tq[TRIG_CAMS][TRIG_QUEUE];
static uint32_t tq_n[TRIG_CAMS];

bool TrigQueue(uint8_t cam, uint64_t at, uint16_t ref) {
	if (tq_n[cam] >= TRIG_QUEUE) return false;
	CHECK(tq_n[cam] == 0 || at > tq[cam][tq_n[cam] - 1].at, "cam %u queued out of order", cam);
	tq[cam][tq_n[cam]++] = (tq_entry){ at, ref };
	return true;
}
uint32_t TrigUnqueue(uint8_t cam, uint64_t from) {
	uint32_t n = 0;
	while (tq_n[cam] && tq[cam][tq_n[cam] - 1].at >= from) {
		tq_n[cam]--;
		n++;
	}
	return n;
}
uint32_t TrigFree(uint8_t cam) { return TRIG_QUEUE - tq_n[cam]; }
bool TrigIdle() { return tq_n[0] == 0 && tq_n[1] == 0; } // nothing here fires, queued = busy
bool TrigEventGet(TrigEvent *e) { (void)e; return false; }
void ConsoleOut(uint8_t mask) { (void)mask; }
uint8_t ConsoleOutMask() { return 1; }

// ---- helpers ----
static void Setup() {
	static uint64_t t0;
	uint32_t i, step_mask[STEP_AXES], dir_mask[STEP_AXES];
	for (i = 0; i < STEP_AXES; i++) {
		step_mask[i] = 1u << i;
		dir_mask[i] = 1u << (i + 8);
	}
	memset(&g, 0, sizeof(g));
	StepFillInit(&g, step_mask, dir_mask, DIR_SETUP);
	// The firmware's timeline only goes forward (capture.c keeps the last pulse per camera)
	t0 += 100000000;
	g.tick = t0;
	MotionInit();
	for (i = 0; i < MOTION_AXES; i++) motion_axes[i].drivers = 1 << i;
	motion_invert = 0;
	memset(tq_n, 0, sizeof(tq_n));
	trig_config.width_us = 100;
	n_hist[0] = n_hist[1] = 0;
}

static void Play() {
	uint32_t buf[512];
	StepFillWords(&g, buf, 512);
}

// Absolute position of driver 0 in steps at time t (ticks, fractional), from the queued segments
static double PosAtAxis(uint8_t ax, double t) {
	double p = 0, x;
	uint32_t k;

	for (k = 0; k < n_hist[ax]; k++) {
		const StepSegment *s = &hist[ax][k];
		x = t - (double)s->start;
		if (x <= 0) break;
		if (x > s->duration) x = s->duration;
		p += x * (s->v0 + x * (s->a0 / 2 + x * s->j / 6)) * (s->dir ? 1 : -1);
	}
	return p;
}

static double PosAt(double t) {
	return PosAtAxis(0, t);
}

// Every queued capture on 'cam' i, with distances d[i] measured from x0 (mm, +X)
static void CheckCam(const char *what, uint8_t cam, float x0, const float *d, uint32_t n) {
	uint32_t i;
	double mm;

	CHECK(tq_n[cam] == n, "%s: %u queued, expected %u", what, tq_n[cam], n);
	for (i = 0; i < n && i < tq_n[cam]; i++) {
		mm = PosAt(tq[cam][i].at / CLK) / motion_axes[0].steps_per_mm;
		CHECK(fabs(mm - (x0 + d[i])) < TOL_MM, "%s: capture %u at %.6f mm, wanted %.6f", what, i, mm, x0 + d[i]);
	}
}

static uint8_t Move(float x, float feed, float exit) {
	float t[MOTION_AXES] = { 0 };
	t[0] = x;
	return MotionMoveExit(t, 1, feed, exit);
}

static uint8_t CapMove(CaptureList *l, float x, float feed, float exit) {
	float t[MOTION_AXES] = { 0 };
	t[0] = x;
	return CaptureMove(0, l, t, 1, feed, exit);
}

static void Add(CaptureList *l, uint8_t cams, const float *d, uint32_t n) {
	uint32_t i;
	for (i = 0; i < n; i++) CHECK(CaptureAdd(l, cams, d[i]), "add %f", d[i]);
}

// ---- tests ----

// Rest to rest: every capture where it was asked, both cameras
static void TestPlain() {
	static const float d[] = { 0, 5, 12.5, 30, 50, 77.7, 95, 99.5, 100 };
	CaptureList l;
	int start = failures;

	Setup();
	CaptureClear(&l);
	Add(&l, 3, d, 9);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_OK, "move");
	CheckCam("plain P0", 0, 0, d, 9);
	CheckCam("plain P1", 1, 0, d, 9);
	printf("%-56s %s\n", "rest to rest: captures at their distances", failures == start ? "PASS" : "FAIL");
}

// G1 E into a plain G1: the end of the capture move is re-planned at speed, its captures there move
static void TestJoinedByPlain() {
	static const float d[] = { 10, 40, 80, 90, 95, 98, 99.5 };
	MotionJunctions s;
	CaptureList l;
	int start = failures;
	uint64_t before[7];
	uint32_t i, moved = 0;

	Setup();
	CaptureClear(&l);
	Add(&l, 1, d, 7);
	CHECK(CapMove(&l, 100, 150, 150) == MOTION_OK, "capture move");
	for (i = 0; i < 7; i++) before[i] = tq[0][i].at;
	g.tick += 300000; // the next G1 comes 0.3s later, the move is cruising: re-planned from its cruise or decel
	CHECK(Move(200, 150, 0) == MOTION_OK, "next move");
	MotionJunctionStats(&s);
	CHECK(s.full == 1, "junction didn't happen (full %u limited %u late %u)", s.full, s.limited, s.late);
	CheckCam("joined by plain", 0, 0, d, 7);
	for (i = 0; i < 7; i++) moved += tq[0][i].at != before[i];
	CHECK(moved > 0 && tq[0][0].at == before[0], "re-timing: %u moved, first %s", moved, tq[0][0].at == before[0] ? "kept" : "moved");
	printf("%-56s %s\n", "G1 E into a plain move: end captures re-timed, in place", failures == start ? "PASS" : "FAIL");
}

// A sweep of joined capture moves (a scan row): every capture of every move in place
static void TestRow() {
	static const float d1[] = { 5, 25, 45, 49 }, d2[] = { 1, 20, 39.5 }, d3[] = { 2, 30, 59 };
	float all[10];
	MotionJunctions s;
	CaptureList l;
	int start = failures;
	uint32_t i;

	Setup();
	CaptureClear(&l);
	Add(&l, 1, d1, 4);
	CHECK(CapMove(&l, 50, 150, 150) == MOTION_OK, "move 1");
	CaptureClear(&l);
	Add(&l, 1, d2, 3);
	CHECK(CapMove(&l, 90, 150, 150) == MOTION_OK, "move 2");
	CaptureClear(&l);
	Add(&l, 1, d3, 3);
	CHECK(CapMove(&l, 150, 150, 0) == MOTION_OK, "move 3");
	MotionJunctionStats(&s);
	CHECK(s.full == 2, "junctions: full %u limited %u late %u", s.full, s.limited, s.late);
	for (i = 0; i < 4; i++) all[i] = d1[i];
	for (i = 0; i < 3; i++) all[4 + i] = 50 + d2[i];
	for (i = 0; i < 3; i++) all[7 + i] = 90 + d3[i];
	CheckCam("row", 0, 0, all, 10);
	printf("%-56s %s\n", "row of joined capture moves: all in place", failures == start ? "PASS" : "FAIL");
}

// Re-timed at speed, the end captures would come closer than W + 612us: no junction, nothing moves
static void TestJoinRefused() {
	static const float d[] = { 98.8, 99.6 };	// 0.8 mm: ~5.3ms at 150mm/s, slow near the end of the decel
	MotionJunctions s;
	CaptureList l;
	int start = failures;
	uint64_t before[2];

	Setup();
	trig_config.width_us = 5000; // gap 5.612ms
	CaptureClear(&l);
	Add(&l, 1, d, 2);
	CHECK(CapMove(&l, 100, 150, 150) == MOTION_OK, "capture move");
	before[0] = tq[0][0].at;
	before[1] = tq[0][1].at;
	CHECK(Move(200, 150, 0) == MOTION_OK, "next move");
	MotionJunctionStats(&s);
	CHECK(s.full == 0 && s.limited == 1, "junction should be refused (full %u limited %u)", s.full, s.limited);
	CHECK(tq[0][0].at == before[0] && tq[0][1].at == before[1], "captures moved");
	CheckCam("refused", 0, 0, d, 2);
	printf("%-56s %s\n", "re-timing too close: junction refused, captures kept", failures == start ? "PASS" : "FAIL");
}

// Up front: past the end, and too close on the plan itself
static void TestRejects() {
	static const float far[] = { 10, 100.5 }, close[] = { 50, 50.05 };
	CaptureList l;
	int start = failures;

	Setup();
	CaptureClear(&l);
	Add(&l, 1, far, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_CHECK, "past the end not refused");
	CHECK(tq_n[0] == 0 && MotionIdle(), "something queued after a refusal");
	CaptureClear(&l);
	Add(&l, 1, close, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_CHECK, "too close not refused");
	CHECK(tq_n[0] == 0 && MotionIdle(), "something queued after a refusal");
	printf("%-56s %s\n", "past the end / too close: refused, nothing queued", failures == start ? "PASS" : "FAIL");
}

// A stop drops the queued pulses (TrigStop) while their times are still ahead. The next capture
// move after M999 mustn't be measured against them
static void TestAfterAbort() {
	static const float d1[] = { 50, 90 }, d2[] = { 0, 1 };
	CaptureList l;
	int start = failures;

	Setup();
	CaptureClear(&l);
	Add(&l, 1, d1, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_OK, "first move");
	// M112 + M999: queues dropped, planner back on the step counts
	tq_n[0] = tq_n[1] = 0;
	StepFillFlush(&g);
	MotionSync();
	CaptureClear(&l);
	Add(&l, 1, d2, 2);
	CHECK(CapMove(&l, 10, 150, -1) == MOTION_OK, "capture move after the abort refused: %s", CaptureWhy());
	printf("%-56s %s\n", "after an abort: dropped pulses don't block the next", failures == start ? "PASS" : "FAIL");
}

// Bed-scan snake: row (captures) -> G3 half turn -> row back (captures). The rows join the arc at
// its ~105 mm/s; captures on both rows land where asked, the first row's end ones re-timed
static void TestArcRow() {
	static const float d1[] = { 5, 50, 95, 99.5 }, d2[] = { 0.5, 3, 40, 99 };
	MotionJunctions s;
	MotionArcInfo info;
	CaptureList l;
	float t[MOTION_AXES] = { 0 };
	int start = failures;
	uint32_t i;
	uint8_t res;
	double mm;

	Setup();
	motion_accel = 1400;
	CaptureClear(&l);
	Add(&l, 1, d1, 4);
	CHECK(CapMove(&l, 100, 200, 200) == MOTION_OK, "row 1");
	while ((res = MotionArc(100, 15.85f, 0, 7.925f, true, 200, 200, &info)) == MOTION_BUSY) Play();
	CHECK(res == MOTION_OK && info.entry > 100, "arc: %u, entry %.1f", res, info.entry);
	CaptureClear(&l);
	Add(&l, 1, d2, 4);
	t[0] = 0;
	t[1] = 15.85f;
	while ((res = CaptureMove(0, &l, t, 1, 200, 0)) == MOTION_BUSY) Play();
	CHECK(res == MOTION_OK, "row 2: %u (%s)", res, CaptureWhy());
	MotionJunctionStats(&s);
	CHECK(s.asked == 2 && s.full + s.limited == 2 && s.last_used > 100, "junctions: full %u limited %u late %u corner %u, out %.1f",
		s.full, s.limited, s.late, s.corner, s.last_used);
	CHECK(tq_n[0] == 8, "%u captures queued", tq_n[0]);
	for (i = 0; i < 8 && i < tq_n[0]; i++) {
		double want = i < 4 ? d1[i] : 100 - d2[i - 4];
		mm = PosAt(tq[0][i].at / CLK) / motion_axes[0].steps_per_mm;
		CHECK(fabs(mm - want) < TOL_MM, "capture %u at X %.6f mm, wanted %.6f", i, mm, want);
	}
	motion_accel = 0;
	printf("%-56s %s\n", "row -> G3 half turn -> row: captures in place", failures == start ? "PASS" : "FAIL");
}

// Captures along a G3 half turn, the arc joined by the row before and the row after it: the ones
// on the arc's end get re-timed by the junction into the next row. Each one is where the arc is at
// that distance along the curve, in X and Y
static void TestArcCaptures() {
	static const float d[] = { 0.5f, 6, 12.45f, 20, 24.5f };
	MotionJunctions s;
	MotionArcInfo info;
	CaptureList l;
	ArcPath p;
	float t[MOTION_AXES] = { 0 };
	int start = failures;
	uint32_t i;
	uint8_t res;
	double x, y, dx, dy, mx, my, err, worst = 0;

	Setup();
	motion_accel = 1400;
	CHECK(Move(100, 200, 200) == MOTION_OK, "row 1");
	CaptureClear(&l);
	Add(&l, 1, d, 5);
	while ((res = CaptureArc(0, &l, 100, 15.85f, 0, 7.925f, true, 200, 200, &info)) == MOTION_BUSY) Play();
	CHECK(res == MOTION_OK, "arc with captures: %u (%s)", res, CaptureWhy());
	t[0] = 0;
	t[1] = 15.85f;
	while ((res = MotionMoveExit(t, 1, 200, 0)) == MOTION_BUSY) Play();
	CHECK(res == MOTION_OK, "row 2");
	MotionJunctionStats(&s);
	CHECK(s.asked == 2 && s.full + s.limited == 2, "junctions: full %u limited %u late %u corner %u", s.full, s.limited, s.late, s.corner);
	CHECK(ArcSetup(&p, 100, 0, 100, 15.85, 0, 7.925, true), "arc");
	CHECK(tq_n[0] == 5, "%u captures queued", tq_n[0]);
	for (i = 0; i < 5 && i < tq_n[0]; i++) {
		ArcPoint(&p, d[i] / p.len, &x, &y, &dx, &dy);
		mx = PosAtAxis(0, tq[0][i].at / CLK) / motion_axes[0].steps_per_mm;
		my = PosAtAxis(1, tq[0][i].at / CLK) / motion_axes[1].steps_per_mm;
		err = hypot(mx - x, my - y);
		if (err > worst) worst = err;
		CHECK(err < ARC_TOL + 0.001, "capture %u (d %.2f) at %.4f %.4f, the arc is at %.4f %.4f", i, d[i], mx, my, x, y);
	}
	motion_accel = 0;
	printf("%-56s %s (worst %.4f mm)\n", "captures along a joined G3: on the curve", failures == start ? "PASS" : "FAIL", worst);
}

// A capture a hair past the end (host rounding) is taken at the end; past the slack it's refused
static void TestSlack() {
	static const float hair[] = { 50, 100.005f }, over[] = { 50, 100.02f };
	static const float at_end[] = { 50, 100 };
	CaptureList l;
	int start = failures;

	Setup();
	CaptureClear(&l);
	Add(&l, 1, hair, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_OK, "5 um past the end refused: %s", CaptureWhy());
	CheckCam("5 um past = at the end", 0, 0, at_end, 2);
	Setup();
	CaptureClear(&l);
	Add(&l, 1, over, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_CHECK, "20 um past the end (slack 12.5) accepted");
	capture_slack = 0.05f;
	Setup();
	CaptureClear(&l);
	Add(&l, 1, over, 2);
	CHECK(CapMove(&l, 100, 150, -1) == MOTION_OK, "20 um past with M241 S0.05 refused: %s", CaptureWhy());
	capture_slack = CAP_SLACK_DEFAULT;
	printf("%-56s %s\n", "end slack: a hair past = the end, more = refused", failures == start ? "PASS" : "FAIL");
}

int main() {
	TestPlain();
	TestJoinedByPlain();
	TestRow();
	TestJoinRefused();
	TestRejects();
	TestAfterAbort();
	TestArcRow();
	TestArcCaptures();
	TestSlack();
	printf("%s (%d failures)\n", failures ? "FAILED" : "ALL PASS", failures);
	return failures ? 1 : 0;
}
