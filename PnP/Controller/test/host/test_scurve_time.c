// SCurveTimeAt: distance along a move -> time, the inverse of the profile the segments follow.
// Forward: u(t) from the phase walk (same formula as the segments). Inverse has to land back on t.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "scurve.h"

static int fails = 0;

#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// u at time t, walking the segments SCurveSegments makes for a 1 step move scaled up
static double UAt(const SCurve *s, double t) {
	StepSegment seg[SCURVE_PHASES];
	uint32_t n, i;
	double x;

	n = SCurveSegmentsPart(s, 0, 1, true, 0, seg);
	for (i = 0; i < n; i++) {
		if (t <= seg[i].start + seg[i].duration || i == n - 1) {
			x = t - seg[i].start;
			if (x > seg[i].duration) x = seg[i].duration;
			return seg[i].p0 + x * (seg[i].v0 + x * (seg[i].a0 / 2 + x * seg[i].j / 6));
		}
	}
	return 1;
}

static void Profile(const char *name, const SCurve *s) {
	uint32_t k;
	double t, u, back, worst = 0;

	for (k = 1; k < 1000; k++) {
		t = s->total * k / 1000.0;
		u = UAt(s, t);
		back = SCurveTimeAt(s, u);
		// Compare in u: where the speed is tiny a small u error is a big time error, and what
		// matters for a capture is the position
		if (fabs(UAt(s, back) - u) > worst) worst = fabs(UAt(s, back) - u);
		CHECK(back >= 0 && back <= s->total, "%s: t out of range %f", name, back);
	}
	CHECK(worst < 1e-9, "%s: worst u error %g", name, worst);
	CHECK(SCurveTimeAt(s, 0) == 0, "%s: u = 0 not at t = 0", name);
	CHECK(fabs(SCurveTimeAt(s, 1) - s->total) < 1e-6, "%s: u = 1 not at the end (%f of %u)", name, SCurveTimeAt(s, 1), s->total);
	// Strictly later for further along, while moving
	CHECK(SCurveTimeAt(s, 0.5) < SCurveTimeAt(s, 0.6), "%s: not increasing", name);
	printf("%s: %u ticks, worst u error %.2g\n", name, s->total, worst);
}

int main() {
	SCurve s;

	// 100 mm at 80 steps/mm, X Y Z defaults: v 300 mm/s, a 1950, j 65000 (normalized per tick)
	if (!SCurvePlan(&s, 300 / 100.0 / 1e6, 1950 / 100.0 / 1e12, 65000 / 100.0 / 1e18)) {
		printf("FAIL plan long\n");
		return 1;
	}
	Profile("long (cruise)", &s);

	// 2 mm: never reaches cruise
	if (!SCurvePlan(&s, 300 / 2.0 / 1e6, 1950 / 2.0 / 1e12, 65000 / 2.0 / 1e18)) {
		printf("FAIL plan short\n");
		return 1;
	}
	Profile("short", &s);

	// From a junction speed down to rest
	if (!SCurvePlanV(&s, 50 / 100.0 / 1e6, 0, 300 / 100.0 / 1e6, 1950 / 100.0 / 1e12, 65000 / 100.0 / 1e18)) {
		printf("FAIL plan v0\n");
		return 1;
	}
	Profile("from 50 mm/s", &s);

	if (fails) printf("%d FAILED\n", fails);
	else printf("all ok\n");
	return fails ? 1 : 0;
}
