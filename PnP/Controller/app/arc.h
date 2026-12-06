#ifndef _ARC_H_
#define _ARC_H_

#include <stdbool.h>
#include <inttypes.h>
#include "scurve.h"

// G2 / G3 arcs in the XY plane. The planner runs an S-curve along the arc length like for a line
// (u = 0..1 along the arc); this turns u(t) into step segments for X and Y.
//
// The step generator only plays cubics with one DIR each, so the arc is cut into pieces: at the
// S-curve's phase boundaries, every few tens of degrees (the cubic stays within ARC_TOL of the
// circle), and where X or Y turns round (rounded to a tick: the axis is at rest there). In each
// piece every axis gets the cubic with the arc's position and speed at both ends (Hermite). Step
// counts are worked out exactly the way the fill counts them, so the arc ends on the target steps.
//
// The radius blends linearly from the start's to the end's, so an end a little off the circle
// (step rounding) is still hit exactly.

#define ARC_PIECES		24		// most step segments per axis for one arc (or the rest of one)
#define ARC_TOL			0.005	// mm, cubic vs circle
#define ARC_ERR_MM		0.05	// end radius off the start's by more than this (and ARC_ERR_REL) = error
#define ARC_ERR_REL		0.005
#define ARC_R_MIN		0.01	// mm

typedef struct {
	double x0, y0, x1, y1;	// start / end, mm
	double cx, cy;			// centre
	double r0, r1;			// radius at the start / end
	double th0, sweep;		// start angle, sweep (radians, + = CCW)
	double len;				// path length, mm
} ArcPath;

typedef struct {
	uint32_t n;								// pieces, = segments per axis
	StepSegment seg[2][ARC_PIECES];			// X, Y. dir: true = the axis' + direction
	uint8_t first[SCURVE_PHASES + 1];		// first piece starting at or after each phase's start
	int64_t cnt[SCURVE_PHASES + 1][2];		// X Y step positions there, as the fill counts them
	int64_t end[2];							// and at the end
} ArcPieces;

// Centre at start + (i, j). Same start and end = a full circle. False = bad (ArcWhy)
bool ArcSetup(ArcPath *p, double x0, double y0, double x1, double y1, double i, double j, bool ccw);
// G2 / G3 R: the centre offsets. r > 0 = the shorter way round, r < 0 = the longer. False = can't
bool ArcCentreR(double x0, double y0, double x1, double y1, double r, bool ccw, double *i, double *j);
const char *ArcWhy();
void ArcFail(const char *why);
// Point at u (mm) and its derivative along u (mm per u)
void ArcPoint(const ArcPath *p, double u, double *x, double *y, double *dx, double *dy);
void ArcTangent(const ArcPath *p, double u, double *tx, double *ty);	// unit
// Segments for ua..ub of the arc, along s (which covers just that part) from tick 'start'.
// spm: X Y steps/mm. cnt: X Y step positions at ua (counted like the fill). False = too many pieces
bool ArcSegments(const ArcPath *p, const SCurve *s, double ua, double ub, uint64_t start, const double *spm, const int64_t *cnt, ArcPieces *out);

#endif
