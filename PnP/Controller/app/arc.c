#include "arc.h"
#include <math.h>
#include <stdio.h>

#define PI			3.14159265358979323846
#define BOUNDS		(2 * ARC_PIECES + 16)

static char why[96] = "";

const char *ArcWhy() {
	return why;
}

void ArcFail(const char *w) {
	snprintf(why, sizeof(why), "%s", w);
}

bool ArcSetup(ArcPath *p, double x0, double y0, double x1, double y1, double i, double j, bool ccw) {
	double th1, rm, tol;

	p->x0 = x0;
	p->y0 = y0;
	p->x1 = x1;
	p->y1 = y1;
	p->cx = x0 + i;
	p->cy = y0 + j;
	p->r0 = hypot(x0 - p->cx, y0 - p->cy);
	p->r1 = hypot(x1 - p->cx, y1 - p->cy);
	if (p->r0 < ARC_R_MIN || p->r1 < ARC_R_MIN) {
		ArcFail("radius 0, the centre is on the start or the end");
		return false;
	}
	tol = ARC_ERR_REL * p->r0;
	if (tol < ARC_ERR_MM) tol = ARC_ERR_MM;
	if (fabs(p->r1 - p->r0) > tol) {
		snprintf(why, sizeof(why), "end isn't on the arc: radius %.3f mm at the start, %.3f mm at the end", p->r0, p->r1);
		return false;
	}
	p->th0 = atan2(y0 - p->cy, x0 - p->cx);
	th1 = atan2(y1 - p->cy, x1 - p->cx);
	p->sweep = th1 - p->th0;
	// Same point (to well under a step) = all the way round
	if (fabs(x1 - x0) < 1e-6 && fabs(y1 - y0) < 1e-6) p->sweep = ccw ? 2 * PI : -2 * PI;
	else if (ccw && p->sweep <= 0) p->sweep += 2 * PI;
	else if (!ccw && p->sweep >= 0) p->sweep -= 2 * PI;
	rm = (p->r0 + p->r1) / 2;
	p->len = hypot(rm * p->sweep, p->r1 - p->r0);
	return true;
}

// The centre is on the chord's perpendicular through its middle, h off it. Shorter way round CCW =
// centre on the left of the chord (start -> end), CW = on the right. r < 0 swaps
bool ArcCentreR(double x0, double y0, double x1, double y1, double r, bool ccw, double *i, double *j) {
	double dx = x1 - x0, dy = y1 - y0, d = hypot(dx, dy), h2, h, side;

	if (d < 1e-6) {
		ArcFail("R can't make a full circle, use I / J");
		return false;
	}
	h2 = r * r - d * d / 4;
	if (h2 < 0) {
		if (h2 < -(ARC_ERR_MM * ARC_ERR_MM)) { // just short from rounding = half a circle
			snprintf(why, sizeof(why), "R %.3f is less than half the distance (%.3f mm)", fabs(r), d / 2);
			return false;
		}
		h2 = 0;
	}
	h = sqrt(h2);
	side = (ccw ? 1 : -1) * (r > 0 ? 1 : -1);
	*i = dx / 2 + side * h * -dy / d;
	*j = dy / 2 + side * h * dx / d;
	return true;
}

void ArcPoint(const ArcPath *p, double u, double *x, double *y, double *dx, double *dy) {
	double r = p->r0 + (p->r1 - p->r0) * u, th = p->th0 + p->sweep * u, c = cos(th), s = sin(th);

	*x = p->cx + r * c;
	*y = p->cy + r * s;
	*dx = (p->r1 - p->r0) * c - r * p->sweep * s;
	*dy = (p->r1 - p->r0) * s + r * p->sweep * c;
	if (u <= 0) {
		*x = p->x0;
		*y = p->y0;
	} else if (u >= 1) {
		*x = p->x1;
		*y = p->y1;
	}
}

void ArcTangent(const ArcPath *p, double u, double *tx, double *ty) {
	double x, y, dx, dy, n;
	ArcPoint(p, u, &x, &y, &dx, &dy);
	n = hypot(dx, dy);
	*tx = dx / n;
	*ty = dy / n;
}

// Arc position (mm) and speed (mm/tick) at t ticks into s, which covers ua..ub
static void At(const ArcPath *p, const SCurve *s, double ua, double ub, double t, double *x, double *v) {
	double vn, vd, u, dx, dy;

	SCurveEval(s, t, &vn, &vd);
	if (t >= s->total) vn = 1;
	if (t <= 0) vn = 0;
	u = ua + (ub - ua) * vn;
	ArcPoint(p, u, &x[0], &x[1], &dx, &dy);
	v[0] = dx * (ub - ua) * vd;
	v[1] = dy * (ub - ua) * vd;
}

// d(axis)/du at t: which way the axis is going
static double Way(const ArcPath *p, const SCurve *s, double ua, double ub, double t, uint8_t ax) {
	double vn, vd, x, y, dx, dy;
	SCurveEval(s, t, &vn, &vd);
	ArcPoint(p, ua + (ub - ua) * vn, &x, &y, &dx, &dy);
	return ax ? dy : dx;
}

// Hermite cubic through a..e with end speeds v0, v1 over D, at x (0..D)
static double Herm(double a, double e, double v0, double v1, double D, double x) {
	double dl = e - a, c2 = (3 * dl - (2 * v0 + v1) * D) / (D * D), c3 = (-2 * dl + (v0 + v1) * D) / (D * D * D);
	return a + x * (v0 + x * (c2 + x * c3));
}

// How far a piece's cubics get from the arc (mm), at a few points inside
static double PieceErr(const ArcPath *p, const SCurve *s, double ua, double ub, uint32_t ta, uint32_t tb) {
	static const double at[] = { 0.2, 0.4, 0.5, 0.6, 0.8 };
	double xa[2], xb[2], va[2], vb[2], x[2], v[2], D = tb - ta, e, worst = 0;
	uint32_t i;
	uint8_t ax;

	At(p, s, ua, ub, ta, xa, va);
	At(p, s, ua, ub, tb, xb, vb);
	for (i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
		At(p, s, ua, ub, ta + at[i] * D, x, v);
		for (ax = 0; ax < 2; ax++) {
			e = fabs(Herm(xa[ax], xb[ax], va[ax], vb[ax], D, at[i] * D) - x[ax]);
			if (e > worst) worst = e;
		}
	}
	return worst;
}

static void Insert(uint32_t *b, uint32_t *nb, uint32_t t) {
	uint32_t k = *nb, m;
	for (m = 0; m < k; m++) {
		if (b[m] == t) return;
	}
	while (k > 0 && b[k - 1] > t) {
		b[k] = b[k - 1];
		k--;
	}
	b[k] = t;
	(*nb)++;
}

bool ArcSegments(const ArcPath *p, const SCurve *s, double ua, double ub, uint64_t start, const double *spm, const int64_t *cnt0, ArcPieces *out) {
	uint32_t T[SCURVE_PHASES + 1], b[BOUNDS], nb = 0, ph, k, m, it, phases = 0, dur, zc, budget;
	double U[SCURVE_PHASES + 1], v, S, h, rmax, sweep, xa[2], xb[2], va[2], vb[2], lo, hi, mid;
	int64_t cnt[2] = { cnt0[0], cnt0[1] };
	bool prev_dir[2] = { true, true };
	uint8_t ax;

	for (ph = 0; ph <= SCURVE_PHASES; ph++) SCurveAt(s, ph, &U[ph], &v, &T[ph]);
	for (ph = 0; ph < SCURVE_PHASES; ph++) phases += T[ph + 1] > T[ph];

	// Piece angle: close enough to the circle (a cubic through a sin over h radians is off by about
	// r * h^4 / 384), at most 45 deg (so X and Y can't both turn in one piece), and few enough to fit
	S = fabs(p->sweep) * (ub - ua);
	rmax = p->r0 > p->r1 ? p->r0 : p->r1;
	h = sqrt(sqrt(384 * ARC_TOL / rmax));
	if (h > PI / 4) h = PI / 4;
	zc = 2 * ((uint32_t)ceil(S / PI) + 1);
	budget = ARC_PIECES > phases + zc ? ARC_PIECES - phases - zc : 1;
	if (S / budget > h) h = S / budget;

	for (ph = 0; ph < SCURVE_PHASES; ph++) {
		dur = T[ph + 1] - T[ph];
		if (dur == 0) continue;
		sweep = S * (U[ph + 1] - U[ph]);
		m = (uint32_t)ceil(sweep / h - 1e-9);
		if (m < 1) m = 1;
		if (m > dur) m = dur;
		if (nb + m >= BOUNDS) break;
		for (k = 0; k < m; k++) b[nb++] = T[ph] + (uint32_t)((uint64_t)dur * k / m);
	}
	b[nb++] = s->total;

	// Where X or Y turns round inside a piece: split there, on the nearest tick
	for (k = 0; k + 1 < nb; k++) {
		for (ax = 0; ax < 2; ax++) {
			if (Way(p, s, ua, ub, b[k], ax) * Way(p, s, ua, ub, b[k + 1], ax) >= 0) continue;
			lo = b[k];
			hi = b[k + 1];
			for (it = 0; it < 32; it++) {
				mid = (lo + hi) / 2;
				if (Way(p, s, ua, ub, mid, ax) * Way(p, s, ua, ub, lo, ax) > 0) lo = mid;
				else hi = mid;
			}
			m = (uint32_t)(lo + 0.5);
			if (m > b[k] && m < b[k + 1] && nb < BOUNDS) {
				Insert(b, &nb, m);
				break; // b[k + 1] is the new one now, its own turn (if any) comes next round
			}
		}
	}
	if (nb - 1 > ARC_PIECES) {
		ArcFail("arc needs too many step segments");
		return false;
	}

	// The angle alone isn't enough: in the accel phases u(t) bends the timing too. Halve the worst
	// piece until every one is close enough (or the pieces run out: then it's as good as it gets)
	{
		double err[ARC_PIECES + 1], w;
		uint32_t worst;

		for (k = 0; k + 1 < nb; k++) err[k] = PieceErr(p, s, ua, ub, b[k], b[k + 1]);
		while (nb - 1 < ARC_PIECES) {
			worst = 0;
			for (k = 1; k + 1 < nb; k++) {
				if (err[k] > err[worst]) worst = k;
			}
			w = err[worst];
			if (w <= ARC_TOL || b[worst + 1] - b[worst] < 2) break;
			m = b[worst] + (b[worst + 1] - b[worst]) / 2;
			for (k = nb - 1; k > worst; k--) err[k] = err[k - 1];
			Insert(b, &nb, m);
			err[worst] = PieceErr(p, s, ua, ub, b[worst], b[worst + 1]);
			err[worst + 1] = PieceErr(p, s, ua, ub, b[worst + 1], b[worst + 2]);
		}
	}

	out->n = nb - 1;
	ph = 0;
	for (k = 0; k + 1 < nb; k++) {
		uint32_t ta = b[k], tb = b[k + 1];
		double D = tb - ta;

		while (ph <= SCURVE_PHASES && T[ph] <= ta) {
			out->first[ph] = k;
			out->cnt[ph][0] = cnt[0];
			out->cnt[ph][1] = cnt[1];
			ph++;
		}
		At(p, s, ua, ub, ta, xa, va);
		At(p, s, ua, ub, tb, xb, vb);
		for (ax = 0; ax < 2; ax++) {
			StepSegment *g = &out->seg[ax][k];
			double a = xa[ax] * spm[ax], e = xb[ax] * spm[ax], v0 = va[ax] * spm[ax], v1 = vb[ax] * spm[ax];
			double dl, c2, c3, sg, pend, q;
			int64_t k0, kl;
			bool dir;

			if (tb == s->total && ub >= 1) e = (double)llround(e); // ends on the target step
			dl = e - a;
			dir = dl > 0 ? true : dl < 0 ? false : prev_dir[ax];
			prev_dir[ax] = dir;
			sg = dir ? 1 : -1;
			// The cubic has to go one way: a speed the other way is a rounding hair at a turn
			if (sg * v0 < 0) v0 = 0;
			if (sg * v1 < 0) v1 = 0;
			c2 = (3 * dl - (2 * v0 + v1) * D) / (D * D);
			c3 = (-2 * dl + (v0 + v1) * D) / (D * D * D);
			g->start = start + ta;
			g->duration = tb - ta;
			g->dir = dir;
			g->p0 = sg * (a - cnt[ax]);
			g->v0 = sg * v0;
			g->a0 = 2 * sg * c2;
			g->j = 6 * sg * c3;

			// Steps it will put out, counted exactly like stepgen_fill (LoadNext / NextEdge)
			pend = StepSegPos(g, g->duration);
			q = g->p0 + STEP_EPS;
			k0 = (q < 0 ? 0 : (int64_t)q) + 1;
			kl = (int64_t)floor(pend + STEP_EPS);
			if (kl >= k0) cnt[ax] += dir ? kl - k0 + 1 : -(kl - k0 + 1);
		}
	}
	for (; ph <= SCURVE_PHASES; ph++) {
		out->first[ph] = out->n;
		out->cnt[ph][0] = cnt[0];
		out->cnt[ph][1] = cnt[1];
	}
	out->end[0] = cnt[0];
	out->end[1] = cnt[1];
	return true;
}
