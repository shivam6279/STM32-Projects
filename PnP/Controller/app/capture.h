#ifndef _CAPTURE_H_
#define _CAPTURE_H_

#include <stdbool.h>
#include <inttypes.h>
#include "motion.h"
#include "trigger.h"

// Camera captures at points of a move (M240 + the next G0 / G1 / G2 / G3). Each point is a distance
// along the move's path from its start (mm along X Y Z, along the curve for an arc, degrees for a
// rotary only move, like F). When the move
// is planned, every distance becomes an exact time on its S-curve and a trigger pulse is queued for
// it (trigger.h), so it fires as the head passes that point, whatever the speed settings are. A G1 E
// junction into the next move re-plans the end of this one: those captures get re-timed on it.
// After each one the port that asked gets
//   [CAP:P<cam> n:<index> d:<mm> X:<mm> Y:<mm> ... fired|missed|dropped]
// with the planned position of every axis in the move at that point (on the arc for G2 / G3).

#define CAP_MAX		TRIG_QUEUE	// per camera per move
#define CAP_SLACK_DEFAULT	0.0125f	// mm, one X / Y step
#define CAP_SLACK_MAX		1.0f

// A capture up to this far past the end of its move (mm, M241 S) is taken as at the end: a host
// working the distances out from a rounded position is a fraction of a step off. Saved with M500
extern float capture_slack;

typedef struct {
	uint8_t n[TRIG_CAMS];
	float d[TRIG_CAMS][CAP_MAX];
} CaptureList;

void CaptureClear(CaptureList *l);
bool CapturePending(const CaptureList *l);
bool CaptureAdd(CaptureList *l, uint8_t cams, float d);	// cams = bit per camera, false if full / bad
// MotionMoveExit with the captures in l: MOTION_CHECK if they don't fit the move (CaptureWhy), MOTION_BUSY
// while the trigger queues are too full. Reports go to console port 'port'
uint8_t CaptureMove(uint8_t port, CaptureList *l, const float *target, uint8_t mask, float feed, float exit);
// Same for an arc (MotionArc)
uint8_t CaptureArc(uint8_t port, CaptureList *l, float x, float y, float ci, float cj, bool ccw, float feed, float exit, MotionArcInfo *info);
const char *CaptureWhy();
uint32_t CaptureGapUs();		// least time between two captures on one camera
void CaptureTask();				// main loop: the [CAP:..] reports

#endif
