#ifndef _TRIGGER_H_
#define _TRIGGER_H_

#include <stdbool.h>
#include <inttypes.h>

// Camera triggers, timed on the step generator's timeline so a capture lands at an exact point of
// a move. TRIGGER1 (PB7, TIM4_CH2) = camera 0, TRIGGER2 (PC8, TIM8_CH3) = camera 1. Each goes to a
// DS90UB954 GPIO, over the FPD-Link back channel to the camera's DS90UB953 GPIO3, into the AR0234
// TRIGGER. The back channel adds ~1.5us and ~0.7us of jitter (954 datasheet 7.4.13.5, 50Mbps) and
// wants each level held >= ~1.2us (input under 416kHz).
//
// Times are clocks of the 260MHz timer clock on the step timeline: tick * TRIG_TICK_CLK + a fraction,
// where tick n is the n-th word the step DMA writes to the pins. A queued pulse is armed by the step
// DMA interrupt once it's under ~1.2ms away: a one-pulse timer is started and the exact delay is
// worked out from where the DMA is right then, so it fires on the timer clock, not when code runs.

#define TRIG_CAMS		2
#define TRIG_QUEUE		64		// pulses waiting per camera, power of 2
#define TRIG_TICK_CLK	(CLOCK_TIM_APB1_HZ / STEP_TICK_HZ)	// needs clock.h + stepgen.h where it's used
#define TRIG_WIDTH_MAX	10000	// us

// What happened to a queued pulse (TrigEventGet)
#define TRIG_FIRED		0
#define TRIG_MISSED		1	// came up too late to arm (step generator restarted under it)
#define TRIG_DROPPED	2	// stopped before it fired (fault, M112, abort)

typedef struct {
	uint16_t width_us;		// pulse width, 2 - TRIG_WIDTH_MAX
	uint8_t active_high;	// 1 = idle low, pulse high
} TrigConfig;

typedef struct {
	uint16_t ref;			// what TrigQueue was given
	uint8_t status;
} TrigEvent;

extern TrigConfig trig_config;

void TrigInit();
void TrigApply();									// trig_config polarity onto the pins, only while TrigIdle
bool TrigQueue(uint8_t cam, uint64_t at, uint16_t ref);	// false if the camera's queue is full
// Takes back the newest pulses at or after 'from', returns how many. Only for ones that can't be armed
// yet (further away than the arming window, a G1 E junction re-timing them)
uint32_t TrigUnqueue(uint8_t cam, uint64_t from);
uint32_t TrigFree(uint8_t cam);
bool TrigIdle();									// nothing queued or firing
bool TrigEventGet(TrigEvent *e);					// main loop: fired / missed / dropped, oldest first
void TrigFire(uint8_t cam);							// diags: one pulse now, no step timeline

// Step generator side (stepgen.c)
void TrigService();		// DMA interrupt, after the refill
void TrigStop();		// stopped or restarting: pulses off, queues dropped (any context)

#endif
