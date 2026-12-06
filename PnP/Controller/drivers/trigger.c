#include "trigger.h"
#include "board.h"
#include "clock.h"
#include "stepgen.h"
#include "stm32h7xx.h"

#include <stdatomic.h>

// TIM4 is on APB1, TIM8 on APB2. Both prescalers are /2, so both timer clocks are 2 x 130MHz.
// TODO RM0468 ref, same as CLOCK_TIM_APB1_HZ
_Static_assert(CLOCK_PCLK1_HZ == CLOCK_PCLK2_HZ, "TIM4 and TIM8 need the same timer clock");
_Static_assert(CLOCK_TIM_APB1_HZ % STEP_TICK_HZ == 0, "whole timer clocks per step tick");

#define WINDOW_TICKS	1200	// armed once it's this close: the refill runs every STEP_HALF ticks, so
								// every pulse is seen at least once inside the window
#define LATE_TICKS		3		// closer than this when looked at = can't be armed in time
#define LAG_CLK			0		// timer start -> DMA position read, constant. Calibrate from the reports if it matters
#define EV_LEN			256		// power of 2
#define AF_TIM4			2		// PB7 = TIM4_CH2
#define AF_TIM8			3		// PC8 = TIM8_CH3 (TIM3_CH3 there is PWM7's timer)
#define OC_FORCE_LOW	4		// OCxM: OCxREF forced inactive
#define OC_PWM2			7		// OCxM: inactive while CNT < CCR, active after

_Static_assert(WINDOW_TICKS > 2 * STEP_HALF, "a pulse could slip between two refills");

typedef struct {
	TIM_TypeDef *tim;
	volatile uint32_t *ccr;
	volatile uint32_t *ccmr;
	uint32_t oc_pos, oc_msk;	// OCxM field in ccmr
	uint32_t cce, ccp;			// CCER enable / polarity
} cam_hw;

static const cam_hw hw[TRIG_CAMS] = {
	{ TIM4, &TIM4->CCR2, &TIM4->CCMR1, TIM_CCMR1_OC2M_Pos, TIM_CCMR1_OC2M_Msk, TIM_CCER_CC2E, TIM_CCER_CC2P },
	{ TIM8, &TIM8->CCR3, &TIM8->CCMR2, TIM_CCMR2_OC3M_Pos, TIM_CCMR2_OC3M_Msk, TIM_CCER_CC3E, TIM_CCER_CC3P },
};

typedef struct {
	uint64_t at;
	uint16_t ref;
} entry;

TrigConfig trig_config = { 100, 1 };

static entry q[TRIG_CAMS][TRIG_QUEUE];
static volatile uint32_t q_head[TRIG_CAMS], q_tail[TRIG_CAMS];	// main adds at head, the interrupt takes from tail
static volatile bool armed[TRIG_CAMS];
static uint16_t armed_ref[TRIG_CAMS];
static TrigEvent ev[EV_LEN];
static volatile uint32_t ev_head, ev_tail;

static void Event(uint16_t ref, uint8_t status) {
	if (ev_head - ev_tail >= EV_LEN) return; // nobody reading, the oldest win
	ev[ev_head & (EV_LEN - 1)] = (TrigEvent){ ref, status };
	atomic_thread_fence(memory_order_release);
	ev_head++;
}

static void Mode(const cam_hw *h, uint32_t m) {
	*h->ccmr = (*h->ccmr & ~h->oc_msk) | (m << h->oc_pos);
}

static void PinAf(GPIO_TypeDef *port, uint32_t n, uint32_t af) {
	port->AFR[n / 8] = (port->AFR[n / 8] & ~(0xFu << ((n % 8) * 4))) | (af << ((n % 8) * 4));
	port->OTYPER &= ~(1u << n);
	port->OSPEEDR |= 3u << (n * 2);
	port->MODER = (port->MODER & ~(3u << (n * 2))) | (2u << (n * 2));
}

void TrigApply() {
	uint8_t c;
	if (!TrigIdle()) return;
	for (c = 0; c < TRIG_CAMS; c++) {
		const cam_hw *h = &hw[c];
		h->tim->CCER = h->cce | (trig_config.active_high ? 0 : h->ccp);
	}
}

// Timers idle with the outputs forced inactive, then the pins over to them (the sheet has TRIGGER1 as
// an output low and TRIGGER2 as an input, either way nothing glitches high)
void TrigInit() {
	uint8_t c;

	RCC->APB1LENR |= RCC_APB1LENR_TIM4EN;
	RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
	(void)RCC->APB2ENR;

	for (c = 0; c < TRIG_CAMS; c++) {
		const cam_hw *h = &hw[c];
		TIM_TypeDef *t = h->tim;
		t->CR1 = 0;
		t->CR2 = 0;
		t->SMCR = 0;
		t->DIER = 0;
		Mode(h, OC_FORCE_LOW);
		t->CCER = h->cce | (trig_config.active_high ? 0 : h->ccp);
	}
	TIM8->BDTR = TIM_BDTR_MOE; // advanced timer: outputs only drive with MOE
	PinAf(PIN_TRIGGER1_PORT, PIN_TRIGGER1_NUM, AF_TIM4);
	PinAf(PIN_TRIGGER2_PORT, PIN_TRIGGER2_NUM, AF_TIM8);
}

bool TrigQueue(uint8_t cam, uint64_t at, uint16_t ref) {
	uint32_t h;

	if (cam >= TRIG_CAMS) return false;
	h = q_head[cam];
	if (h - q_tail[cam] >= TRIG_QUEUE) return false;
	q[cam][h & (TRIG_QUEUE - 1)] = (entry){ at, ref };
	atomic_thread_fence(memory_order_release);
	q_head[cam] = h + 1;
	return true;
}

uint32_t TrigUnqueue(uint8_t cam, uint64_t from) {
	uint32_t pm, h, n = 0;

	if (cam >= TRIG_CAMS) return 0;
	pm = __get_PRIMASK();
	__disable_irq();
	h = q_head[cam];
	while (h != q_tail[cam] && q[cam][(h - 1) & (TRIG_QUEUE - 1)].at >= from) {
		h--;
		n++;
	}
	q_head[cam] = h;
	__set_PRIMASK(pm);
	return n;
}

uint32_t TrigFree(uint8_t cam) {
	return cam < TRIG_CAMS ? TRIG_QUEUE - (q_head[cam] - q_tail[cam]) : 0;
}

bool TrigIdle() {
	uint8_t c;
	for (c = 0; c < TRIG_CAMS; c++) {
		if (armed[c] || q_head[c] != q_tail[c] || (hw[c].tim->CR1 & TIM_CR1_CEN)) return false;
	}
	return true;
}

bool TrigEventGet(TrigEvent *e) {
	if (ev_tail == ev_head) return false;
	atomic_thread_fence(memory_order_acquire);
	*e = ev[ev_tail & (EV_LEN - 1)];
	ev_tail++;
	return true;
}

// Timer clock now, on the step timeline (only inside the step DMA interrupt)
static uint64_t Now() {
	uint64_t tick;
	uint32_t clk;
	StepOutPos(&tick, &clk);
	return tick * TRIG_TICK_CLK - TRIG_TICK_CLK + clk;
}

// One-pulse: CNT counts at clock / div from 0, the output goes active at CCR and back at ARR, where
// the counter stops. It's started first and the delay measured right after, so the code in between
// doesn't count. True = done with this entry (armed, or too late)
static bool Arm(uint8_t c) {
	const cam_hw *h = &hw[c];
	TIM_TypeDef *t = h->tim;
	entry *e = &q[c][q_tail[c] & (TRIG_QUEUE - 1)];
	int64_t d = (int64_t)(e->at - Now());
	uint32_t w = trig_config.width_us * (uint32_t)TRIG_TICK_CLK, div, cnt;

	if (d < LATE_TICKS * TRIG_TICK_CLK) {
		Event(e->ref, TRIG_MISSED);
		return true;
	}
	if (d > WINDOW_TICKS * TRIG_TICK_CLK) return false;

	div = (uint32_t)(d + w) / 0xFF00 + 1; // delay + width in 16 bits, a little spare for the delay shrinking
	t->CR1 = 0;
	t->PSC = div - 1;
	t->ARR = 0xFFFF;
	*h->ccr = 0xFFFF;
	t->EGR = TIM_EGR_UG; // PSC loaded, CNT = 0
	t->SR = 0;
	Mode(h, OC_PWM2);
	t->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
	d = (int64_t)(e->at - Now()) - LAG_CLK;

	cnt = ((uint32_t)d + div / 2) / div;
	if (cnt < 1) cnt = 1;
	*h->ccr = cnt;
	t->ARR = cnt + (w + div - 1) / div;
	armed_ref[c] = e->ref;
	armed[c] = true;
	return true;
}

void TrigService() {
	uint8_t c;

	for (c = 0; c < TRIG_CAMS; c++) {
		if (armed[c]) {
			if (hw[c].tim->CR1 & TIM_CR1_CEN) continue; // still waiting / high
			armed[c] = false;
			Event(armed_ref[c], TRIG_FIRED);
		}
		while (q_tail[c] != q_head[c]) {
			atomic_thread_fence(memory_order_acquire);
			if (!Arm(c)) break;
			q_tail[c]++;
			if (armed[c]) break;
		}
	}
}

void TrigStop() {
	uint32_t pm = __get_PRIMASK();
	uint8_t c;

	__disable_irq(); // a DIAG fault can stop it in the middle of a stop from main
	for (c = 0; c < TRIG_CAMS; c++) {
		const cam_hw *h = &hw[c];
		h->tim->CR1 = 0;
		Mode(h, OC_FORCE_LOW);
		if (armed[c]) {
			armed[c] = false;
			Event(armed_ref[c], h->tim->CNT >= *h->ccr ? TRIG_FIRED : TRIG_DROPPED);
		}
		while (q_tail[c] != q_head[c]) {
			Event(q[c][q_tail[c] & (TRIG_QUEUE - 1)].ref, TRIG_DROPPED);
			q_tail[c]++;
		}
	}
	__set_PRIMASK(pm);
}

void TrigFire(uint8_t cam) {
	const cam_hw *h;
	TIM_TypeDef *t;
	uint32_t w;

	if (cam >= TRIG_CAMS || !TrigIdle()) return;
	h = &hw[cam];
	t = h->tim;
	w = trig_config.width_us * (uint32_t)TRIG_TICK_CLK;
	t->CR1 = 0;
	t->PSC = w / 0xFF00;
	t->ARR = 0xFFFF;
	*h->ccr = 1;
	t->EGR = TIM_EGR_UG;
	t->ARR = 1 + w / (t->PSC + 1);
	Mode(h, OC_PWM2);
	t->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
}
