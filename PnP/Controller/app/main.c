#include <inttypes.h>
#include <stdio.h>

#include "adc.h"
#include "board.h"
#include "boot.h"
#include "buttons.h"
#include "capture.h"
#include "clock.h"
#include "console.h"
#include "esp.h"
#include "fdcan.h"
#include "home.h"
#include "jog_timer.h"
#include "motion.h"
#include "mpu.h"
#include "net.h"
#include "pad.h"
#include "probe.h"
#include "pwm.h"
#include "settings.h"
#include "stepgen.h"
#include "tmc.h"
#include "trigger.h"
#include "uart.h"
#include "usb.h"

#ifdef STEPGEN_SELFTEST
#define TEST_STEPS	1000000
#define TEST_SEG	10000

uint32_t test_queued[STEP_AXES];
uint64_t test_next[STEP_AXES];

// Axis n steps at period 2+n, back to back constant rate segments, DIR flips every 100k steps.
// Drivers stay disabled.
void TestFeed() {
	uint32_t i;
	StepSegment s;

	for (i = 0; i < STEP_AXES; i++) {
		if (test_next[i] == 0) test_next[i] = StepNow() + 2 * STEP_HALF;
		while (test_queued[i] < TEST_STEPS) {
			bool dir = (test_queued[i] / TEST_SEG / 10) & 1;
			StepSegConst(&s, test_next[i], TEST_SEG, 2 + i, dir);
			if (!StepQueue(i, &s)) break;
			test_queued[i] += TEST_SEG;
			test_next[i] += s.duration;
		}
	}
}
#endif

int main(void) {
#ifdef STEPGEN_SELFTEST
	uint32_t i;
#endif

	BootInit(); // vector table is at APP_BASE, not 0x08000000
	BoardStepperSafe(); // the bootloader did it too, this covers an older one
	BoardCoilsSafe();

	ClockInit();
	MpuInit();
	BoardIoInit();

	BoardLed(0, true);
	PwmInit(); // coil drivers, all off
	ButtonsInit();

	StepInit();
	TrigInit(); // camera triggers, timed off the step generator
	StepStart();
	TmcInit(); // driver UARTs, both banks
	MotionInit();
	JogTimerInit(); // TIM7, idle until a jog starts
	SettingsBoot(); // saved settings over the built in ones, before TmcTask sets the drivers up

	setvbuf(stdout, NULL, _IONBF, 0); // Disable printf buffering
	UartInit();
	if (!UsbInit()) BoardLed(1, true); // LED1 on = no USB supply
	CanInit(); // both buses, 1M / 5M FD
	AdcInit(); // pressure sensors, not running until AdcStart()
	NetInit(); // ethernet + lwIP, 10.77.0.2
	EspInit(); // UART6 + IO expander, ESP32 left running

	while (1) {
		UsbTask();
		NetTask();
		ButtonsTask();
		ConsoleTask();
		PadTask(); // Xbox controller, off unless pad mode says otherwise
		HomeTask(); // G28 / home: sensorless homing, one axis at a time
		ProbeTask(); // G38.2 / G38.3: vacuum probe
		TmcTask(); // driver setup at boot, DIAG faults
		PwmTask(); // coil strike -> hold
		CaptureTask(); // [CAP:..] reports of camera triggers

#ifdef STEPGEN_SELFTEST
		TestFeed();

		// LED1 on = every axis did exactly TEST_STEPS with no fault
		bool done = true;
		for (i = 0; i < STEP_AXES; i++) {
			if (!StepAxisIdle(i) || StepCount(i) != TEST_STEPS) done = false;
		}
		BoardLed(1, done && StepFault() == STEP_OK);
#endif
		__WFI();
	}
}

// Any fault (the stack guard included) ends up here. Steps stop and the drivers and coils go safe
// before anything else, then a reset brings it back up with the drivers off, like a power on. Only
// registers: the stack may be what broke
void HardFault_Handler() {
	TIM6->CR1 = 0;
	DMA1_Stream0->CR &= ~DMA_SxCR_EN;
	BoardStepperSafe();
	BoardCoilsSafe();
	NVIC_SystemReset();
}
