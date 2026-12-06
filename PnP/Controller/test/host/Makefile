CC = gcc
CFLAGS = -std=c11 -O2 -Wall -Wextra -Werror -I../../drivers -I../../app
SRC = test_stepgen_fill.c ../../drivers/stepgen_fill.c ../../app/scurve.c ../../app/motion.c ../../app/arc.c

test_stepgen_fill: $(SRC) ../../drivers/stepgen_fill.h ../../app/scurve.h ../../app/motion.h
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

JOG_SRC = test_jog.c ../../app/jog.c ../../drivers/stepgen_fill.c ../../app/scurve.c ../../app/motion.c ../../app/arc.c

test_jog: $(JOG_SRC) ../../app/jog.h ../../drivers/stepgen_fill.h ../../app/motion.h
	$(CC) $(CFLAGS) -I../../platform -o $@ $(JOG_SRC) -lm

JUNC_SRC = test_junction.c ../../drivers/stepgen_fill.c ../../app/scurve.c ../../app/motion.c ../../app/arc.c

test_junction: $(JUNC_SRC) ../../drivers/stepgen_fill.h ../../app/scurve.h ../../app/motion.h
	$(CC) $(CFLAGS) -o $@ $(JUNC_SRC) -lm

PROBE_SRC = test_probe.c ../../app/probe_detect.c

test_probe: $(PROBE_SRC) ../../app/probe_detect.h
	$(CC) $(CFLAGS) -o $@ $(PROBE_SRC) -lm

PWM_SRC = test_pwm.c ../../drivers/pwm_profile.c

test_pwm: $(PWM_SRC) ../../drivers/pwm.h ../../drivers/pwm_hw.h
	$(CC) $(CFLAGS) -I../../platform -o $@ $(PWM_SRC) -lm

SCT_SRC = test_scurve_time.c ../../app/scurve.c

test_scurve_time: $(SCT_SRC) ../../app/scurve.h
	$(CC) $(CFLAGS) -o $@ $(SCT_SRC) -lm

CAP_SRC = test_capture.c ../../app/capture.c ../../app/motion.c ../../app/arc.c ../../app/scurve.c ../../drivers/stepgen_fill.c

test_capture: $(CAP_SRC) ../../app/capture.h ../../app/motion.h ../../drivers/trigger.h
	$(CC) $(CFLAGS) -I../../platform -o $@ $(CAP_SRC) -lm

ARC_SRC = test_arc.c ../../app/arc.c ../../app/motion.c ../../app/scurve.c ../../drivers/stepgen_fill.c

test_arc: $(ARC_SRC) ../../app/arc.h ../../app/motion.h ../../app/scurve.h ../../drivers/stepgen_fill.h
	$(CC) $(CFLAGS) -o $@ $(ARC_SRC) -lm

run: test_stepgen_fill test_junction test_probe test_jog test_pwm test_scurve_time test_capture test_arc
	./test_stepgen_fill
	./test_junction
	./test_probe
	./test_jog
	./test_pwm
	./test_scurve_time
	./test_capture
	./test_arc

arc: test_arc
	./test_arc

probe: test_probe
	./test_probe

junction: test_junction
	./test_junction

jog: test_jog
	./test_jog

pwm: test_pwm
	./test_pwm

scurve_time: test_scurve_time
	./test_scurve_time

capture: test_capture
	./test_capture

clean:
	rm -f test_stepgen_fill test_stepgen_fill.exe test_junction test_junction.exe test_probe test_probe.exe test_jog test_jog.exe test_pwm test_pwm.exe test_scurve_time test_scurve_time.exe test_capture test_capture.exe test_arc test_arc.exe

.PHONY: run arc probe junction jog pwm scurve_time capture clean
