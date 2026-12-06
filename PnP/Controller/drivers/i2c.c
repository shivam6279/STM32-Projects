#include "i2c.h"
#include "clock.h"
#include "pins.h"
#include "stm32h7xx.h"

#define TIMEOUT_MS 5

// Kernel clock = PCLK1 130MHz (I2C123SEL reset value). PRESC 12 -> 100ns ticks.
// SCLL 5.5us, SCLH 4.5us, SDADEL 0.5us, SCLDEL 1.3us -> ~95kHz with the sync delays
#define TIMING ((12u << I2C_TIMINGR_PRESC_Pos) | (12u << I2C_TIMINGR_SCLDEL_Pos) | (5u << I2C_TIMINGR_SDADEL_Pos) | \
	(44u << I2C_TIMINGR_SCLH_Pos) | (54u << I2C_TIMINGR_SCLL_Pos))

void I2cInit() {
	RCC->APB1LENR |= RCC_APB1LENR_I2C3EN;
	(void)RCC->APB1LENR;

	I2C3->CR1 = 0;
	I2C3->TIMINGR = TIMING;
	I2C3->CR1 = I2C_CR1_PE; // analog filter on, no interrupts
}

// Half an SCL period at ~95kHz. DWT cycle counter is started by StepInit
static void HalfBit() {
	uint32_t t = DWT->CYCCNT;
	while (DWT->CYCCNT - t < CLOCK_SYSCLK_HZ / 200000);
}

static void Scl(bool high) {
	PIN_I2C_MAIN_SCL_PORT->BSRR = high ? PIN_I2C_MAIN_SCL_MASK : PIN_I2C_MAIN_SCL_MASK << 16;
	HalfBit();
}

static void Sda(bool high) {
	PIN_I2C_MAIN_SDA_PORT->BSRR = high ? PIN_I2C_MAIN_SDA_MASK : PIN_I2C_MAIN_SDA_MASK << 16;
	HalfBit();
}

// A slave stuck mid byte holds SDA low. Clock it out (9 SCL pulses) and send a STOP.
// Pins are already open drain, just swap AF -> GPIO output and back.
static void BusClear() {
	uint32_t i;

	Scl(true);
	Sda(true);
	PIN_I2C_MAIN_SCL_PORT->MODER &= ~(3u << (2 * PIN_I2C_MAIN_SCL_NUM));
	PIN_I2C_MAIN_SCL_PORT->MODER |= 1u << (2 * PIN_I2C_MAIN_SCL_NUM);
	PIN_I2C_MAIN_SDA_PORT->MODER &= ~(3u << (2 * PIN_I2C_MAIN_SDA_NUM));
	PIN_I2C_MAIN_SDA_PORT->MODER |= 1u << (2 * PIN_I2C_MAIN_SDA_NUM);

	for (i = 0; i < 9 && !(PIN_I2C_MAIN_SDA_PORT->IDR & PIN_I2C_MAIN_SDA_MASK); i++) {
		Scl(false);
		Scl(true);
	}
	// STOP: SDA low -> high with SCL high
	Scl(false);
	Sda(false);
	Scl(true);
	Sda(true);

	PIN_I2C_MAIN_SCL_PORT->MODER |= 2u << (2 * PIN_I2C_MAIN_SCL_NUM);
	PIN_I2C_MAIN_SCL_PORT->MODER &= ~(1u << (2 * PIN_I2C_MAIN_SCL_NUM));
	PIN_I2C_MAIN_SDA_PORT->MODER |= 2u << (2 * PIN_I2C_MAIN_SDA_NUM);
	PIN_I2C_MAIN_SDA_PORT->MODER &= ~(1u << (2 * PIN_I2C_MAIN_SDA_NUM));
}

// PE off clears the state machine and flags. Clear the bus too if SDA is stuck low
static bool Fail() {
	I2C3->CR1 &= ~I2C_CR1_PE;
	while (I2C3->CR1 & I2C_CR1_PE);
	if (!(PIN_I2C_MAIN_SDA_PORT->IDR & PIN_I2C_MAIN_SDA_MASK)) BusClear();
	I2C3->CR1 |= I2C_CR1_PE;
	return false;
}

// Wait for a flag, false on NACK, lost arbitration, bus error or timeout
static bool WaitFlag(uint32_t flag) {
	uint32_t t = Millis();
	while (!(I2C3->ISR & flag)) {
		if (I2C3->ISR & (I2C_ISR_NACKF | I2C_ISR_ARLO | I2C_ISR_BERR)) return false;
		if (Millis() - t > TIMEOUT_MS) return false;
	}
	return true;
}

static bool Stop() {
	if (!WaitFlag(I2C_ISR_STOPF)) return false;
	I2C3->ICR = I2C_ICR_STOPCF;
	return true;
}

static bool Idle() {
	uint32_t t = Millis();
	while (I2C3->ISR & I2C_ISR_BUSY) {
		if (Millis() - t > TIMEOUT_MS) return false;
	}
	I2C3->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_ARLOCF | I2C_ICR_BERRCF;
	return true;
}

bool I2cWrite(uint8_t addr, const uint8_t *buf, uint8_t len) {
	uint8_t i;

	if (!Idle()) return Fail();
	I2C3->CR2 = (addr << 1) | (len << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
	for (i = 0; i < len; i++) {
		if (!WaitFlag(I2C_ISR_TXIS)) return Fail();
		I2C3->TXDR = buf[i];
	}
	if (!Stop()) return Fail();
	return true;
}

bool I2cReadReg(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
	uint8_t i;

	if (!Idle()) return Fail();
	I2C3->CR2 = (addr << 1) | (1 << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
	if (!WaitFlag(I2C_ISR_TXIS)) return Fail();
	I2C3->TXDR = reg;
	if (!WaitFlag(I2C_ISR_TC)) return Fail();

	I2C3->CR2 = (addr << 1) | I2C_CR2_RD_WRN | (len << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
	for (i = 0; i < len; i++) {
		if (!WaitFlag(I2C_ISR_RXNE)) return Fail();
		buf[i] = I2C3->RXDR;
	}
	if (!Stop()) return Fail();
	return true;
}
