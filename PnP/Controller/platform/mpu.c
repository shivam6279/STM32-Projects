#include "mpu.h"
#include "stm32h7xx.h"

extern uint32_t __dma_buf_region_start__;
extern uint32_t __stack_guard__;

void MpuInit() {
	ARM_MPU_Disable();

	// Region 0: DMA buffers (step, ADC, ethernet), 32KB, normal non-cacheable (TEX=1 C=0 B=0), no exec
	ARM_MPU_SetRegion(ARM_MPU_RBAR(0, (uint32_t)&__dma_buf_region_start__),
		ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 0, 0, 0, 0x00, ARM_MPU_REGION_SIZE_32KB));

	// Region 1: stack guard, 256B (_Stack_Guard_Size, sections.ld) under the stack, no access.
	// A stack overflow faults here instead of running into .noinit / .bss
	ARM_MPU_SetRegion(ARM_MPU_RBAR(1, (uint32_t)&__stack_guard__),
		ARM_MPU_RASR(1, ARM_MPU_AP_NONE, 1, 0, 0, 0, 0x00, ARM_MPU_REGION_SIZE_256B));

	ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk); // default map for everything else

	SCB_EnableICache();
	SCB_EnableDCache();
}
