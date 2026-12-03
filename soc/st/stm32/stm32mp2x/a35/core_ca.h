/*
 * Copyright (c) 2026 morp.ing
 * Copyright (c) 2026 Mario Paja
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Stand-in for CMSIS core_ca.h, which is AArch32-only. The Cube CA35 device
 * header includes it just for the register access qualifiers below; the
 * arm64 arch code handles GIC, timer and caches itself.
 */

#ifndef _STM32MP2_A35_CORE_CA_H_
#define _STM32MP2_A35_CORE_CA_H_

#include <stdint.h>
#include <zephyr/toolchain.h>

#define __I   volatile const
#define __O   volatile
#define __IO  volatile
#define __IM  volatile const
#define __OM  volatile
#define __IOM volatile

#ifndef __STATIC_INLINE
#define __STATIC_INLINE static inline
#endif

#define __NOP() __asm__ volatile("nop")
#define __WFI() __asm__ volatile("wfi")
#define __WFE() __asm__ volatile("wfe")
#define __SEV() __asm__ volatile("sev")
#define __DSB() __asm__ volatile("dsb sy" ::: "memory")
#define __DMB() __asm__ volatile("dmb sy" ::: "memory")
#define _VAL2FLD(field, value) (((uint32_t)(value) << field ## _Pos) & field ## _Msk)
#define _FLD2VAL(field, value) (((uint32_t)(value) & field ## _Msk) >> field ## _Pos)

/* AArch32 CPSR.I is bit 7, as is DAIF.I on AArch64: HAL checks (cpsr & 0x80) */
static inline uint32_t __get_CPSR(void)
{
	uint64_t daif;

	__asm__ volatile("mrs %0, daif" : "=r"(daif));
	return (uint32_t)daif;
}
#define __disable_irq() __asm__ volatile("msr daifset, #2" ::: "memory")
#define __enable_irq()  __asm__ volatile("msr daifclr, #2" ::: "memory")

#define __CLZ(x) ((uint8_t)((x) == 0U ? 32U : __builtin_clz(x)))

static inline uint32_t __RBIT(uint32_t v)
{
	uint32_t r;

	__asm__("rbit %w0, %w1" : "=r"(r) : "r"(v));
	return r;
}

#define __ISB() __asm__ volatile("isb" ::: "memory")

#endif /* _STM32MP2_A35_CORE_CA_H_ */
