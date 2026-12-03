# Copyright (c) 2026 morp.ing
# Copyright (c) 2026 Mario Paja
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(.)
zephyr_sources(mmu_regions.c)

# Select the CA35 variant of the Cube device header
zephyr_compile_definitions(CORE_CA35)
# Skip Cube's CMSIS-A IRQ wrapper: it clashes with hal_cortex.h and Zephyr owns the GIC
zephyr_compile_definitions(STM32MP2xx_HAL_WRAPPER_FOR_A35_H)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm64/scripts/linker.ld CACHE INTERNAL "")
