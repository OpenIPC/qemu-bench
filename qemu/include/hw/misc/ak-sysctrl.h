/*
 * Anyka AK39xx system control module: what other device models read of it.
 * See hw/misc/ak-sysctrl.c.
 */
#ifndef HW_MISC_AK_SYSCTRL_H
#define HW_MISC_AK_SYSCTRL_H

#include "hw/qdev-core.h"

#define TYPE_AK_SYSCTRL "ak-sysctrl"

/*
 * The register at @offset as the guest last wrote it: for the codec's clock
 * dividers and enables (0x08 ASIC PLL, 0x0C DAC, 0x10 ADC2), which the
 * kernel's ak39_codec.c programs here rather than in the codec.
 */
uint32_t ak_sysctrl_reg(DeviceState *dev, unsigned offset);

#endif /* HW_MISC_AK_SYSCTRL_H */
