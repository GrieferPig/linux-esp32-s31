/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_CONTROLLER_H
#define AGX_21B91_CONTROLLER_H
#include "agx_21b91_power.h"
/* Integer-only, round-to-nearest/even binary32, exact integer inputs <=2^24.
 * No kernel floating point. Public for independent differential tests.
 */
int agx21_ratio_f32(u32 numerator, u32 denominator, u32 *bits);
/* Sparse primary controller population, not a complete HWDataA constructor.
 * Native sources: setupConfig 0x84468d8 and publisher 0x84427ec (21B91).
 * initial_counter is the architectural counter captured by the caller, NOT
 * a conversion of sample-period ticks: native 0x7e0b9e8 reads CNTVCT_EL0.
 * Only verified primary fields are changed; other hardware fields preserved.
 * Must run before publication, with exclusive ownership of the destination.
 */
int agx21_write_primary_controller(u8 *hwa, size_t size,
 const struct agx21_power_tables *power, u64 initial_counter);
/* 21B91 SE policy fields with native producer and publisher both traced.
 * Sparse: not a completed HWDataA or permission to publish InitData. */
int agx21_write_se_controller_sparse(u8 *hwa, size_t size,
 const struct agx21_power_tables *power);
/* Native one-table G11P transfer curves: power at HWB+0x105c, linear
 * frequency at +0x109c. No XS curves or floating-point kernel instructions.
 * IEEE square matches the exact native powf(x,2) for captured J171 inputs;
 * parity for other inputs is not claimed as hardware validation. */
int agx21_write_transfer_tables(u8 *hwb, size_t size,
 const struct agx21_power_tables *power);
#endif
