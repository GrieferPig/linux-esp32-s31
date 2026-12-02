/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_HWDATA_H
#define AGX_21B91_HWDATA_H
#include "agx-21b91-layout.h"
#include "agx_21b91_power.h"
/* Decode a CORE_ID read only after the native power prerequisites hold.
 * This helper does not access MMIO or power hardware. SoC revision is not
 * a substitute for GPU identity. Values correspond to native match tables. */
enum agx21_g11_variant { AGX21_G11_A0=1, AGX21_G11_B0=3 };
int agx21_g11_variant(u32 core_id, enum agx21_g11_variant *variant);
/* Exact first step of 21B91 publisher: save HWA+0x4338 qword, zero
 * 0x4358 bytes, restore that qword. Not a complete policy builder. */
int agx21_reset_native_hwa(u8 *hwa,size_t hwa_size);
/* J171 initial no-override performance-boost fields, after native reset. */
int agx21_write_j171_perf_boost_defaults(u8 *hwa,size_t hwa_size);
/* Native 31-entry IO resource table, HWB+0x640, stride 0x20.
 * This serializes mapping requests; it does not map or touch device memory.
 * Preserve all unrelated HWData fields: NOT a complete HWData constructor.
 */
int agx21_write_native_iomaps(u8 *hwb,size_t size,u32 core_id,
 u64 sgx_pa,u64 fender_pa,u64 sw_interrupt_pa);
/* Native 0x845ebac Region C policy mirror. Must be called only after the
 * corresponding HWDataA range has been fully populated; this is one field
 * family, not a complete Region C constructor or a publication check. */
int agx21_copy_region_c_policy(u8 *region_c,size_t region_c_size,
 const u8 *hardware_a,size_t hardware_a_size);
/* Native G11 variants' vtable+0x978 resolves to 0x8410d24: clear 0x6e0
 * bytes at HWA+0x3aa0, then 0x845ebac mirrors HWA+0x3aa4 to C+0xcc. */
int agx21_prepare_region_c_mirror(u8 *region_c,size_t region_c_size,
 u8 *hardware_a,size_t hardware_a_size);
/* Publisher C+0x7d4/+0x7d8 from G11P +0x1d70/+0x1d6c.
 * Callers supply the actual post-ADT values; J171's absent properties
 * select the native 100/100 defaults. Not a whole-C constructor. */
int agx21_write_region_c_keepalive(u8 *region_c,size_t region_c_size,
 u32 perf_threshold,u32 off_threshold);
/* Region C timing triple after native firmware-state setup/override selection.
 * Captured J171 no-override inputs are 0, 40 and 5 respectively. */
int agx21_write_region_c_timing(u8 *region_c,size_t region_c_size,
 u32 idle_off_ms,u32 fender_idle_off_ms,u32 early_wake_ms);
/* Verified no-setter late-publication zeros from 0x8460870 and G11P
 * configureDevice. Leaves property-dependent C+0x34/+0x5e untouched. */
int agx21_write_region_c_late_defaults(u8 *region_c,size_t region_c_size);
/* Initial no-setter C+0x88: 100*(effective G11P perf-state count - 1).
 * J171 G11P identity decoder leaves DVMR disabled; raw count is effective. */
int agx21_write_region_c_perf_range(u8 *region_c,size_t region_c_size,
 u32 perf_states);
/* G11P model-slow flag feeds HWB+2668, then late C+0x5e.
 * Captured J171 ADT lacks model-slow, so initial values are both one. */
int agx21_write_j171_model_slow_policy(u8 *hwb,size_t hwb_size,
 u8 *region_c,size_t region_c_size,int model_slow);
/* Initial 21B91 C+0x74/+0x78/+0x7c from setup + three indexed
 * 0x8442e94 calls; requires strictly increasing native MHz table. */
int agx21_write_j171_initial_target_policy(u8 *region_c,size_t region_c_size,
 const struct agx21_power_tables *power);
/* Native 0x845ebac copies firmware-object +6376..+6431 to C+0x8c.
 * Source must be the fully initialized, post-override firmware snapshot;
 * this routine does not infer the first-publish values or permit InitData. */
int agx21_copy_region_c_idleoff(u8 *region_c,size_t region_c_size,
 const u8 *firmware,size_t firmware_size);
/* Sparse first-publication power-request writes from initialized firmware
 * state. Caller must own a zeroed 0x1e8 reservation, have populated HWA,
 * and separately prove the J171 zone gate is clear. Not a full graph. */
int agx21_copy_j171_power_request_policy(u8 *power,size_t power_size,
 const u8 *firmware,size_t firmware_size,const u8 *hwa,size_t hwa_size);
/* Minimal no-override J171 differential: publish only three independently
 * proven first-publisher words, leaving all unproven power fields untouched. */
int agx21_write_j171_power_request_core(u8 *power,size_t power_size,
 const u8 *firmware,size_t firmware_size);
/* Native 0x844f26c dictionary callback: one validated sensor-index update.
 * group 0/1 selects HWA+4712/+4716 and power+108/+112. A cleared status
 * removes the mapping; a set status installs the supplied clvr_ce index. */
int agx21_power_request_sensor_update(u8 *power,size_t power_size,
 const u8 *hwa,size_t hwa_size,u32 group,u32 sensor_index,
 u32 clvr_ce_index,int clear_status);
/* 21B91 kernel 0x84431ec writes these HWB bases and Region C defaults
 * during initialization. Deliberately do not infer the first two HWB qwords
 * from the XS driver: their native source is a separate kernel constant. */
int agx21_write_native_bootstrap_fields(u8 *hwb,size_t hwb_size,
 u8 *region_c,size_t region_c_size);
/* Opt-in BadApple-style power-mode experiment for J171 firmware ABI.
 * These are J171 HWB offsets, not the XS offsets. Not native iOS policy. */
int agx21_write_badapple_power_mode(u8 *hwb,size_t hwb_size);
/* ChinookV2 21B91 publication control words. Does not populate the
 * board-dependent capability vectors or the rest of HWDataB. */
int agx21_write_native_hwb_controls(u8 *hwb,size_t size,u32 sample_ms);
/* Native G11 capability provider 0x8469e30 and HWB publisher 0x8460870.
 * sgx_4018 must be read only after the SGX power domain is active. */
int agx21_write_native_slot_masks(u8 *hwb,size_t size,u32 sgx_4018);
/* Native publisher 0x845ebac copies AGXArmFirmware a1+5480..5559 into
 * HWDataA's tail (non-linear 8-byte ordering). The legacy function/argument
 * name says "accelerator", but this buffer is FIRMWARE-OBJECT state, not
 * the separate G11P accelerator at *(a1+496). No value is guessed. */
int agx21_copy_native_accelerator_policy(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size);
/* Publisher's HWA+5264..15007 resource-map clear and three direct
 * G11P-source stores. Conditional indexed entries are NOT populated. */
int agx21_begin_native_resource_map(u8 *hwa,size_t hwa_size,
 const u8 *g11p,size_t g11p_size);
/* G11P 21B91 third-branch MtrPolynomGFX parser plus indexed HWA
 * publisher, for an explicit, captured PMGR OSData payload. This does not
 * derive the live PMGR register values or permit InitData publication. */
int agx21_write_j171_polynomial_map(u8 *hwa,size_t hwa_size,
 const u8 *pmgr_data,size_t pmgr_size);
/* Exact direct table mirrors from the 21B91 InitData publisher. Source is
 * initialized AGXArmFirmware state; legacy API name is misleading. */
int agx21_copy_native_accelerator_tables(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size);
/* G11P vtable+0x948 produces a 32-byte fast-die0 source record. This J171
 * specialization uses the exact captured 21B91 ADT values/defaults; the
 * native accelerator sensor mask is an explicit input, never guessed. */
int agx21_write_j171_fast_die0(u8 *dst,size_t size,u64 native_sensor_mask);
/* G11P vtable+0x950: source qword, J171 default sochot temperature, then
 * 256 zeroed bytes. This is an accelerator source, not HWDataA itself. */
int agx21_write_j171_sochot_source(u8 *dst,size_t size,u64 native_sensor_mask);
/* Native setup's +0x950 output in firmware state at +5848; duplicate +6116. */
int agx21_init_j171_sochot_tables(u8 *accelerator,size_t size,u64 native_sensor_mask);
/* 21B91 publisher mirrors the 12-byte sochot prefix from initialized
 * AGXArmFirmware state +5848, then writes HWA+4748=1. Sparse publication:
 * it neither initializes the source nor constructs the rest of HWDataA. */
int agx21_copy_native_sochot_prefix(u8 *hwa,size_t hwa_size,
 const u8 *firmware,size_t firmware_size);
/* Native firmware-state first table from zero-initialized v157..v172. */
int agx21_init_j171_fast_die0_table(u8 *accelerator,size_t size);
/* J171 configureDevice source for G11P vtable+0xac0 (sample period=16). */
int agx21_write_j171_sample_period(u8 *accelerator,size_t size);
/* Native publisher +2216..+2364, sparse stores and exact fallbacks.
 * Caller must supply initialized iPad AGXArmFirmware state; this does not
 * manufacture the source object or certify complete HWDataA policy. */
int agx21_copy_native_fast_die0_policy(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size);
/* Captured J171 initial no-runtime-override firmware-state source at
 * +4752..+4867. Live sensor mask, state count and min-duty are inputs. */
int agx21_init_j171_fast_die0_control(u8 *firmware,size_t size,
 u64 native_sensor_mask,u32 states,u32 min_duty);
#endif
