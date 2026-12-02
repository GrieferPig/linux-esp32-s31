/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/slab.h>
#include "agx_21b91_power.h"

int agx21_read_power_tables(struct device *dev, struct agx21_power_tables *out)
{
 struct device_node *np = dev->of_node;
 const char *build;
 u32 *scratch, *core, *sram;
 u32 n, tables, words, i, t, c;
 u32 policy[AGX21_POLICY_WORDS] = {0};
 u64 present = 0;
 static const char *const policy_names[AGX21_POLICY_WORDS] = {
  "apple,g11-policy-gpu-device-max-power",
  "apple,g11-policy-gpu-max-power",
  "apple,g11-policy-gpu-perf-base-pstate",
  "apple,g11-policy-gpu-perf-filter-drop-threshold",
  "apple,g11-policy-gpu-perf-filter-time-constant",
  "apple,g11-policy-gpu-perf-filter-time-constant2",
  "apple,g11-policy-gpu-perf-integral-gain",
  "apple,g11-policy-gpu-perf-integral-gain2",
  "apple,g11-policy-gpu-perf-integral-min-clamp",
  "apple,g11-policy-gpu-perf-limiter-filter-time-constant",
  "apple,g11-policy-gpu-perf-proportional-gain",
  "apple,g11-policy-gpu-perf-proportional-gain2",
  "apple,g11-policy-gpu-power-sample-period",
  "apple,g11-policy-gpu-ppm-filter-time-constant-ms",
  "apple,g11-policy-gpu-ppm-ki",
  "apple,g11-policy-gpu-ppm-kp",
  "apple,g11-policy-gpu-pwr-integral-gain",
  "apple,g11-policy-gpu-pwr-integral-min-clamp",
  "apple,g11-policy-gpu-pwr-min-duty-cycle",
  "apple,g11-policy-gpu-pwr-proportional-gain",
  "apple,g11-policy-gpu-pwr-sample-period-aic-clks",
  "apple,g11-policy-gpu-avg-power-filter-tc-ms",
  "apple,g11-policy-gpu-avg-power-input-filter-tc",
  "apple,g11-policy-gpu-avg-power-ki",
  "apple,g11-policy-gpu-avg-power-ki-only",
  "apple,g11-policy-gpu-avg-power-kp",
  "apple,g11-policy-gpu-avg-power-min-duty-cycle",
  "apple,g11-policy-gpu-avg-power-target-filter-tc",
  "apple,g11-policy-gpu-fast-die0-sensor-mask",
  "apple,g11-policy-gpu-fender-idle-off-delay-ms",
  "apple,g11-policy-gpu-perf-boost-ce-step",
  "apple,g11-policy-gpu-perf-boost-min-util",
  "apple,g11-policy-gpu-perf-reset-iters",
  "apple,g11-policy-gpu-power-zone-filter-tc-0",
  "apple,g11-policy-gpu-power-zone-filter-tc-1",
  "apple,g11-policy-gpu-power-zone-filter-tc-2",
  "apple,g11-policy-gpu-power-zone-filter-tc-3",
  "apple,g11-policy-gpu-power-zone-filter-tc-4",
  "apple,g11-policy-gpu-power-zone-target-0",
  "apple,g11-policy-gpu-power-zone-target-1",
  "apple,g11-policy-gpu-power-zone-target-2",
  "apple,g11-policy-gpu-power-zone-target-3",
  "apple,g11-policy-gpu-power-zone-target-4",
  "apple,g11-policy-gpu-power-zone-target-offset-0",
  "apple,g11-policy-gpu-power-zone-target-offset-1",
  "apple,g11-policy-gpu-power-zone-target-offset-2",
  "apple,g11-policy-gpu-power-zone-target-offset-3",
  "apple,g11-policy-gpu-power-zone-target-offset-4",
  "apple,g11-policy-gpu-se-engagement-criteria",
  "apple,g11-policy-gpu-se-filter-time-constant-1",
  "apple,g11-policy-gpu-se-inactive-threshold",
  "apple,g11-policy-gpu-se-ki",
  "apple,g11-policy-gpu-se-ki-1",
  "apple,g11-policy-gpu-se-kp",
  "apple,g11-policy-gpu-se-kp-1",
  "apple,g11-policy-gpu-se-reset-criteria",
  "apple,g11-policy-gpu-pwr-filter-time-constant",
  "apple,g11-policy-gpu-perf-tgt-utilization",
 };
 int ret;
 if (!out || !np || !of_machine_is_compatible("apple,j171a"))
  return -ENODEV;
 if (of_property_read_string(np, "apple,g11-firmware-build", &build) || strcmp(build,"21B91"))
  return -EINVAL;
 if (of_property_read_u32(np,"apple,g11-state-count",&n) ||
     of_property_read_u32(np,"apple,g11-table-count",&tables) ||
     n < 2 || n > 16 || tables < 1 || tables > 8)
  return -EINVAL;
 words = n*tables*2;
 if (of_property_count_u32_elems(np,"apple,g11-core-perf-states") != (int)words ||
     of_property_count_u32_elems(np,"apple,g11-sram-perf-states") != (int)words)
  return -EINVAL;
 scratch = kmalloc_array(words * 2, sizeof(*scratch), GFP_KERNEL);
 if (!scratch) return -ENOMEM;
 core = scratch; sram = scratch + words;
 ret = of_property_read_u32_array(np,"apple,g11-core-perf-states",core,words);
 if (ret) goto free_scratch;
 ret = of_property_read_u32_array(np,"apple,g11-sram-perf-states",sram,words);
 if (ret) goto free_scratch;
 for (t=0; t<tables; t++) {
  for (i=0; i<n; i++) {
   u32 k=2*(t*n+i), hz=core[k];
   if (hz != sram[k] || hz != core[2*i] || !core[k+1] || !sram[k+1] ||
       (i == 0 ? hz != 0 : hz <= core[k-2]) || hz % 1000000)
    { ret = -EINVAL; goto free_scratch; }
  }
 }
 /* Import the same bounded raw-word allowlist handed off by m1n1. */
 for (i=0;i<AGX21_POLICY_WORDS;i++) {
  if (!of_find_property(np,policy_names[i],NULL)) continue;
  if (of_property_count_u32_elems(np,policy_names[i]) != 1) {
   ret = -EINVAL; goto free_scratch;
  }
  ret = of_property_read_u32(np,policy_names[i],&policy[i]);
  if (ret) goto free_scratch;
  present |= 1ULL << i;
 }
 /* No partial output on errors; unused state rows are always zero. */
 memset(out,0,sizeof(*out));
 out->states=n; out->tables=tables;
 out->policy_present=present;
 memcpy(out->policy,policy,sizeof(policy));
 for (i=0; i<n; i++) {
  out->mhz[i]=core[2*i]/1000000;
  for (c=0; c<8; c++) {
   t=c < tables ? c : 0;
   out->core[8*i+c]=core[2*(t*n+i)+1];
   out->sram[8*i+c]=sram[2*(t*n+i)+1];
  }
 }
 ret = 0;
free_scratch:
 kfree(scratch);
 return ret;
}
