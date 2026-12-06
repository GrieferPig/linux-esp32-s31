/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_ESP32P4_PERF_DIAG_H
#define _ASM_ESP32P4_PERF_DIAG_H

#include <linux/ktime.h>

enum p4_perf_section {
	P4_PERF_VM_FAULT,
	P4_PERF_COW_COPY,
	P4_PERF_CRAMFS_FOLIO,
	P4_PERF_CRAMFS_DIRECT,
	P4_PERF_CRAMFS_INFLATE,
	P4_PERF_ADMIT,
	P4_PERF_MAP,
	P4_PERF_CACHE_WB,
	P4_PERF_PEER_WAIT,
	P4_PERF_SECTIONS,
};

extern bool p4_perf_diag;
void p4_perf_record(enum p4_perf_section section, u64 start);

static inline u64 p4_perf_start(void)
{
	return READ_ONCE(p4_perf_diag) ? ktime_get_mono_fast_ns() : 0;
}

static inline void p4_perf_end(enum p4_perf_section section, u64 start)
{
	if (start)
		p4_perf_record(section, start);
}

#define P4_PERF_VALUE(section, expr)				\
	({							\
		u64 __start = p4_perf_start();			\
		__auto_type __result = (expr);			\
		p4_perf_end(section, __start);			\
		__result;					\
	})

#endif
