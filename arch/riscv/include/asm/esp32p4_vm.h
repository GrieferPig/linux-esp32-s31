/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_ESP32P4_VM_H
#define _ASM_RISCV_ESP32P4_VM_H

#include <linux/types.h>
#include <linux/ioctl.h>

/*
 * Dynamic 64 KiB PSRAM virtual remapping window managed by esp32p4_shared_mmu:
 * Hardware PSRAM MMU slots 320..351 (32 slots = 2 MiB) -> 0x49400000..0x495FFFFF.
 * Uncached alias: 0x89400000..0x895FFFFF (+0x40000000).
 */
#define P4VM_DYN_SLOT_BASE      320U
#define P4VM_DYN_SLOTS          32U
#define P4VM_PAGE_SIZE          0x10000U /* 64 KiB */
#define P4VM_PAGE_SHIFT         16U
#define P4VM_VADDR_BASE         (0x48000000U + P4VM_DYN_SLOT_BASE * P4VM_PAGE_SIZE)
#define P4VM_VADDR_END          (P4VM_VADDR_BASE + P4VM_DYN_SLOTS * P4VM_PAGE_SIZE)
#define P4VM_UNCACHED_BASE      (P4VM_VADDR_BASE + 0x40000000U)
#define P4VM_UNCACHED_END       (P4VM_VADDR_END + 0x40000000U)

#define P4VM_PERM_R             0x01U
#define P4VM_PERM_W             0x02U
#define P4VM_PERM_X             0x04U
#define P4VM_PERM_COW           0x08U

struct p4vm_map_req {
	__u32 slot;       /* 0..31 within P4VM_VADDR_BASE */
	__u32 perms;      /* P4VM_PERM_* */
	__u32 share_id;   /* 0 = private alloc; >0 = share physical page by token */
	__u32 vaddr_out;  /* returned virtual address */
};

struct p4vm_mprotect_req {
	__u32 slot;
	__u32 perms;
};

struct p4vm_uaccess_req {
	__u32 uaddr;
	__u32 len;
	__u32 write;      /* 0 = copy_from_user, 1 = copy_to_user, 2 = clear_user */
	__u32 allow_cow;
	__u32 val;        /* 32-bit word transferred (for len <= 4) or fill byte */
	__s32 result;     /* 0, -EFAULT, or remaining uncopied bytes */
};

struct p4vm_mm_info {
	__u32 mm_id;      /* unique kernel mm_struct identifier */
	__u32 cpu_id;     /* current executing hart */
	__u32 mode;       /* 1 = B1, 2 = B2 */
	__u32 adm_state;  /* 0 = IDLE, 1 = ADMITTED, 2 = WITHDRAWN */
};

struct p4vm_phys_info {
	__u32 slot;
	__u32 phys_page;
	__u32 fixed_ram_alias;   /* 0x48xxxxxx identity address in Linux RAM */
	__u32 uncached_alias;    /* 0x894xxxxx uncached alias of dynamic slot */
	__u32 refcount;
};

/* Debug/adversarial test control (strictly for negative controls & timeout tests) */
#define P4VM_DBG_SKIP_WITHDRAW_ACK  0x01U
#define P4VM_DBG_RETAIN_STALE_PMP   0x02U
#define P4VM_DBG_IGNORE_COMPAT      0x04U

struct p4vm_debug_req {
	__u32 op;         /* 0=set flags/timeout, 1=enter delayed-ack hold on cur cpu, 2=query hold armed */
	__u32 flags;      /* P4VM_DBG_* */
	__u32 timeout_ms; /* withdrawal timeout in ms (0 = keep default 50ms) */
	__u32 hold_ms;    /* duration for op=1 delayed-ack critical hold */
	__u32 armed_out;  /* output for op=2 */
};

struct p4vm_stats {
	__u32 mode;                  /* 1 = B1 (PMP-only), 2 = B2 (Dynamic shared-MMU) */
	__u32 switch_mm_calls;
	__u32 same_mm_fastpath;
	__u32 unchanged_map_fastpath;
	__u32 pmp_loads;
	__u32 pmp_refills;
	__u32 mmu_writes;
	__u32 mapping_txns;
	__u32 rendezvous_count;
	__u32 cow_breaks;
	__u32 sigsegv_faults;
	__u32 uaccess_calls;
	__u32 uaccess_faults;
	__u32 cache_maint_attempts;
	__u32 cache_maint_ok;
	__u32 cache_maint_errors;
	__u32 compat_admits;
	__u32 conflict_withdraws;
	__u32 withdraw_timeouts;
	__u32 readmit_faults;
	__u32 uaccess_cow_breaks;
	__u32 pages_allocated;
	__u32 pages_freed;
	__u32 concurrent_compat_pairs;
	__u32 minstret_lo;
};

#define P4VM_IOC_MAGIC          'P'
#define P4VM_IOC_MAP            _IOWR(P4VM_IOC_MAGIC, 1, struct p4vm_map_req)
#define P4VM_IOC_UNMAP          _IOW(P4VM_IOC_MAGIC, 2, __u32)
#define P4VM_IOC_MPROTECT       _IOW(P4VM_IOC_MAGIC, 3, struct p4vm_mprotect_req)
#define P4VM_IOC_GET_STATS      _IOR(P4VM_IOC_MAGIC, 4, struct p4vm_stats)
#define P4VM_IOC_RESET_STATS    _IO(P4VM_IOC_MAGIC, 5)
#define P4VM_IOC_UACCESS_TEST   _IOWR(P4VM_IOC_MAGIC, 6, struct p4vm_uaccess_req)
#define P4VM_IOC_GET_MM_INFO    _IOR(P4VM_IOC_MAGIC, 7, struct p4vm_mm_info)
#define P4VM_IOC_GET_PHYS_INFO  _IOWR(P4VM_IOC_MAGIC, 8, struct p4vm_phys_info)
#define P4VM_IOC_DEBUG_CTL      _IOWR(P4VM_IOC_MAGIC, 9, struct p4vm_debug_req)

#ifdef __KERNEL__
struct mm_struct;
struct pt_regs;
struct esp32p4_vm_ctx;

#ifdef CONFIG_ESP32P4_SHARED_MMU_PMP
void esp32p4_vm_destroy_context(struct mm_struct *mm);
void esp32p4_vm_switch_mm(struct mm_struct *prev, struct mm_struct *next,
			  unsigned int cpu);
void esp32p4_vm_user_return_check(void);
bool esp32p4_vm_handle_fault(struct pt_regs *regs);
unsigned long esp32p4_vm_copy_from_user(void *to, const void __user *from,
					unsigned long n);
unsigned long esp32p4_vm_copy_to_user(void __user *to, const void *from,
				      unsigned long n);
unsigned long esp32p4_vm_clear_user(void __user *to, unsigned long n);
#else
static inline void esp32p4_vm_destroy_context(struct mm_struct *mm) {}
static inline void esp32p4_vm_switch_mm(struct mm_struct *prev,
					struct mm_struct *next,
					unsigned int cpu) {}
static inline void esp32p4_vm_user_return_check(void) {}
static inline bool esp32p4_vm_handle_fault(struct pt_regs *regs)
{
	return false;
}
#endif
#endif /* __KERNEL__ */

#endif /* _ASM_RISCV_ESP32P4_VM_H */
