// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 M-mode CLIC and peripheral interrupt matrix.
 *
 * Reconstructed from retained v4 machine-code/DT evidence and Espressif
 * ESP-IDF a602e67b register definitions. This is not recovered v4 source.
 * The CLIC windows are hart-relative; matrix windows are absolute hart IDs.
 * No shared source, CPU hotplug, or interrupt priority nesting is supported.
 */
#define pr_fmt(fmt) "esp32p4-irq: " fmt

#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqchip/irq-esp-clic-p4.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/soc/espressif/esp32p4.h>
#include <asm/csr.h>
#include <asm/irq.h>
#include <asm/ptrace.h>
#include <asm/smp.h>

#include "irq-esp-clic.h"

#define P4_SOURCES             128
#define P4_SLOTS               48
#define P4_FIRST_SLOT          CLIC_EXT_INTR_NUM_OFFSET
#define P4_IPI_SLOT            47
#define P4_IRQ_SLOT_COUNT      (P4_IPI_SLOT - P4_FIRST_SLOT)
#define P4_IPI_SOURCE(hart)     (79 + (hart))
#define P4_IPI_OFFSET(hart)     (0x10 + (hart) * 4)
#define P4_MATRIX_STRIDE        0x800
#define P4_IPI_COUNT           8

struct p4_irq_route {
	unsigned int slot;
	unsigned int hart;
	unsigned int type;
	bool enabled;
	bool no_share;
};

static void __iomem *p4_clic, *p4_matrix, *p4_ipi;
static struct irq_domain *p4_domain;
static struct p4_irq_route p4_routes[P4_SOURCES];
/* Zero means unmapped/shared; values are source + 1 when count == 1. */
static unsigned int p4_slot_single[2][P4_SLOTS];
static DECLARE_BITMAP(p4_slot_sources[2][P4_SLOTS], P4_SOURCES);
static u8 p4_slot_count[2][P4_SLOTS];
static u8 p4_slot_enabled[2][P4_SLOTS];
/* TRM v1.3 ch.12 — each core has an independent matrix output bank. */
static unsigned long p4_slots[2];
static DEFINE_RAW_SPINLOCK(p4_irq_lock);

/* Caller is pinned, by IRQ descriptor lock, irq-off entry, or p4_irq_lock. */
static void __iomem *p4_slot_reg(unsigned int hart, unsigned int slot)
{
	unsigned long here = csr_read(CSR_MHARTID);

	return p4_clic + (here == hart ? 0 : CLIC_OTHER_HART_OFF) +
	       CLIC_CTRL_REG(slot);
}

static void p4_route(unsigned int hart, unsigned int source, unsigned int slot)
{
	writel(slot, p4_matrix + hart * P4_MATRIX_STRIDE + source * 4);
}

static void p4_configure_slot(unsigned int hart, unsigned int slot,
			      unsigned int type, bool enabled)
{
	void __iomem *reg = p4_slot_reg(hart, slot);
	u8 attr = CLIC_ATTR_MODE_M | CLIC_ATTR_TRIG_LEVEL;

	if (type == IRQ_TYPE_EDGE_RISING)
		attr |= CLIC_ATTR_TRIG_EDGE;
	writeb(0, reg + 1);
	writeb(0, reg);
	writeb(attr, reg + 2);
	writeb(0xff, reg + 3);
	writeb(enabled, reg + 1);
}

static bool p4_slot_is_shareable_locked(unsigned int hart, unsigned int slot)
{
	unsigned int src;

	for_each_set_bit(src, p4_slot_sources[hart][slot], P4_SOURCES) {
		if (p4_routes[src].type != IRQ_TYPE_LEVEL_HIGH ||
		    p4_routes[src].no_share)
			return false;
	}
	return true;
}

static void p4_slot_detach_locked(unsigned int source, struct p4_irq_route *r)
{
	unsigned int hart = r->hart;
	unsigned int slot = r->slot;
	int rem;

	if (!slot)
		return;
	p4_route(hart, source, 0);
	if (r->enabled && p4_slot_enabled[hart][slot])
		p4_slot_enabled[hart][slot]--;
	__clear_bit(source, p4_slot_sources[hart][slot]);
	if (p4_slot_count[hart][slot])
		p4_slot_count[hart][slot]--;

	if (!p4_slot_count[hart][slot]) {
		writeb(0, p4_slot_reg(hart, slot) + 1);
		WRITE_ONCE(p4_slot_single[hart][slot], 0);
		__clear_bit(slot - P4_FIRST_SLOT, &p4_slots[hart]);
	} else {
		if (p4_slot_count[hart][slot] == 1) {
			rem = find_first_bit(p4_slot_sources[hart][slot], P4_SOURCES);
			WRITE_ONCE(p4_slot_single[hart][slot],
				   rem < P4_SOURCES ? rem + 1 : 0);
		} else {
			WRITE_ONCE(p4_slot_single[hart][slot], 0);
		}
		writeb(p4_slot_enabled[hart][slot] ? 1 : 0,
		       p4_slot_reg(hart, slot) + 1);
	}
	r->slot = 0;
}

static void p4_slot_attach_locked(unsigned int hart, unsigned int slot,
				  unsigned int source, struct p4_irq_route *r)
{
	bool was_empty = (p4_slot_count[hart][slot] == 0);

	__set_bit(slot - P4_FIRST_SLOT, &p4_slots[hart]);
	__set_bit(source, p4_slot_sources[hart][slot]);
	p4_slot_count[hart][slot]++;
	if (r->enabled)
		p4_slot_enabled[hart][slot]++;
	r->hart = hart;
	r->slot = slot;

	if (was_empty) {
		WRITE_ONCE(p4_slot_single[hart][slot], source + 1);
		p4_configure_slot(hart, slot, r->type, r->enabled);
	} else {
		WRITE_ONCE(p4_slot_single[hart][slot], 0);
		writeb(p4_slot_enabled[hart][slot] ? 1 : 0,
		       p4_slot_reg(hart, slot) + 1);
	}
	p4_route(hart, source, r->enabled ? slot : 0);
}

static int p4_free_slot(unsigned int hart)
{
	unsigned int bit = find_first_zero_bit(&p4_slots[hart], P4_IRQ_SLOT_COUNT);

	return bit < P4_IRQ_SLOT_COUNT ? P4_FIRST_SLOT + bit : -ENOSPC;
}

static int p4_alloc_slot_locked(unsigned int hart, bool allow_share,
				unsigned int type, bool no_share)
{
	unsigned int slot, src, next;
	int best_slot = -ENOSPC;
	u8 best_cnt = 0xff;

	slot = p4_free_slot(hart);
	if ((int)slot >= 0)
		return slot;

	/* Reclaim any slot whose mapped sources are all disabled. */
	for (slot = P4_FIRST_SLOT; slot < P4_IPI_SLOT; slot++) {
		if (!p4_slot_count[hart][slot] || p4_slot_enabled[hart][slot])
			continue;
		for (src = find_first_bit(p4_slot_sources[hart][slot], P4_SOURCES);
		     src < P4_SOURCES; src = next) {
			next = find_next_bit(p4_slot_sources[hart][slot],
					     P4_SOURCES, src + 1);
			p4_slot_detach_locked(src, &p4_routes[src]);
		}
		return slot;
	}

	if (!allow_share || type != IRQ_TYPE_LEVEL_HIGH || no_share)
		return -ENOSPC;

	/* Overflow: share the least-loaded level-triggered shareable slot. */
	for (slot = P4_IPI_SLOT - 1; slot >= P4_FIRST_SLOT; slot--) {
		if (!p4_slot_count[hart][slot] ||
		    !p4_slot_is_shareable_locked(hart, slot))
			continue;
		if (p4_slot_count[hart][slot] < best_cnt) {
			best_cnt = p4_slot_count[hart][slot];
			best_slot = slot;
		}
	}
	return best_slot;
}

static void p4_update_no_share(struct irq_data *d, struct p4_irq_route *r)
{
	struct irq_desc *desc = irq_data_to_desc(d);

	r->no_share = (desc && desc->action &&
		       (desc->action->flags & (IRQF_TIMER | IRQF_NOBALANCING)));
}

static void p4_irq_mask(struct irq_data *d)
{
	struct p4_irq_route *r = irq_data_get_irq_chip_data(d);
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_irq_lock, flags);
	if (r->enabled) {
		r->enabled = false;
		if (r->slot) {
			if (p4_slot_enabled[r->hart][r->slot])
				p4_slot_enabled[r->hart][r->slot]--;
			if (p4_slot_count[r->hart][r->slot] > 1)
				p4_route(r->hart, d->hwirq, 0);
			if (!p4_slot_enabled[r->hart][r->slot])
				writeb(0, p4_slot_reg(r->hart, r->slot) + 1);
		}
	}
	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
}

static void p4_irq_unmask(struct irq_data *d)
{
	struct p4_irq_route *r = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	unsigned int cpu, hart;
	int slot;

	p4_update_no_share(d, r);
	raw_spin_lock_irqsave(&p4_irq_lock, flags);
	if (!r->enabled) {
		r->enabled = true;
		if (r->slot)
			p4_slot_enabled[r->hart][r->slot]++;
	}
	if (r->slot) {
		p4_route(r->hart, d->hwirq, r->slot);
		writeb(1, p4_slot_reg(r->hart, r->slot) + 1);
		raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
		return;
	}

	hart = r->hart;
	/* During CPUHP_*_STARTING, this hart is active before cpu_online() is set. */
	slot = (cpu_online(hart) || hart == csr_read(CSR_MHARTID)) ?
	       p4_alloc_slot_locked(hart, true, r->type, r->no_share) : -ENOSPC;
	if (slot < 0) {
		for_each_online_cpu(cpu) {
			unsigned int cand = cpuid_to_hartid_map(cpu);

			if (cand > 1)
				continue;
			slot = p4_alloc_slot_locked(cand, true, r->type, r->no_share);
			if (slot >= 0) {
				hart = cand;
				break;
			}
		}
	}
	if (slot >= 0)
		p4_slot_attach_locked(hart, slot, d->hwirq, r);
	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
}

static void p4_irq_ack(struct irq_data *d)
{
	struct p4_irq_route *r = irq_data_get_irq_chip_data(d);

	/* Level pending follows its peripheral. Only edge IP is SW-cleared. */
	if (r->slot && r->type == IRQ_TYPE_EDGE_RISING)
		writeb(0, p4_slot_reg(r->hart, r->slot));
}

static int p4_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct p4_irq_route *r = irq_data_get_irq_chip_data(d);

	type &= IRQ_TYPE_SENSE_MASK;
	if (type != IRQ_TYPE_LEVEL_HIGH && type != IRQ_TYPE_EDGE_RISING)
		return -EINVAL;
	if (type == IRQ_TYPE_EDGE_RISING && r->slot &&
	    p4_slot_count[r->hart][r->slot] > 1)
		return -EBUSY;
	r->type = type;
	if (r->slot)
		p4_configure_slot(r->hart, r->slot, r->type,
				  p4_slot_enabled[r->hart][r->slot] > 0);
	irq_set_handler_locked(d, type == IRQ_TYPE_LEVEL_HIGH ?
			       handle_level_irq : handle_edge_irq);
	return 0;
}

#ifdef CONFIG_SMP
static int p4_irq_set_affinity(struct irq_data *d, const struct cpumask *mask,
			       bool force)
{
	struct p4_irq_route *r = irq_data_get_irq_chip_data(d);
	const struct cpumask *allowed = force ? cpu_possible_mask : cpu_online_mask;
	unsigned int cpu, hart;
	unsigned long flags;
	void __iomem *old_reg;
	bool pending = false;
	int slot;

	p4_update_no_share(d, r);
	raw_spin_lock_irqsave(&p4_irq_lock, flags);
	for_each_cpu_and(cpu, mask, allowed) {
		hart = cpuid_to_hartid_map(cpu);
		if (hart > 1)
			continue;
		if (hart == r->hart)
			goto out;
		if (!r->enabled && p4_free_slot(hart) < 0) {
			p4_slot_detach_locked(d->hwirq, r);
			r->hart = hart;
			goto out;
		}
		slot = p4_alloc_slot_locked(hart, true, r->type, r->no_share);
		if (slot < 0)
			continue;

		if (r->slot) {
			if (r->type == IRQ_TYPE_EDGE_RISING) {
				old_reg = p4_slot_reg(r->hart, r->slot);
				pending = readb(old_reg) & BIT(0);
			}
			p4_slot_detach_locked(d->hwirq, r);
		}

		p4_slot_attach_locked(hart, slot, d->hwirq, r);
		/* TRM v1.3 ch.1 clicintip is writable for an edge-triggered slot. */
		if (pending)
			writeb(1, p4_slot_reg(hart, slot));
		goto out;
	}

	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
	return cpumask_intersects(mask, allowed) ? -ENOSPC : -EINVAL;
out:
	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
	irq_data_update_effective_affinity(d, cpumask_of(cpu));
	return IRQ_SET_MASK_OK_DONE;
}
#endif

static struct irq_chip p4_irq_chip = {
	.name = "P4-CLIC",
	.irq_mask = p4_irq_mask,
	.irq_unmask = p4_irq_unmask,
	.irq_ack = p4_irq_ack,
	.irq_set_type = p4_irq_set_type,
	.flags = IRQCHIP_SKIP_SET_WAKE,
#ifdef CONFIG_SMP
	.irq_set_affinity = p4_irq_set_affinity,
#endif
};

static int p4_domain_map(struct irq_domain *d, unsigned int virq,
			 irq_hw_number_t source)
{
	struct p4_irq_route *r;
	unsigned long flags;
	unsigned int cpu, hart;
	int slot;

	if (source >= P4_SOURCES ||
	    source == P4_IPI_SOURCE(0) || source == P4_IPI_SOURCE(1))
		return -EINVAL;

	raw_spin_lock_irqsave(&p4_irq_lock, flags);
	for_each_online_cpu(cpu) {
		hart = cpuid_to_hartid_map(cpu);
		if (hart > 1)
			continue;
		slot = p4_free_slot(hart);
		if (slot >= 0)
			break;
	}
	if (cpu >= nr_cpu_ids) {
		raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
		return -ENOSPC;
	}
	r = &p4_routes[source];
	r->type = IRQ_TYPE_LEVEL_HIGH;
	r->enabled = false;
	r->no_share = false;
	p4_slot_attach_locked(hart, slot, source, r);
	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
	irq_domain_set_info(d, virq, source, &p4_irq_chip, r,
			    handle_level_irq, NULL, NULL);
	irq_data_update_effective_affinity(irq_get_irq_data(virq), cpumask_of(cpu));
	return 0;
}

static void p4_domain_unmap(struct irq_domain *d, unsigned int virq)
{
	struct irq_data *data = irq_get_irq_data(virq);
	struct p4_irq_route *r = irq_data_get_irq_chip_data(data);
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_irq_lock, flags);
	p4_slot_detach_locked(data->hwirq, r);
	r->enabled = false;
	r->no_share = false;
	raw_spin_unlock_irqrestore(&p4_irq_lock, flags);
	irq_set_chip_and_handler(virq, NULL, NULL);
	irq_set_chip_data(virq, NULL);
}

static const struct irq_domain_ops p4_domain_ops = {
	.map = p4_domain_map,
	.unmap = p4_domain_unmap,
	.xlate = irq_domain_xlate_twocell,
};

#ifdef CONFIG_SMP
static void p4_ipi_send(unsigned int cpu)
{
	unsigned int hart = cpuid_to_hartid_map(cpu);

	if (WARN_ON_ONCE(hart > 1))
		return;
	/* Publish the mux reason and payload before the hardware doorbell. */
	wmb();
	writel(1, p4_ipi + P4_IPI_OFFSET(hart));
}
#endif

static void p4_clic_irq_level_complete(void)
{
	unsigned long status, epc, cause, tmp;
	u32 mil;

	if (hardirq_count() != HARDIRQ_OFFSET)
		return;
	mil = esp32p4_clic_rev1 ? csr_read(0x346) : csr_read(0xfb1);
	if (!(mil >> 24))
		return;

	/*
	 * TRM ch.2.9 CLIC: mstatus.MIE=1 does not lower mintstatus.MIL. Unwind
	 * the outer hardware level before irq_exit() enables MIE for softirq
	 * processing so SYSTIMER and IPIs remain deliverable.
	 */
	asm volatile(
		"csrr %0, mstatus\n"
		"csrci mstatus, 8\n"
		"csrr %1, mepc\n"
		"csrr %2, mcause\n"
		"li %3, 0xb0000000\n"
		"csrw mcause, %3\n"
		"or %3, %0, %4\n"
		"and %3, %3, %5\n"
		"csrw mstatus, %3\n"
		"la %3, 1f\n"
		"csrw mepc, %3\n"
		"mret\n"
		"1:\n"
		"csrw mcause, %2\n"
		"csrw mepc, %1\n"
		"csrw mstatus, %0\n"
		: "=&r"(status), "=&r"(epc), "=&r"(cause), "=&r"(tmp)
		: "r"(SR_MPP), "r"(~(SR_MIE | SR_MPIE))
		: "memory");
}

static void p4_handle_irq(struct pt_regs *regs)
{
	unsigned int slot = regs->cause & 0xfff;
	unsigned int hart = csr_read(CSR_MHARTID);
	unsigned int source;

	if (unlikely(hart > 1 || slot >= P4_SLOTS))
		goto bad_irq;
#ifdef CONFIG_SMP
	if (slot == P4_IPI_SLOT) {
		/*
		 * Clear before processing. Recheck both the level and mux bits:
		 * a sender can set a reason while its old reason is still set.
		 */
		do {
			writel(0, p4_ipi + P4_IPI_OFFSET(hart));
			ipi_mux_process();
			/* Pair the clear/process transaction with a racing sender. */
			smp_mb();
		} while (readl(p4_ipi + P4_IPI_OFFSET(hart)) ||
			 ipi_mux_pending());
		p4_clic_irq_level_complete();
		return;
	}
#endif
	{
		u8 cnt = READ_ONCE(p4_slot_count[hart][slot]);

		if (likely(cnt == 1)) {
			source = READ_ONCE(p4_slot_single[hart][slot]);
			if (source && !generic_handle_domain_irq(p4_domain, source - 1)) {
				p4_clic_irq_level_complete();
				return;
			}
		} else if (cnt > 1) {
			DECLARE_BITMAP(active, P4_SOURCES);
			unsigned long flags;
			unsigned int src;
			bool handled = false;

			raw_spin_lock_irqsave(&p4_irq_lock, flags);
			bitmap_zero(active, P4_SOURCES);
			for_each_set_bit(src, p4_slot_sources[hart][slot], P4_SOURCES)
				if (p4_routes[src].enabled)
					__set_bit(src, active);
			raw_spin_unlock_irqrestore(&p4_irq_lock, flags);

			for_each_set_bit(src, active, P4_SOURCES)
				if (!generic_handle_domain_irq(p4_domain, src))
					handled = true;
			if (handled) {
				p4_clic_irq_level_complete();
				return;
			}
		}
	}
bad_irq:
	pr_warn_ratelimited("unexpected hart %u CLIC slot %u\n", hart, slot);
	p4_clic_irq_level_complete();
}

int esp32p4_irq_cpu_starting(unsigned int cpu)
{
	unsigned int hart = cpuid_to_hartid_map(cpu);
	unsigned int slot, source;
	void __iomem *reg;

	if (!p4_clic || hart > 1 || hart != csr_read(CSR_MHARTID))
		return -EINVAL;

	/* Only the executing hart's view. Never reset the peer's live slots. */
	writel(esp32p4_clic_rev1 ? 6 : CLIC_NLBITS, p4_clic + CLIC_INT_CONFIG_OFF);
	if (esp32p4_clic_rev1)
		writel(0x1f000000, p4_clic + CLIC_INT_THRESH_OFF);
	else
		csr_write(0x347, 0x1f);
	for (slot = 0; slot < P4_SLOTS; slot++) {
		reg = p4_slot_reg(hart, slot);
		writeb(0, reg + 1);
		writeb(0, reg);
		writeb(CLIC_ATTR_MODE_M | CLIC_ATTR_TRIG_LEVEL, reg + 2);
		writeb(0xff, reg + 3);
	}
	for (slot = P4_FIRST_SLOT; slot < P4_IPI_SLOT; slot++) {
		if (!p4_slot_count[hart][slot])
			continue;
		source = find_first_bit(p4_slot_sources[hart][slot], P4_SOURCES);
		if (source < P4_SOURCES)
			p4_configure_slot(hart, slot, p4_routes[source].type,
					  p4_slot_enabled[hart][slot] > 0);
	}
	for (source = 0; source < P4_SOURCES; source++)
		if (p4_routes[source].slot && p4_routes[source].hart == hart &&
		    p4_routes[source].enabled)
			p4_route(hart, source, p4_routes[source].slot);
#ifdef CONFIG_SMP
	writel(0, p4_ipi + P4_IPI_OFFSET(hart));
	p4_route(hart, P4_IPI_SOURCE(hart), P4_IPI_SLOT);
	writeb(1, p4_slot_reg(hart, P4_IPI_SLOT) + 1);
#endif
	/* Source controls, not mie bit positions, select CLIC interrupts. */
	return 0;
}

static struct fwnode_handle *p4_intc_hwnode(void)
{
	return p4_domain->fwnode;
}

static int __init p4_irq_init(struct device_node *node,
			     struct device_node *parent)
{
	struct device_node *chosen;
	unsigned int hart, source;
	u32 revision;
	int ret;

	chosen = of_find_node_by_path("/chosen");
	ret = of_property_read_u32(chosen, "espressif,chip-revision", &revision);
	of_node_put(chosen);
	if (ret || (revision != 103 && (revision < 300 || revision >= 400))) {
		pr_err("requires an explicit, verified revision 1.3 or 3.x firmware handoff\n");
		return -ENODEV;
	}
	esp32p4_clic_rev1 = (revision == 103);
	p4_clic = of_iomap(node, 0);
	p4_matrix = of_iomap(node, 1);
	p4_ipi = of_iomap(node, 2);
	if (!p4_clic || !p4_matrix || !p4_ipi)
		return -ENOMEM;
	/* Discard all firmware peripheral routes, including SYSTIMER/IPC. */
	for (hart = 0; hart < 2; hart++)
		for (source = 0; source < P4_SOURCES; source++)
			p4_route(hart, source, 0);
	p4_domain = irq_domain_add_linear(node, P4_SOURCES,
					 &p4_domain_ops, NULL);
	if (!p4_domain)
		return -ENOMEM;
	ret = set_handle_irq(p4_handle_irq);
	if (ret)
		return ret;
	irq_set_default_domain(p4_domain);
	riscv_set_intc_hwnode_fn(p4_intc_hwnode);
	ret = esp32p4_irq_cpu_starting(smp_processor_id());
	if (ret)
		return ret;
#ifdef CONFIG_SMP
	ret = ipi_mux_create(P4_IPI_COUNT, p4_ipi_send);
	if (ret <= 0)
		return ret ?: -EINVAL;
	riscv_ipi_set_virq_range(ret, P4_IPI_COUNT);
#endif
	pr_info("revision %u.%u, hart-relative CLIC, two hardware IPI doorbells\n",
		revision / 100, revision % 100);
	return 0;
}
IRQCHIP_DECLARE(esp32p4, "espressif,esp32p4-interrupt-controller", p4_irq_init);
