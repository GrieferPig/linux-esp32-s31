// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple DART (Device Address Resolution Table) IOMMU driver
 *
 * Copyright (C) 2021 The Asahi Linux Contributors
 *
 * Based on arm/arm-smmu/arm-ssmu.c and arm/arm-smmu-v3/arm-smmu-v3.c
 *  Copyright (C) 2013 ARM Limited
 *  Copyright (C) 2015 ARM Limited
 * and on exynos-iommu.c
 *  Copyright (c) 2011,2016 Samsung Electronics Co., Ltd.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dev_printk.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_iommu.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/swab.h>
#include <linux/types.h>

#include <linux/apple-dart.h>

#include "dma-iommu.h"

#define DART_MAX_STREAMS 256
#define DART_MAX_TTBR 4
#define MAX_DARTS_PER_DEVICE 3

/* Common registers */

#define DART_PARAMS1 0x00
#define DART_PARAMS1_PAGE_SHIFT GENMASK(27, 24)

#define DART_PARAMS2 0x04
#define DART_PARAMS2_BYPASS_SUPPORT BIT(0)

/* S5L8960X registers */

#define DART_S5L8960X_STREAM_COMMAND			0x0
#define DART_S5L8960X_STREAM_COMMAND_INVALIDATE		BIT(1)
#define DART_S5L8960X_STREAM_COMMAND_BUSY		BIT(3)
#define DART_S5L8960X_STREAM_COMMAND_SID_SHIFT		8
#define DART_S5L8960X_STREAM_COMMAND_SELECT(sid)	BIT(8 + sid)

#define DART_S5L8960X_ERROR		0x10
#define DART_S5L8960X_ERROR_CODE	GENMASK(7, 0)
#define DART_S5L8960X_ERROR_STREAM 	GENMASK(25, 24)
#define DART_S5L8960X_ERROR_FLAG	BIT(31)

#define DART_S5L8960X_ERROR_ADDR	0x1c

#define DART_S5L8960X_TCR			0xc
#define DART_S5L8960X_TCR_BITS_PER_STREAM	8
#define DART_S5L8960X_MAX_STREAMS		4

/*
 * Global configuration. iOS (AppleS5L8960XDART hardware init,
 * 0xfffffff005fb5b58 in the iPad6,11 iOS 16.7.10 kernelcache) writes the
 * error reflector, the TCR, the fetch configuration and the diagnostic
 * configuration, in that order, every time the DART becomes active, from the
 * Apple device tree properties of the same names. The error reflector is the
 * page faulting transactions are redirected to, so that they complete
 * instead of stalling the master. iOS's init doesn't write REMAP; firmware
 * retains it on some DARTs (see apple_dart_reload_configuration()).
 */
#define DART_S5L8960X_DIAG_CONFIG	0x20
#define DART_S5L8960X_ERROR_REFLECTOR	0x24
#define DART_S5L8960X_REMAP		0x2c
#define DART_S5L8960X_FETCH_CONFIG	0x30

/* The display SMMU shares DART's walker, but has its own stream enable. */
#define DART_S5L8960X_SMMU_TCR        0x0c
#define DART_S5L8960X_SMMU_ERROR      0x10
#define DART_S5L8960X_SMMU_ERROR_ADDR 0x1c
#define DART_S5L8960X_SMMU_DIAG       0x20
#define DART_S5L8960X_SMMU_REFLECTOR  0x24
#define DART_S5L8960X_SMMU_BYPASS     0x2c
#define DART_S5L8960X_FAULT_LIMIT    16

#define DART_S5L8960X_TTBR	0x40

/* T8020/T6000 registers */

#define DART_T8020_STREAM_COMMAND 0x20
#define DART_T8020_STREAM_COMMAND_BUSY BIT(2)
#define DART_T8020_STREAM_COMMAND_INVALIDATE BIT(20)

#define DART_T8020_STREAM_SELECT 0x34

#define DART_T8020_ERROR 0x40
#define DART_T8020_ERROR_STREAM GENMASK(27, 24)
#define DART_T8020_ERROR_CODE GENMASK(11, 0)
#define DART_T8020_ERROR_FLAG BIT(31)

#define DART_T8020_ERROR_READ_FAULT BIT(4)
#define DART_T8020_ERROR_WRITE_FAULT BIT(3)
#define DART_T8020_ERROR_NO_PTE BIT(2)
#define DART_T8020_ERROR_NO_PMD BIT(1)
#define DART_T8020_ERROR_NO_TTBR BIT(0)

#define DART_T8020_CONFIG 0x60
#define DART_T8020_CONFIG_LOCK BIT(15)

#define DART_STREAM_COMMAND_BUSY_TIMEOUT 100

#define DART_T8020_ERROR_ADDR_HI 0x54
/* the T8015 DART: the direction of the access, and the AXI ID of its master */
#define DART_T8015_ERROR_WRITE BIT(10)
#define DART_T8015_ERROR_AXI_ID 0x4c
#define DART_T8020_ERROR_ADDR_LO 0x50

#define DART_T8020_STREAMS_ENABLE 0xfc

#define DART_T8020_TCR                  0x100
#define DART_T8020_TCR_TRANSLATE_ENABLE BIT(7)
#define DART_T8020_TCR_BYPASS_DART      BIT(8)
#define DART_T8020_TCR_BYPASS_DAPF      BIT(12)
#define DART_T8020_TCR_BYPASS_ADDRESS   GENMASK(23, 16)

#define DART_T8020_TTBR       0x200
#define DART_T8020_USB4_TTBR  0x400
#define DART_T8020_TTBR_VALID BIT(31)
#define DART_T8020_TTBR_ADDR_FIELD_SHIFT 0
#define DART_T8020_TTBR_SHIFT 12

/*
 * T8015 (A11) "Hx" DART of instance type DART, as iOS's AppleT8015DART
 * drives it: the T8020 TCR/TTBR/stream select/error layout, its own stream
 * command encoding, and the error reflector, diag and fetch configuration
 * at their own offsets. Page tables and the IOVA window behave as on the
 * S5L8960X family, whose IODARTFamily capabilities it shares.
 */
#define DART_T8015_STREAM_COMMAND_INVALIDATE	0x1002
#define DART_T8015_STREAM_COMMAND_PENDING	GENMASK(31, 12)
#define DART_T8015_STREAM_COMMAND_BUSY		BIT(3)
#define DART_T8015_DIAG_CONFIG			0x60
#define DART_T8015_ERROR_REFLECTOR		0x64
#define DART_T8015_FETCH_CONFIG			0x68

/* T8110 registers */

#define DART_T8110_PARAMS3 0x08
#define DART_T8110_PARAMS3_PA_WIDTH GENMASK(29, 24)
#define DART_T8110_PARAMS3_VA_WIDTH GENMASK(21, 16)
#define DART_T8110_PARAMS3_VER_MAJ GENMASK(15, 8)
#define DART_T8110_PARAMS3_VER_MIN GENMASK(7, 0)

#define DART_T8110_PARAMS4 0x0c
#define DART_T8110_PARAMS4_NUM_CLIENTS GENMASK(24, 16)
#define DART_T8110_PARAMS4_NUM_SIDS GENMASK(8, 0)

#define DART_T8110_TLB_CMD              0x80
#define DART_T8110_TLB_CMD_BUSY         BIT(31)
#define DART_T8110_TLB_CMD_OP           GENMASK(10, 8)
#define DART_T8110_TLB_CMD_OP_FLUSH_ALL 0
#define DART_T8110_TLB_CMD_OP_FLUSH_SID 1
#define DART_T8110_TLB_CMD_STREAM       GENMASK(7, 0)

#define DART_T8110_ERROR 0x100
#define DART_T8110_ERROR_STREAM GENMASK(27, 20)
#define DART_T8110_ERROR_CODE GENMASK(14, 0)
#define DART_T8110_ERROR_FLAG BIT(31)

#define DART_T8110_ERROR_MASK 0x104

#define DART_T8110_ERROR_READ_FAULT BIT(5)
#define DART_T8110_ERROR_WRITE_FAULT BIT(4)
#define DART_T8110_ERROR_NO_PTE BIT(3)
#define DART_T8110_ERROR_NO_PMD BIT(2)
#define DART_T8110_ERROR_NO_PGD BIT(1)
#define DART_T8110_ERROR_NO_TTBR BIT(0)

#define DART_T8110_ERROR_ADDR_LO 0x170
#define DART_T8110_ERROR_ADDR_HI 0x174

#define DART_T8110_ERROR_STREAMS 0x1c0

#define DART_T8110_PROTECT 0x200
#define DART_T8110_UNPROTECT 0x204
#define DART_T8110_PROTECT_LOCK 0x208
#define DART_T8110_PROTECT_TTBR_TCR BIT(0)

#define DART_T8110_ENABLE_STREAMS  0xc00
#define DART_T8110_DISABLE_STREAMS 0xc20

#define DART_T8110_TCR                  0x1000
#define DART_T8110_TCR_REMAP            GENMASK(11, 8)
#define DART_T8110_TCR_REMAP_EN         BIT(7)
#define DART_T8110_TCR_FOUR_LEVEL       BIT(3)
#define DART_T8110_TCR_BYPASS_DAPF      BIT(2)
#define DART_T8110_TCR_BYPASS_DART      BIT(1)
#define DART_T8110_TCR_TRANSLATE_ENABLE BIT(0)

#define DART_T8110_TTBR       0x1400
#define DART_T8110_TTBR_VALID BIT(0)
#define DART_T8110_TTBR_ADDR_FIELD_SHIFT 2
#define DART_T8110_TTBR_SHIFT 14

#define DART_TCR(dart, sid) ((dart)->hw->tcr + ((sid) << 2))

#define DART_TTBR(dart, sid, idx) ((dart)->hw->ttbr + \
				   (((dart)->hw->ttbr_count * (sid)) << 2) + \
				   ((idx) << 2))

struct apple_dart_stream_map;

enum dart_type {
	DART_S5L8960X,
	DART_T8015,
	DART_T8020,
	DART_T6000,
	DART_T8110,
};

/*
 * Private structure associated with each DART device.
 *
 * @dev: device struct
 * @hw: SoC-specific hardware data
 * @regs: mapped MMIO region
 * @irq: interrupt number, can be shared with other DARTs
 * @clks: clocks associated with this DART
 * @num_clks: number of @clks
 * @lock: lock for hardware operations involving this dart
 * @pgsize: pagesize supported by this DART
 * @supports_bypass: indicates if this DART supports bypass mode
 * @sid2group: maps stream ids to iommu_groups
 * @iommu: iommu core device
 */
struct apple_dart {
	struct device *dev;
	const struct apple_dart_hw *hw;

	void __iomem *regs;
	void __iomem *smmu;
	int smmu_irq;
	bool smmu_irq_requested;
	atomic_t fault_count;
	spinlock_t fault_lock;
	u32 fault_base;
	unsigned long fault_irq_masked; /* bit 0 DART, bit 1 SMMU */

	int irq;
	struct clk_bulk_data *clks;
	int num_clks;

	spinlock_t lock;
	/* S5L8960X: the packed per-stream control register */
	spinlock_t tcr_lock;

	u32 ias;
	u32 oas;
	u32 pgsize;
	u32 num_streams;
	u32 supports_bypass : 1;
	u32 four_level : 1;
	u32 rpm : 1;	/* "apple,runtime-pm": powered with its masters */
	u32 ignore_read_faults : 1;	/* "apple,ignore-read-faults" */

	struct iommu_group *sid2group[DART_MAX_STREAMS];
	struct iommu_device iommu;

	u32 save_tcr[DART_MAX_STREAMS];
	u32 save_ttbr[DART_MAX_STREAMS][DART_MAX_TTBR];

	/* S5L8960X global configuration from the device tree */
	u32 error_reflector;
	u32 fetch_config;
	u32 diag_config;
	u32 has_error_reflector : 1;
	u32 has_fetch_config : 1;
	u32 has_diag_config : 1;

	DECLARE_BITMAP(bypass_address_streams, DART_MAX_STREAMS);
	u8 bypass_address[DART_MAX_STREAMS];
};

static DEFINE_MUTEX(apple_dart_groups_lock);
static struct platform_driver apple_dart_driver;

/* Only a display DART with a second window uses the new IRQ storm policy. */
static void apple_dart_s5l8960x_rearm_faults(struct apple_dart *dart)
{
	unsigned long flags, masked;

	if (!dart->smmu)
		return;
	spin_lock_irqsave(&dart->fault_lock, flags);
	dart->fault_base = atomic_read(&dart->fault_count);
	masked = dart->fault_irq_masked;
	dart->fault_irq_masked = 0;
	spin_unlock_irqrestore(&dart->fault_lock, flags);
	if (masked & BIT(0))
		enable_irq(dart->irq);
	if (masked & BIT(1))
		enable_irq(dart->smmu_irq);
}

static void apple_dart_s5l8960x_note_fault(struct apple_dart *dart, int irq,
					void __iomem *reg, u32 status)
{
	unsigned long flags;
	unsigned int bit = irq == dart->irq ? 0 : 1;
	u32 count;

	if (!dart->smmu) {
		writel(status, reg);
		atomic_inc(&dart->fault_count);
		return;
	}
	/* Keep the W1C and count indivisible to a verdict's status snapshot. */
	spin_lock_irqsave(&dart->fault_lock, flags);
	writel(status, reg);
	count = atomic_inc_return(&dart->fault_count);
	if (count - dart->fault_base >= DART_S5L8960X_FAULT_LIMIT &&
	    !test_and_set_bit(bit, &dart->fault_irq_masked)) {
		dev_err(dart->dev, "%s fault storm, masking IRQ %d after %u faults\n",
			bit ? "SMMU" : "DART", irq, count - dart->fault_base);
		disable_irq_nosync(irq);
	}
	spin_unlock_irqrestore(&dart->fault_lock, flags);
}

int apple_dart_fault_count(struct device *dev)
{
	struct apple_dart *dart;
	unsigned long flags;
	u32 pending;
	int count;

	if (!dev || dev->driver != &apple_dart_driver.driver ||
	    !of_device_is_compatible(dev->of_node, "apple,s5l8960x-dart"))
		return -ENODEV;
	dart = dev_get_drvdata(dev);
	if (!dart)
		return -ENODEV;
	spin_lock_irqsave(&dart->fault_lock, flags);
	pending = readl(dart->regs + DART_S5L8960X_ERROR);
	if (dart->smmu)
		pending |= readl(dart->smmu + DART_S5L8960X_SMMU_ERROR);
	count = atomic_read(&dart->fault_count) + !!(pending & DART_S5L8960X_ERROR_FLAG);
	spin_unlock_irqrestore(&dart->fault_lock, flags);
	return count;
}

EXPORT_SYMBOL_GPL(apple_dart_fault_count);


struct apple_dart_hw {
	enum dart_type type;
	irqreturn_t (*irq_handler)(int irq, void *dev);
	int (*invalidate_tlb)(struct apple_dart_stream_map *stream_map);
	u32 (*read_tcr)(struct apple_dart *dart, u32 sid);
	void (*write_tcr)(struct apple_dart *dart, u32 sid, u32 val);

	u32 oas;
	enum io_pgtable_fmt fmt;

	int max_sid_count;

	u32 lock;
	u32 lock_bit;

	u32 error;

	u32 enable_streams;

	u32 tcr;
	u32 tcr_enabled;
	u32 tcr_disabled;
	u32 tcr_bypass;
	u32 tcr_bypass_address;
	u32 tcr_4level;

	u32 ttbr;
	u32 ttbr_valid;
	u32 ttbr_addr_field_shift;
	u32 ttbr_shift;
	int ttbr_count;

	/* S5L8960X family: write the error reflector before any other access */
	bool early_error_reflector;
	/* S5L8960X family: map leaves without no-read/no-write bits */
	bool no_perms;
	/*
	 * A12: the same for a DART with 4K pages, which takes the no-write
	 * bit as no-read as well.
	 */
	bool no_perms_4k;
};

/*
 * Convenience struct to identify streams.
 *
 * The normal variant is used inside apple_dart_master_cfg which isn't written
 * to concurrently.
 * The atomic variant is used inside apple_dart_domain where we have to guard
 * against races from potential parallel calls to attach/detach_device.
 * Note that even inside the atomic variant the apple_dart pointer is not
 * protected: This pointer is initialized once under the domain init mutex
 * and never changed again afterwards. Devices with different dart pointers
 * cannot be attached to the same domain.
 *
 * @dart dart pointer
 * @sid stream id bitmap
 */
struct apple_dart_stream_map {
	struct apple_dart *dart;
	DECLARE_BITMAP(sidmap, DART_MAX_STREAMS);
};
struct apple_dart_atomic_stream_map {
	struct apple_dart *dart;
	atomic_long_t sidmap[BITS_TO_LONGS(DART_MAX_STREAMS)];
};

/*
 * This structure is attached to each iommu domain handled by a DART.
 *
 * @pgtbl_ops: pagetable ops allocated by io-pgtable
 * @finalized: true if the domain has been completely initialized
 * @flush_error: S5L8960X: first failed TLB invalidation or translation setup;
 *               the domain's streams stay blocked and no new mappings are
 *               accepted once it is set
 * @init_lock: protects domain initialization
 * @stream_maps: streams attached to this domain (valid for DMA/UNMANAGED only)
 * @domain: core iommu domain pointer
 */
struct apple_dart_domain {
	struct io_pgtable_ops *pgtbl_ops;

	bool finalized;
	int flush_error;
	u64 mask;
	struct mutex init_lock;
	struct apple_dart_atomic_stream_map stream_maps[MAX_DARTS_PER_DEVICE];

	struct iommu_domain domain;
};

/*
 * This structure is attached to devices with dev_iommu_priv_set() on of_xlate
 * and contains a list of streams bound to this device.
 * So far the worst case seen is a single device with two streams
 * from different darts, such that this simple static array is enough.
 *
 * @streams: streams for this device
 */
struct apple_dart_master_cfg {
	/* Intersection of DART capabilitles */
	u32 supports_bypass : 1;

	/*
	 * DMA aperture start and end to be overridden by "iommus"' phandle
	 * args. By default determined by DART's ias but may be outside of it.
	 */
	dma_addr_t dma_min;
	dma_addr_t dma_max;

	struct apple_dart_stream_map stream_maps[MAX_DARTS_PER_DEVICE];
};

/*
 * Helper macro to iterate over apple_dart_master_cfg.stream_maps and
 * apple_dart_domain.stream_maps
 *
 * @i int used as loop variable
 * @base pointer to base struct (apple_dart_master_cfg or apple_dart_domain)
 * @stream pointer to the apple_dart_streams struct for each loop iteration
 */
#define for_each_stream_map(i, base, stream_map)                               \
	for (i = 0, stream_map = &(base)->stream_maps[0];                      \
	     i < MAX_DARTS_PER_DEVICE && stream_map->dart;                     \
	     stream_map = &(base)->stream_maps[++i])

static struct platform_driver apple_dart_driver;
static const struct iommu_ops apple_dart_iommu_ops;

static struct apple_dart_domain *to_dart_domain(struct iommu_domain *dom)
{
	return container_of(dom, struct apple_dart_domain, domain);
}

static void
apple_dart_hw_enable_translation(struct apple_dart_stream_map *stream_map, int levels)
{
	struct apple_dart *dart = stream_map->dart;
	u32 tcr = dart->hw->tcr_enabled;
	int sid;

	if (levels == 4)
		tcr |= dart->hw->tcr_4level;

	WARN_ON(levels != 3 && levels != 4);
	WARN_ON(levels == 4 && !dart->four_level);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		dart->hw->write_tcr(dart, sid, tcr);
}

static u32 apple_dart_s5l8960x_read_tcr(struct apple_dart *dart, u32 sid)
{
	WARN_ON(sid >= 4);
	u32 tcr = readl(dart->regs + dart->hw->tcr);

	return (tcr >> (sid * 8)) & 0xff;
}

static bool apple_dart_s5l8960x_smmu_tcr_matches(struct apple_dart *dart, u32 sid)
{
	u32 smmu;

	/* the SMMU has four streams, also behind a DART with more */
	if (!dart->smmu || sid >= DART_S5L8960X_MAX_STREAMS)
		return true;
	smmu = readl(dart->smmu + DART_S5L8960X_SMMU_TCR) >> (sid * 8);
	return !((smmu ^ dart->hw->read_tcr(dart, sid)) & BIT(7));
}

static void apple_dart_s5l8960x_write_tcr(struct apple_dart *dart, u32 sid, u32 val)
{
	u32 shift = sid * DART_S5L8960X_TCR_BITS_PER_STREAM;
	unsigned long flags;
	u32 tcr;

	if (WARN_ON(sid >= DART_S5L8960X_MAX_STREAMS))
		return;

	/*
	 * The four streams share this register, and streams of different
	 * groups attach independently: serialize the read-modify-write. Some
	 * callers hold dart->lock, so it takes a lock of its own.
	 */
	spin_lock_irqsave(&dart->tcr_lock, flags);
	tcr = readl(dart->regs + dart->hw->tcr);
	tcr &= ~(0xff << shift);
	tcr |= (val & 0xff) << shift;
	writel(tcr, dart->regs + dart->hw->tcr);
	if (dart->smmu) {
		/* iOS enableStream: DART first, SMMU second, under the same lock. */
		readl(dart->regs + dart->hw->tcr);
		tcr = readl(dart->smmu + DART_S5L8960X_SMMU_TCR);
		tcr &= ~(0x80U << shift);
		tcr |= (val & 0x80U) << shift;
		writel(tcr, dart->smmu + DART_S5L8960X_SMMU_TCR);
	}
	spin_unlock_irqrestore(&dart->tcr_lock, flags);
}

static u32 apple_dart_t8020_read_tcr(struct apple_dart *dart, u32 sid)
{
	return readl(dart->regs + DART_TCR(dart, sid));
}

static void apple_dart_t8020_write_tcr(struct apple_dart *dart, u32 sid, u32 val)
{
	writel(val, dart->regs + DART_TCR(dart, sid));
}

/*
 * A T8015 DART can sit behind an SMMU of the S5L8960X kind (dart-isp). iOS's
 * AppleT8015DART enables a stream in the DART first and in the SMMU second;
 * a stream the SMMU does not translate reaches memory untranslated.
 */
static void apple_dart_t8015_write_tcr(struct apple_dart *dart, u32 sid, u32 val)
{
	u32 shift = sid * DART_S5L8960X_TCR_BITS_PER_STREAM;
	unsigned long flags;
	u32 tcr;

	writel(val, dart->regs + DART_TCR(dart, sid));
	if (!dart->smmu || sid >= DART_S5L8960X_MAX_STREAMS)
		return;

	spin_lock_irqsave(&dart->tcr_lock, flags);
	readl(dart->regs + DART_TCR(dart, sid));
	tcr = readl(dart->smmu + DART_S5L8960X_SMMU_TCR);
	tcr &= ~(0x80U << shift);
	tcr |= (val & 0x80U) << shift;
	writel(tcr, dart->smmu + DART_S5L8960X_SMMU_TCR);
	spin_unlock_irqrestore(&dart->tcr_lock, flags);
}

static void apple_dart_hw_disable_dma(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		dart->hw->write_tcr(dart, sid, dart->hw->tcr_disabled);
}

static void
apple_dart_hw_enable_bypass(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	WARN_ON(!stream_map->dart->supports_bypass);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		writel(dart->hw->tcr_bypass,
		       dart->regs + DART_TCR(dart, sid));
}

static u32 apple_dart_ttbr_value(struct apple_dart *dart, phys_addr_t paddr)
{
	return dart->hw->ttbr_valid |
	       (paddr >> dart->hw->ttbr_shift) << dart->hw->ttbr_addr_field_shift;
}

static void apple_dart_hw_set_ttbr(struct apple_dart_stream_map *stream_map,
				   u8 idx, phys_addr_t paddr)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	WARN_ON(paddr & ((1 << dart->hw->ttbr_shift) - 1));
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		writel(apple_dart_ttbr_value(dart, paddr),
		       dart->regs + DART_TTBR(dart, sid, idx));
}

static void apple_dart_hw_clear_ttbr(struct apple_dart_stream_map *stream_map,
				     u8 idx)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		writel(0, dart->regs + DART_TTBR(dart, sid, idx));
}

static void
apple_dart_hw_clear_all_ttbrs(struct apple_dart_stream_map *stream_map)
{
	int i;

	for (i = 0; i < stream_map->dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);
}

static int
apple_dart_s5l8960x_command_locked(struct apple_dart_stream_map *stream_map,
				   u32 command)
{
	u32 command_reg;

	writel(stream_map->sidmap[0] << DART_S5L8960X_STREAM_COMMAND_SID_SHIFT |
	       command, stream_map->dart->regs + DART_S5L8960X_STREAM_COMMAND);

	return readl_poll_timeout_atomic(stream_map->dart->regs +
					 DART_S5L8960X_STREAM_COMMAND,
					 command_reg,
			!(command_reg & DART_S5L8960X_STREAM_COMMAND_BUSY), 1,
			DART_STREAM_COMMAND_BUSY_TIMEOUT);
}

static int
apple_dart_s5l8960x_hw_stream_command(struct apple_dart_stream_map *stream_map,
				      u32 command)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&stream_map->dart->lock, flags);
	ret = apple_dart_s5l8960x_command_locked(stream_map, command);
	spin_unlock_irqrestore(&stream_map->dart->lock, flags);

	if (ret) {
		dev_err(stream_map->dart->dev,
			"busy bit did not clear after command %x for streams %lx\n",
			command, stream_map->sidmap[0]);
		return ret;
	}

	return 0;
}

static int
apple_dart_t8020_hw_stream_command(struct apple_dart_stream_map *stream_map,
			     u32 command)
{
	unsigned long flags;
	int ret, i;
	u32 command_reg;

	spin_lock_irqsave(&stream_map->dart->lock, flags);

	for (i = 0; i < BITS_TO_U32(stream_map->dart->num_streams); i++)
		writel(stream_map->sidmap[i],
		       stream_map->dart->regs + DART_T8020_STREAM_SELECT + 4 * i);
	writel(command, stream_map->dart->regs + DART_T8020_STREAM_COMMAND);

	ret = readl_poll_timeout_atomic(
		stream_map->dart->regs + DART_T8020_STREAM_COMMAND, command_reg,
		!(command_reg & DART_T8020_STREAM_COMMAND_BUSY), 1,
		DART_STREAM_COMMAND_BUSY_TIMEOUT);

	spin_unlock_irqrestore(&stream_map->dart->lock, flags);

	if (ret) {
		dev_err(stream_map->dart->dev,
			"busy bit did not clear after command %x for streams %lx\n",
			command, stream_map->sidmap[0]);
		return ret;
	}

	return 0;
}

static int
apple_dart_t8110_hw_tlb_command(struct apple_dart_stream_map *stream_map,
				u32 command)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	int ret = 0;
	int sid;

	spin_lock_irqsave(&dart->lock, flags);

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		u32 val = FIELD_PREP(DART_T8110_TLB_CMD_OP, command) |
			FIELD_PREP(DART_T8110_TLB_CMD_STREAM, sid);
		writel(val, dart->regs + DART_T8110_TLB_CMD);

		ret = readl_poll_timeout_atomic(
			dart->regs + DART_T8110_TLB_CMD, val,
			!(val & DART_T8110_TLB_CMD_BUSY), 1,
			DART_STREAM_COMMAND_BUSY_TIMEOUT);

		if (ret)
			break;

	}

	spin_unlock_irqrestore(&dart->lock, flags);

	if (ret) {
		dev_err(stream_map->dart->dev,
			"busy bit did not clear after command %x for stream %d\n",
			command, sid);
		return ret;
	}

	return 0;
}

static int
apple_dart_s5l8960x_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	return apple_dart_s5l8960x_hw_stream_command(
		stream_map, DART_S5L8960X_STREAM_COMMAND_INVALIDATE);
}

static int
apple_dart_t8020_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	return apple_dart_t8020_hw_stream_command(
		stream_map, DART_T8020_STREAM_COMMAND_INVALIDATE);
}

/*
 * iOS selects the streams, writes the command and waits while the command
 * is pending (bits 31:12) and busy (bit 3), for up to 1 ms.
 */
static int
apple_dart_t8015_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	u32 command_reg;
	int ret, i;

	spin_lock_irqsave(&dart->lock, flags);
	for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		writel(stream_map->sidmap[i],
		       dart->regs + DART_T8020_STREAM_SELECT + 4 * i);
	writel(DART_T8015_STREAM_COMMAND_INVALIDATE,
	       dart->regs + DART_T8020_STREAM_COMMAND);
	ret = readl_poll_timeout_atomic(dart->regs + DART_T8020_STREAM_COMMAND,
			command_reg,
			!(command_reg & DART_T8015_STREAM_COMMAND_PENDING) ||
			!(command_reg & DART_T8015_STREAM_COMMAND_BUSY),
			1, DART_STREAM_COMMAND_BUSY_TIMEOUT);
	spin_unlock_irqrestore(&dart->lock, flags);

	if (ret)
		dev_err(dart->dev,
			"invalidation did not complete for streams %lx: %08x\n",
			stream_map->sidmap[0], command_reg);
	return ret;
}

/* The error reflector, diag and fetch configuration, from the ADT via the DT */
static void apple_dart_t8015_set_configs(struct apple_dart *dart)
{
	if (dart->has_error_reflector)
		writel(dart->error_reflector,
		       dart->regs + DART_T8015_ERROR_REFLECTOR);
	if (dart->has_diag_config)
		writel(dart->diag_config, dart->regs + DART_T8015_DIAG_CONFIG);
	if (dart->has_fetch_config)
		writel(dart->fetch_config, dart->regs + DART_T8015_FETCH_CONFIG);
	if (dart->smmu && dart->has_error_reflector)
		writel(dart->error_reflector,
		       dart->smmu + DART_S5L8960X_SMMU_REFLECTOR);
}

/* Page tables and IOVA window of the S5L8960X family */
static bool apple_dart_s5l8960x_family(struct apple_dart *dart)
{
	return dart->hw->type == DART_S5L8960X || dart->hw->type == DART_T8015;
}

static int
apple_dart_t8110_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	return apple_dart_t8110_hw_tlb_command(
		stream_map, DART_T8110_TLB_CMD_OP_FLUSH_SID);
}

static void apple_dart_s5l8960x_set_reflector(struct apple_dart *dart)
{
	if (dart->has_error_reflector)
		writel(dart->error_reflector,
		       dart->regs + DART_S5L8960X_ERROR_REFLECTOR);
	if (dart->smmu && dart->has_error_reflector)
		writel(dart->error_reflector,
		       dart->smmu + DART_S5L8960X_SMMU_REFLECTOR);
}

/* The configuration iOS writes after the TCR: fetch, then diag */
static void apple_dart_s5l8960x_set_configs(struct apple_dart *dart)
{
	if (dart->has_fetch_config)
		writel(dart->fetch_config,
		       dart->regs + DART_S5L8960X_FETCH_CONFIG);
	if (dart->has_diag_config)
		writel(dart->diag_config,
		       dart->regs + DART_S5L8960X_DIAG_CONFIG);
	if (dart->smmu)
		writel(0, dart->smmu + DART_S5L8960X_SMMU_DIAG);
}

static void apple_dart_hw_set_bypass_address(struct apple_dart *dart)
{
	int sid;

	for_each_set_bit(sid, dart->bypass_address_streams, DART_MAX_STREAMS)
		writel(field_prep(dart->hw->tcr_bypass_address, dart->bypass_address[sid]),
		       dart->regs + DART_TCR(dart, sid));
}

static int apple_dart_hw_reset(struct apple_dart *dart)
{
	u32 config;
	struct apple_dart_stream_map stream_map;
	int i;

	if (dart->hw->early_error_reflector)
		apple_dart_s5l8960x_set_reflector(dart);

	config = readl(dart->regs + dart->hw->lock);
	if (config & dart->hw->lock_bit) {
		dev_err(dart->dev, "DART is locked down until reboot: %08x\n",
			config);
		return -EINVAL;
	}

	stream_map.dart = dart;
	bitmap_zero(stream_map.sidmap, DART_MAX_STREAMS);
	bitmap_set(stream_map.sidmap, 0, dart->num_streams);
	apple_dart_hw_disable_dma(&stream_map);
	apple_dart_hw_clear_all_ttbrs(&stream_map);
	apple_dart_hw_set_bypass_address(dart);

	/* enable all streams globally since TCR is used to control isolation */
	if (dart->hw->enable_streams)
		for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
			writel(U32_MAX, dart->regs + dart->hw->enable_streams + 4 * i);

	/* clear any pending errors before the interrupt is unmasked */
	writel(readl(dart->regs + dart->hw->error), dart->regs + dart->hw->error);
	if (dart->smmu)
		writel(readl(dart->smmu + DART_S5L8960X_SMMU_ERROR),
		       dart->smmu + DART_S5L8960X_SMMU_ERROR);

	if (dart->hw->type == DART_T8110)
		writel(0,  dart->regs + DART_T8110_ERROR_MASK);

	/*
	 * S5L8960X DART only supports TLB invalidation if translation is
	 * enabled. Program its global configuration in iOS's order instead; it
	 * is written again when translation is set up, since a DART inside a
	 * PCIe port loses it when the port powers up.
	 */
	if (dart->hw->type == DART_S5L8960X) {
		apple_dart_s5l8960x_set_reflector(dart);
		apple_dart_s5l8960x_set_configs(dart);
		return 0;
	}

	/* Like the S5L8960X, its port can still be down: invalidate on attach */
	if (dart->hw->type == DART_T8015) {
		apple_dart_t8015_set_configs(dart);
		return 0;
	}

	return dart->hw->invalidate_tlb(&stream_map);
}

static int
apple_dart_s5l8960x_reload_configuration(struct apple_dart *dart, u32 sid)
{
	struct apple_dart_stream_map stream_map = { .dart = dart };
	u32 ttbr[DART_S5L8960X_MAX_STREAMS][DART_MAX_TTBR];
	u32 shift = sid * DART_S5L8960X_TCR_BITS_PER_STREAM;
	unsigned long flags;
	unsigned int idx, stream;
	u32 diag_config;
	u32 fetch_config;
	u32 command = DART_S5L8960X_STREAM_COMMAND_INVALIDATE;
	u32 remap;
	u32 tcr, smmu_tcr = 0;
	int ret;

	spin_lock_irqsave(&dart->lock, flags);
	diag_config = readl(dart->regs + DART_S5L8960X_DIAG_CONFIG);
	fetch_config = readl(dart->regs + DART_S5L8960X_FETCH_CONFIG);
	remap = readl(dart->regs + DART_S5L8960X_REMAP);
	tcr = readl(dart->regs + DART_S5L8960X_TCR);
	if (dart->smmu)
		smmu_tcr = readl(dart->smmu + DART_S5L8960X_SMMU_TCR);

	for (stream = 0; stream < dart->num_streams; stream++)
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			ttbr[stream][idx] = readl(dart->regs +
						       DART_TTBR(dart, stream, idx));

	/*
	 * Configuration from the device tree takes precedence over what the
	 * firmware retained, so that both paths program the same values.
	 */
	if (dart->has_diag_config)
		diag_config = dart->diag_config;
	if (dart->has_fetch_config)
		fetch_config = dart->fetch_config;

	/*
	 * Apple's manual-availability path restores the remap and TTBR state,
	 * invalidates all streams, then restores TCR and the remaining config.
	 * Keep the selected stream translated while issuing the S5L8960X command.
	 */
	tcr &= ~(0xff << shift);
	tcr |= (dart->hw->tcr_enabled & 0xff) << shift;
	smmu_tcr = (smmu_tcr & ~(0x80U << shift)) |
		   ((dart->hw->tcr_enabled & 0x80U) << shift);
	apple_dart_s5l8960x_set_reflector(dart);
	apple_dart_s5l8960x_write_tcr(dart, sid, dart->hw->tcr_enabled);
	writel(remap, dart->regs + DART_S5L8960X_REMAP);
	for (stream = 0; stream < dart->num_streams; stream++)
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			writel(ttbr[stream][idx], dart->regs +
						      DART_TTBR(dart, stream, idx));

	bitmap_set(stream_map.sidmap, 0, dart->num_streams);
	ret = apple_dart_s5l8960x_command_locked(&stream_map, command);

	writel(tcr, dart->regs + DART_S5L8960X_TCR);
	if (dart->smmu)
		writel(smmu_tcr, dart->smmu + DART_S5L8960X_SMMU_TCR);
	writel(fetch_config, dart->regs + DART_S5L8960X_FETCH_CONFIG);
	writel(diag_config, dart->regs + DART_S5L8960X_DIAG_CONFIG);
	spin_unlock_irqrestore(&dart->lock, flags);

	if (ret)
		dev_err(dart->dev,
			"busy bit did not clear while reloading configuration\n");

	return ret;
}

/*
 * iOS's AppleT8015DART reloadConfiguration: rewrite the error reflector and
 * the retained TTBRs, issue command 2, restore the fetch and diag config,
 * then invalidate all streams.
 */
static int
apple_dart_t8015_reload_configuration(struct apple_dart *dart, u32 sid)
{
	struct apple_dart_stream_map stream_map = { .dart = dart };
	unsigned int idx, stream;
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&dart->lock, flags);
	if (dart->has_error_reflector)
		writel(dart->error_reflector,
		       dart->regs + DART_T8015_ERROR_REFLECTOR);
	for (stream = 0; stream < dart->num_streams; stream++)
		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			val = readl(dart->regs + DART_TTBR(dart, stream, idx));
			writel(val, dart->regs + DART_TTBR(dart, stream, idx));
		}
	writel(2, dart->regs + DART_T8020_STREAM_COMMAND);
	if (dart->has_fetch_config)
		writel(dart->fetch_config, dart->regs + DART_T8015_FETCH_CONFIG);
	if (dart->has_diag_config)
		writel(dart->diag_config, dart->regs + DART_T8015_DIAG_CONFIG);
	spin_unlock_irqrestore(&dart->lock, flags);

	bitmap_set(stream_map.sidmap, 0, dart->num_streams);
	return apple_dart_t8015_hw_invalidate_tlb(&stream_map);
}

int apple_dart_reload_configuration(struct device_node *np, u32 sid)
{
	struct platform_device *pdev;
	struct apple_dart *dart;
	int ret;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -EPROBE_DEFER;

	dart = platform_get_drvdata(pdev);
	if (!dart) {
		ret = -EPROBE_DEFER;
		goto out_put_device;
	}
	if (!apple_dart_s5l8960x_family(dart)) {
		ret = -EOPNOTSUPP;
		goto out_put_device;
	}
	if (sid >= dart->num_streams) {
		ret = -EINVAL;
		goto out_put_device;
	}

	mutex_lock(&apple_dart_groups_lock);
	if (dart->sid2group[sid])
		ret = -EBUSY;
	else if (dart->hw->type == DART_T8015)
		ret = apple_dart_t8015_reload_configuration(dart, sid);
	else
		ret = apple_dart_s5l8960x_reload_configuration(dart, sid);
	mutex_unlock(&apple_dart_groups_lock);

out_put_device:
	put_device(&pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_reload_configuration);

/*
 * A DART that didn't confirm an invalidation may still translate through stale
 * entries. An S5L8960X DART can lose its state together with the PCIe port it
 * sits in, so fail closed there: block the domain's streams and refuse new
 * mappings from then on.
 */
static void apple_dart_domain_block(struct apple_dart_domain *domain,
				    struct apple_dart_stream_map *stream_map,
				    int error)
{
	if (!apple_dart_s5l8960x_family(stream_map->dart))
		return;

	apple_dart_hw_disable_dma(stream_map);
	if (!READ_ONCE(domain->flush_error)) {
		WRITE_ONCE(domain->flush_error, error);
		dev_err(stream_map->dart->dev,
			"blocking DMA for streams %lx: %d\n",
			stream_map->sidmap[0], error);
	}
}

/*
 * A DART with runtime PM ("apple,runtime-pm") sits in a power domain its
 * masters turn off while idle. Powered off, it caches nothing and keeps no
 * state, and resume restores its tables, so a flush skips it then. Anything
 * else that writes its registers powers it first. Other DARTs are always on.
 */
static bool apple_dart_rpm_get_if_active(struct apple_dart *dart)
{
	return !dart->rpm || pm_runtime_get_if_active(dart->dev) > 0;
}

static int apple_dart_rpm_get(struct apple_dart *dart)
{
	return dart->rpm ? pm_runtime_resume_and_get(dart->dev) : 0;
}

static void apple_dart_rpm_put(struct apple_dart *dart)
{
	if (dart->rpm)
		pm_runtime_put(dart->dev);
}

static int apple_dart_domain_flush_tlb(struct apple_dart_domain *domain)
{
	int i, j, ret, err = 0;
	struct apple_dart_atomic_stream_map *domain_stream_map;
	struct apple_dart_stream_map stream_map;

	for_each_stream_map(i, domain, domain_stream_map) {
		stream_map.dart = domain_stream_map->dart;

		for (j = 0; j < BITS_TO_LONGS(stream_map.dart->num_streams); j++)
			stream_map.sidmap[j] = atomic_long_read(&domain_stream_map->sidmap[j]);

		if (!apple_dart_rpm_get_if_active(stream_map.dart))
			continue;
		ret = stream_map.dart->hw->invalidate_tlb(&stream_map);
		if (ret) {
			apple_dart_domain_block(domain, &stream_map, ret);
			err = ret;
		}
		apple_dart_rpm_put(stream_map.dart);
	}

	return err ?: READ_ONCE(domain->flush_error);
}

static void apple_dart_flush_iotlb_all(struct iommu_domain *domain)
{
	apple_dart_domain_flush_tlb(to_dart_domain(domain));
}

static void apple_dart_iotlb_sync(struct iommu_domain *domain,
				  struct iommu_iotlb_gather *gather)
{
	apple_dart_domain_flush_tlb(to_dart_domain(domain));
}

static int apple_dart_iotlb_sync_map(struct iommu_domain *domain,
				     unsigned long iova, size_t size)
{
	return apple_dart_domain_flush_tlb(to_dart_domain(domain));
}

static phys_addr_t apple_dart_iova_to_phys(struct iommu_domain *domain,
					   dma_addr_t iova)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;

	if (!ops)
		return 0;

	return ops->iova_to_phys(ops, iova & dart_domain->mask);
}

static int apple_dart_map_pages(struct iommu_domain *domain, unsigned long iova,
				phys_addr_t paddr, size_t pgsize,
				size_t pgcount, int prot, gfp_t gfp,
				size_t *mapped)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;

	if (!ops)
		return -ENODEV;
	if (READ_ONCE(dart_domain->flush_error))
		return READ_ONCE(dart_domain->flush_error);

	return ops->map_pages(ops, iova & dart_domain->mask, paddr, pgsize,
			      pgcount, prot, gfp, mapped);
}

static size_t apple_dart_unmap_pages(struct iommu_domain *domain,
				     unsigned long iova, size_t pgsize,
				     size_t pgcount,
				     struct iommu_iotlb_gather *gather)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;

	return ops->unmap_pages(ops, iova & dart_domain->mask, pgsize, pgcount,
				gather);
}

static bool apple_dart_streams_tcr_is(struct apple_dart_stream_map *stream_map,
				      u32 tcr)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	/* Only the streams of this map: other bytes belong to other masters */
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		if (dart->hw->read_tcr(dart, sid) != tcr ||
		    !apple_dart_s5l8960x_smmu_tcr_matches(dart, sid))
			return false;

	return true;
}

static bool apple_dart_streams_ttbrs_are(struct apple_dart_stream_map *stream_map,
					 struct io_pgtable_cfg *pgtbl_cfg)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned int n_ttbrs = pgtbl_cfg->apple_dart_cfg.n_ttbrs;
	int sid, i;
	u32 expected;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		for (i = 0; i < dart->hw->ttbr_count; i++) {
			expected = 0;
			if (i < n_ttbrs)
				expected = apple_dart_ttbr_value(dart,
						pgtbl_cfg->apple_dart_cfg.ttbr[i]);
			if (readl(dart->regs + DART_TTBR(dart, sid, i)) != expected)
				return false;
		}
	}

	return true;
}

/*
 * The S5L8960X sequence of iOS's AppleS5L8960XDART hardware init
 * (0xfffffff005fb5b58): streams off, error reflector, stream tables, TCR
 * (read back), fetch and diag configuration, then the invalidation, which
 * this DART only accepts with translation enabled. Every step that can be
 * read back is checked, and a failure leaves the streams blocked.
 */
static int
apple_dart_s5l8960x_setup_translation(struct apple_dart_domain *domain,
				      struct apple_dart_stream_map *stream_map,
				      struct io_pgtable_cfg *pgtbl_cfg)
{
	struct apple_dart *dart = stream_map->dart;
	int i, ret;

	apple_dart_s5l8960x_rearm_faults(dart);
	apple_dart_hw_disable_dma(stream_map);
	if (!apple_dart_streams_tcr_is(stream_map, dart->hw->tcr_disabled)) {
		ret = -EIO;
		goto fail;
	}

	apple_dart_s5l8960x_set_reflector(dart);

	for (i = 0; i < pgtbl_cfg->apple_dart_cfg.n_ttbrs; ++i)
		apple_dart_hw_set_ttbr(stream_map, i,
				       pgtbl_cfg->apple_dart_cfg.ttbr[i]);
	for (; i < dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);

	apple_dart_hw_enable_translation(stream_map,
					 pgtbl_cfg->apple_dart_cfg.n_levels);
	if (!apple_dart_streams_tcr_is(stream_map, dart->hw->tcr_enabled)) {
		ret = -EIO;
		goto fail;
	}

	apple_dart_s5l8960x_set_configs(dart);

	ret = dart->hw->invalidate_tlb(stream_map);
	if (ret)
		goto fail;

	if (!apple_dart_streams_ttbrs_are(stream_map, pgtbl_cfg)) {
		ret = -EIO;
		goto fail;
	}

	return 0;

fail:
	dev_err(dart->dev, "translation setup for streams %lx failed: %d\n",
		stream_map->sidmap[0], ret);
	apple_dart_domain_block(domain, stream_map, ret);
	return ret;
}

/* As on the S5L8960X, check every write: a powered-down port drops them */
static int
apple_dart_t8015_setup_translation(struct apple_dart_domain *domain,
				   struct apple_dart_stream_map *stream_map,
				   struct io_pgtable_cfg *pgtbl_cfg)
{
	struct apple_dart *dart = stream_map->dart;
	int i, ret = -EIO;

	apple_dart_hw_disable_dma(stream_map);
	apple_dart_t8015_set_configs(dart);

	for (i = 0; i < pgtbl_cfg->apple_dart_cfg.n_ttbrs; ++i)
		apple_dart_hw_set_ttbr(stream_map, i,
				       pgtbl_cfg->apple_dart_cfg.ttbr[i]);
	for (; i < dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);
	if (!apple_dart_streams_ttbrs_are(stream_map, pgtbl_cfg))
		goto fail;

	apple_dart_hw_enable_translation(stream_map,
					 pgtbl_cfg->apple_dart_cfg.n_levels);
	if (!apple_dart_streams_tcr_is(stream_map, dart->hw->tcr_enabled))
		goto fail;

	ret = dart->hw->invalidate_tlb(stream_map);
	if (!ret)
		return 0;

fail:
	dev_err(dart->dev, "translation setup for streams %lx failed: %d\n",
		stream_map->sidmap[0], ret);
	apple_dart_domain_block(domain, stream_map, ret);
	return ret;
}

static int
apple_dart_setup_translation(struct apple_dart_domain *domain,
			     struct apple_dart_stream_map *stream_map)
{
	int i;
	struct io_pgtable_cfg *pgtbl_cfg =
		&io_pgtable_ops_to_pgtable(domain->pgtbl_ops)->cfg;
	struct apple_dart *dart = stream_map->dart;

	if (dart->hw->type == DART_S5L8960X)
		return apple_dart_s5l8960x_setup_translation(domain, stream_map,
							     pgtbl_cfg);
	if (dart->hw->type == DART_T8015)
		return apple_dart_t8015_setup_translation(domain, stream_map,
							  pgtbl_cfg);

	for (i = 0; i < pgtbl_cfg->apple_dart_cfg.n_ttbrs; ++i)
		apple_dart_hw_set_ttbr(stream_map, i,
				       pgtbl_cfg->apple_dart_cfg.ttbr[i]);
	for (; i < dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);

	apple_dart_hw_enable_translation(stream_map,
					 pgtbl_cfg->apple_dart_cfg.n_levels);
	return dart->hw->invalidate_tlb(stream_map);
}

static int apple_dart_finalize_domain(struct apple_dart_domain *dart_domain,
				      struct apple_dart_master_cfg *cfg)
{
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	struct io_pgtable_cfg pgtbl_cfg;
	u32 ias = min_t(u32, dart->ias, fls64(cfg->dma_max));
	int ret = 0;
	int i, j;

	if (dart->pgsize > PAGE_SIZE)
		return -EINVAL;

	mutex_lock(&dart_domain->init_lock);

	if (dart_domain->finalized)
		goto done;

	/*
	 * S5L8960X DARTs see IOVAs relative to the window base: behind the A9
	 * PCIe root complex, IOVA 0xbbffe000 of the window at 0x80000000
	 * reaches the DART as 0x3bffe000. The tables are indexed the same way
	 * by masking the base off below, which equals subtracting it only if
	 * the base is aligned beyond the window size.
	 */
	if (apple_dart_s5l8960x_family(dart) && cfg->dma_min &&
	    cfg->dma_max - cfg->dma_min >= (cfg->dma_min & -cfg->dma_min)) {
		dev_err(dart->dev, "DMA window %pad..%pad is not base-aligned\n",
			&cfg->dma_min, &cfg->dma_max);
		ret = -EINVAL;
		goto done;
	}

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		dart_domain->stream_maps[i].dart = cfg->stream_maps[i].dart;
		for (j = 0; j < BITS_TO_LONGS(dart->num_streams); j++)
			atomic_long_set(&dart_domain->stream_maps[i].sidmap[j],
					cfg->stream_maps[i].sidmap[j]);
	}

	pgtbl_cfg = (struct io_pgtable_cfg){
		.pgsize_bitmap = dart->pgsize,
		.ias = ias,
		.oas = dart->oas,
		.coherent_walk = 1,
		.iommu_dev = dart->dev,
	};
	if (apple_dart_s5l8960x_family(dart))
		pgtbl_cfg.quirks |= IO_PGTABLE_QUIRK_APPLE_DART_S5L8960X;
	if (dart->hw->no_perms ||
	    (dart->hw->no_perms_4k && dart->pgsize == SZ_4K))
		pgtbl_cfg.quirks |= IO_PGTABLE_QUIRK_NO_PERMS;

	dart_domain->pgtbl_ops = alloc_io_pgtable_ops(dart->hw->fmt, &pgtbl_cfg,
						      &dart_domain->domain);
	if (!dart_domain->pgtbl_ops) {
		ret = -ENOMEM;
		goto done;
	}

	if (apple_dart_s5l8960x_family(dart))
		dart_domain->mask = ~cfg->dma_min;
	else
		dart_domain->mask = DMA_BIT_MASK(pgtbl_cfg.ias);

	dart_domain->domain.pgsize_bitmap = pgtbl_cfg.pgsize_bitmap;
	dart_domain->domain.geometry.aperture_start = cfg->dma_min;
	dart_domain->domain.geometry.aperture_end = cfg->dma_max;
	dart_domain->domain.geometry.force_aperture = true;

	dart_domain->finalized = true;

done:
	mutex_unlock(&dart_domain->init_lock);
	return ret;
}

static int
apple_dart_mod_streams(struct apple_dart_atomic_stream_map *domain_maps,
		       struct apple_dart_stream_map *master_maps,
		       bool add_streams)
{
	int i, j;

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (domain_maps[i].dart != master_maps[i].dart)
			return -EINVAL;
	}

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (!domain_maps[i].dart)
			break;
		for (j = 0; j < BITS_TO_LONGS(domain_maps[i].dart->num_streams); j++) {
			if (add_streams)
				atomic_long_or(master_maps[i].sidmap[j],
					       &domain_maps[i].sidmap[j]);
			else
				atomic_long_and(~master_maps[i].sidmap[j],
						&domain_maps[i].sidmap[j]);
		}
	}

	return 0;
}

static int apple_dart_domain_add_streams(struct apple_dart_domain *domain,
					 struct apple_dart_master_cfg *cfg)
{
	return apple_dart_mod_streams(domain->stream_maps, cfg->stream_maps,
				      true);
}

static int apple_dart_attach_dev_paging(struct iommu_domain *domain,
					struct device *dev,
					struct iommu_domain *old)
{
	int ret, i;
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);

	ret = apple_dart_finalize_domain(dart_domain, cfg);
	if (ret)
		return ret;

	ret = apple_dart_domain_add_streams(dart_domain, cfg);
	if (ret)
		return ret;

	for_each_stream_map(i, cfg, stream_map) {
		ret = apple_dart_rpm_get(stream_map->dart);
		if (ret)
			return ret;
		ret = apple_dart_setup_translation(dart_domain, stream_map);
		apple_dart_rpm_put(stream_map->dart);
		if (ret)
			return ret;
	}
	return 0;
}

static int apple_dart_attach_dev_identity(struct iommu_domain *domain,
					  struct device *dev,
					  struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i;

	if (!cfg->supports_bypass)
		return -EINVAL;

	for_each_stream_map(i, cfg, stream_map) {
		if (apple_dart_rpm_get(stream_map->dart))
			continue;
		apple_dart_hw_enable_bypass(stream_map);
		apple_dart_rpm_put(stream_map->dart);
	}
	return 0;
}

static const struct iommu_domain_ops apple_dart_identity_ops = {
	.attach_dev = apple_dart_attach_dev_identity,
};

static struct iommu_domain apple_dart_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &apple_dart_identity_ops,
};

static int apple_dart_attach_dev_blocked(struct iommu_domain *domain,
					 struct device *dev,
					 struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i;

	for_each_stream_map(i, cfg, stream_map) {
		if (apple_dart_rpm_get(stream_map->dart))
			continue;
		apple_dart_hw_disable_dma(stream_map);
		apple_dart_s5l8960x_rearm_faults(stream_map->dart);
		apple_dart_rpm_put(stream_map->dart);
	}
	return 0;
}

static const struct iommu_domain_ops apple_dart_blocked_ops = {
	.attach_dev = apple_dart_attach_dev_blocked,
};

static struct iommu_domain apple_dart_blocked_domain = {
	.type = IOMMU_DOMAIN_BLOCKED,
	.ops = &apple_dart_blocked_ops,
};

static struct iommu_device *apple_dart_probe_device(struct device *dev)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i;

	if (!cfg)
		return ERR_PTR(-ENODEV);

	for_each_stream_map(i, cfg, stream_map)
		device_link_add(
			dev, stream_map->dart->dev,
			DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_SUPPLIER);

	return &cfg->stream_maps[0].dart->iommu;
}

static void apple_dart_release_device(struct device *dev)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);

	kfree(cfg);
}

static struct iommu_domain *apple_dart_domain_alloc_paging(struct device *dev)
{
	struct apple_dart_domain *dart_domain;

	dart_domain = kzalloc_obj(*dart_domain);
	if (!dart_domain)
		return NULL;

	mutex_init(&dart_domain->init_lock);

	if (dev) {
		struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
		int ret;

		ret = apple_dart_finalize_domain(dart_domain, cfg);
		if (ret) {
			kfree(dart_domain);
			return ERR_PTR(ret);
		}
	}
	return &dart_domain->domain;
}

static void apple_dart_domain_free(struct iommu_domain *domain)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);

	free_io_pgtable_ops(dart_domain->pgtbl_ops);

	kfree(dart_domain);
}

static int apple_dart_of_xlate(struct device *dev,
			       const struct of_phandle_args *args)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct platform_device *iommu_pdev = of_find_device_by_node(args->np);
	struct apple_dart *dart = platform_get_drvdata(iommu_pdev);
	struct apple_dart *cfg_dart;
	dma_addr_t dma_max = DMA_BIT_MASK(dart->ias);
	dma_addr_t dma_min = 0;
	int i, sid;

	put_device(&iommu_pdev->dev);

	if (args->args_count != 1 && args->args_count != 5)
		return -EINVAL;

	sid = args->args[0];

	if (args->args_count == 5) {
		dma_addr_t length = ((dma_addr_t)args->args[3] << 32) | args->args[4];

		if (!length)
			return -EINVAL;

		dma_min = ((dma_addr_t)args->args[1] << 32) | args->args[2];

		if (!IS_ALIGNED(dma_min, dart->pgsize) ||
		    !IS_ALIGNED(length, dart->pgsize)) {
			dev_err(dev, "Unaligned DMA window %pad, %pad (0x%x)\n",
				&dma_min, &length, dart->pgsize);
			return -EINVAL;
		}
		if (check_add_overflow(dma_min, length - 1, &dma_max)) {
			dev_err(dev, "DMA window length (%pad) overflows range for start %pad\n",
				&length, &dma_min);
			return -EINVAL;
		}

		/*
		 * Ensure that the DMA window does not exceed the DART's ias.
		 */
		if ((dma_min ^ dma_max) & ~DMA_BIT_MASK(dart->ias)) {
			dev_err(dev, "Invalid DMA window for ias=%d\n",
				dart->ias);
			return -EINVAL;
		}
	}

	if (!cfg) {
		cfg = kzalloc_obj(*cfg);
		if (!cfg)
			return -ENOMEM;
		/* Will be ANDed with DART capabilities */
		cfg->supports_bypass = true;
		/* Will be merged with other DARTs to the common range. */
		cfg->dma_min = dma_min;
		cfg->dma_max = dma_max;
	} else {
		if (dma_min >= cfg->dma_max || cfg->dma_min >= dma_max) {
			dev_err(dev, "non-overlapping DMA windows: %pad..%pad, %pad..%pad\n",
				&dma_min, &dma_max,
				&cfg->dma_min, &cfg->dma_max);
			return -EINVAL;
		}
		cfg->dma_min = max(dma_min, cfg->dma_min);
		cfg->dma_max = min(dma_max, cfg->dma_max);
	}
	dev_iommu_priv_set(dev, cfg);

	cfg_dart = cfg->stream_maps[0].dart;
	if (cfg_dart) {
		if (cfg_dart->pgsize != dart->pgsize)
			return -EINVAL;
		if (cfg_dart->ias != dart->ias)
			return -EINVAL;
	}

	cfg->supports_bypass &= dart->supports_bypass;

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (cfg->stream_maps[i].dart == dart) {
			set_bit(sid, cfg->stream_maps[i].sidmap);
			return 0;
		}
	}
	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (!cfg->stream_maps[i].dart) {
			cfg->stream_maps[i].dart = dart;
			set_bit(sid, cfg->stream_maps[i].sidmap);
			return 0;
		}
	}

	return -EINVAL;
}

static void apple_dart_release_group(void *iommu_data)
{
	int i, sid;
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *group_master_cfg = iommu_data;

	mutex_lock(&apple_dart_groups_lock);

	for_each_stream_map(i, group_master_cfg, stream_map)
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams)
			stream_map->dart->sid2group[sid] = NULL;

	kfree(iommu_data);
	mutex_unlock(&apple_dart_groups_lock);
}

static int apple_dart_merge_master_cfg(struct apple_dart_master_cfg *dst,
				       struct apple_dart_master_cfg *src)
{
	/*
	 * We know that this function is only called for groups returned from
	 * pci_device_group and that all Apple Silicon platforms never spread
	 * PCIe devices from the same bus across multiple DARTs such that we can
	 * just assume that both src and dst only have the same single DART.
	 */
	if (src->stream_maps[1].dart)
		return -EINVAL;
	if (dst->stream_maps[1].dart)
		return -EINVAL;
	if (src->stream_maps[0].dart != dst->stream_maps[0].dart)
		return -EINVAL;

	bitmap_or(dst->stream_maps[0].sidmap,
		  dst->stream_maps[0].sidmap,
		  src->stream_maps[0].sidmap,
		  dst->stream_maps[0].dart->num_streams);
	return 0;
}

static struct iommu_group *apple_dart_device_group(struct device *dev)
{
	int i, sid;
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *group_master_cfg;
	struct iommu_group *group = NULL;
	struct iommu_group *res = ERR_PTR(-EINVAL);

	mutex_lock(&apple_dart_groups_lock);

	for_each_stream_map(i, cfg, stream_map) {
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams) {
			struct iommu_group *stream_group =
				stream_map->dart->sid2group[sid];

			if (group && group != stream_group) {
				res = ERR_PTR(-EINVAL);
				goto out;
			}

			group = stream_group;
		}
	}

	if (group) {
		res = iommu_group_ref_get(group);
		goto out;
	}

#ifdef CONFIG_PCI
	if (dev_is_pci(dev))
		group = pci_device_group(dev);
	else
#endif
		group = generic_device_group(dev);

	res = ERR_PTR(-ENOMEM);
	if (!group)
		goto out;

	group_master_cfg = iommu_group_get_iommudata(group);
	if (group_master_cfg) {
		int ret;

		ret = apple_dart_merge_master_cfg(group_master_cfg, cfg);
		if (ret) {
			dev_err(dev, "Failed to merge DART IOMMU groups.\n");
			iommu_group_put(group);
			res = ERR_PTR(ret);
			goto out;
		}
	} else {
		group_master_cfg = kmemdup(cfg, sizeof(*group_master_cfg),
					   GFP_KERNEL);
		if (!group_master_cfg) {
			iommu_group_put(group);
			goto out;
		}

		iommu_group_set_iommudata(group, group_master_cfg,
			apple_dart_release_group);
	}

	for_each_stream_map(i, cfg, stream_map)
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams)
			stream_map->dart->sid2group[sid] = group;

	res = group;

out:
	mutex_unlock(&apple_dart_groups_lock);
	return res;
}

/*
 * A master that the boot loader left reading memory through this DART in
 * bypass, such as a display pipe scanning out its boot framebuffer, keeps
 * bypass until its driver has mapped those live addresses into the default
 * domain and calls iommu_deferred_attach(). Translation then never starts
 * under a fetch of an unmapped address.
 */
static bool apple_dart_is_attach_deferred(struct device *dev)
{
	return of_property_read_bool(dev->of_node,
				     "apple,dart-deferred-attach");
}

static int apple_dart_def_domain_type(struct device *dev)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);

	if (cfg->stream_maps[0].dart->pgsize > PAGE_SIZE)
		return IOMMU_DOMAIN_IDENTITY;
	if (!cfg->supports_bypass)
		return IOMMU_DOMAIN_DMA;

	return 0;
}

#ifndef CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR
/* Keep things compiling when CONFIG_PCIE_APPLE isn't selected */
#define CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR	0
#endif
#define DOORBELL_ADDR	(CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR & PAGE_MASK)

static void apple_dart_get_resv_regions(struct device *dev,
					struct list_head *head)
{
	if (IS_ENABLED(CONFIG_PCIE_APPLE) && dev_is_pci(dev)) {
		struct iommu_resv_region *region;
		int prot = IOMMU_WRITE | IOMMU_NOEXEC | IOMMU_MMIO;

		region = iommu_alloc_resv_region(DOORBELL_ADDR,
						 PAGE_SIZE, prot,
						 IOMMU_RESV_MSI, GFP_KERNEL);
		if (!region)
			return;

		list_add_tail(&region->list, head);
	}

	iommu_dma_get_resv_regions(dev, head);
}

static const struct iommu_ops apple_dart_iommu_ops = {
	.identity_domain = &apple_dart_identity_domain,
	.blocked_domain = &apple_dart_blocked_domain,
	.domain_alloc_paging = apple_dart_domain_alloc_paging,
	.probe_device = apple_dart_probe_device,
	.release_device = apple_dart_release_device,
	.device_group = apple_dart_device_group,
	.of_xlate = apple_dart_of_xlate,
	.def_domain_type = apple_dart_def_domain_type,
	.is_attach_deferred = apple_dart_is_attach_deferred,
	.get_resv_regions = apple_dart_get_resv_regions,
	.owner = THIS_MODULE,
	.default_domain_ops = &(const struct iommu_domain_ops) {
		.attach_dev	= apple_dart_attach_dev_paging,
		.map_pages	= apple_dart_map_pages,
		.unmap_pages	= apple_dart_unmap_pages,
		.flush_iotlb_all = apple_dart_flush_iotlb_all,
		.iotlb_sync	= apple_dart_iotlb_sync,
		.iotlb_sync_map	= apple_dart_iotlb_sync_map,
		.iova_to_phys	= apple_dart_iova_to_phys,
		.free		= apple_dart_domain_free,
	}
};

static irqreturn_t apple_dart_s5l8960x_smmu_irq(int irq, void *dev);

/* A DART that may be off: its fault interrupts only while it is on */
static irqreturn_t apple_dart_rpm_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	irqreturn_t ret;

	if (pm_runtime_get_if_active(dart->dev) <= 0)
		return IRQ_NONE;
	ret = dart->hw->irq_handler(irq, dart);
	pm_runtime_put(dart->dev);
	return ret;
}

static irqreturn_t apple_dart_rpm_smmu_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	irqreturn_t ret;

	if (pm_runtime_get_if_active(dart->dev) <= 0)
		return IRQ_NONE;
	ret = apple_dart_s5l8960x_smmu_irq(irq, dart);
	pm_runtime_put(dart->dev);
	return ret;
}

static irqreturn_t apple_dart_s5l8960x_smmu_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	u32 status, addr;

	if (!dart->smmu)
		return IRQ_NONE;
	status = readl(dart->smmu + DART_S5L8960X_SMMU_ERROR);
	if (!(status & DART_S5L8960X_ERROR_FLAG))
		return IRQ_NONE;
	addr = readl(dart->smmu + DART_S5L8960X_SMMU_ERROR_ADDR);
	dev_err_ratelimited(dart->dev, "SMMU fault: status %#x stream %u at %#x\n",
		status, (u32)FIELD_GET(DART_S5L8960X_ERROR_STREAM, status), addr);
	apple_dart_s5l8960x_note_fault(dart, irq,
				      dart->smmu + DART_S5L8960X_SMMU_ERROR, status);
	return IRQ_HANDLED;
}

static irqreturn_t apple_dart_s5l8960x_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	const char *fault_name = NULL;
	u32 error = readl(dart->regs + DART_S5L8960X_ERROR);
	u32 error_code = FIELD_GET(DART_S5L8960X_ERROR_CODE, error);
	u32 addr = readl(dart->regs + DART_S5L8960X_ERROR_ADDR);
	u8 stream_idx = FIELD_GET(DART_S5L8960X_ERROR_STREAM, error);

	if (!(error & DART_S5L8960X_ERROR_FLAG))
		return apple_dart_s5l8960x_smmu_irq(irq, dev);

	/* there should only be a single bit set but let's use == to be sure */
	if (error_code == DART_T8020_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8020_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8020_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(
		dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%x",
		error, stream_idx, error_code, fault_name, addr);

	apple_dart_s5l8960x_note_fault(dart, irq,
				      dart->regs + DART_S5L8960X_ERROR, error);
	return IRQ_HANDLED;
}

static irqreturn_t apple_dart_t8020_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	const char *fault_name = NULL;
	u32 error = readl(dart->regs + DART_T8020_ERROR);
	u32 error_code = FIELD_GET(DART_T8020_ERROR_CODE, error);
	u32 addr_lo = readl(dart->regs + DART_T8020_ERROR_ADDR_LO);
	u32 addr_hi = readl(dart->regs + DART_T8020_ERROR_ADDR_HI);
	u64 addr = addr_lo | (((u64)addr_hi) << 32);
	u8 stream_idx = FIELD_GET(DART_T8020_ERROR_STREAM, error);

	if (!(error & DART_T8020_ERROR_FLAG))
		return IRQ_NONE;

	/* there should only be a single bit set but let's use == to be sure */
	if (error_code == DART_T8020_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8020_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8020_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(
		dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%llx",
		error, stream_idx, error_code, fault_name, addr);

	writel(error, dart->regs + DART_T8020_ERROR);
	return IRQ_HANDLED;
}

/*
 * The T8015 DART reports what the T8020 does, and more: a cause may come with
 * other bits (0x84 was seen), bit 10 tells a write from a read, and 0x4c holds
 * the AXI ID of the master. iOS's AppleT8015DART asks the DART's client about
 * a fault; the A11's camera driver answers that it is fine, and the DART
 * then acknowledges it without a word. That ISP reads from addresses nobody
 * mapped while it streams, about once a frame, and the error reflector
 * completes those reads. "apple,ignore-read-faults" is that answer.
 */
static irqreturn_t apple_dart_t8015_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	u32 error = readl(dart->regs + DART_T8020_ERROR);
	u32 error_code = FIELD_GET(DART_T8020_ERROR_CODE, error);
	u32 addr = readl(dart->regs + DART_T8020_ERROR_ADDR_LO);
	u32 axi_id = readl(dart->regs + DART_T8015_ERROR_AXI_ID);
	u8 stream_idx = FIELD_GET(DART_T8020_ERROR_STREAM, error);
	bool write = error & DART_T8015_ERROR_WRITE;
	const char *fault_name;

	if (!(error & DART_T8020_ERROR_FLAG))
		return IRQ_NONE;

	if (error_code & DART_T8020_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else if (error_code & DART_T8020_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code & DART_T8020_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code & DART_T8020_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code & DART_T8020_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else
		fault_name = "unknown";

	if (dart->ignore_read_faults && !write &&
	    (error_code & (DART_T8020_ERROR_NO_TTBR | DART_T8020_ERROR_NO_PMD |
			   DART_T8020_ERROR_NO_PTE)))
		dev_dbg_ratelimited(dart->dev,
			"ignored read: status:0x%x stream:%d axi:0x%x (%s) at 0x%x",
			error, stream_idx, axi_id, fault_name, addr);
	else
		dev_err_ratelimited(dart->dev,
			"translation fault: status:0x%x stream:%d code:0x%x (%s, %s, AXI ID 0x%x) at 0x%x",
			error, stream_idx, error_code, fault_name,
			write ? "write" : "read", axi_id, addr);

	writel(error, dart->regs + DART_T8020_ERROR);
	return IRQ_HANDLED;
}

static irqreturn_t apple_dart_t8110_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	const char *fault_name = NULL;
	u32 error = readl(dart->regs + DART_T8110_ERROR);
	u32 error_code = FIELD_GET(DART_T8110_ERROR_CODE, error);
	u32 addr_lo = readl(dart->regs + DART_T8110_ERROR_ADDR_LO);
	u32 addr_hi = readl(dart->regs + DART_T8110_ERROR_ADDR_HI);
	u64 addr = addr_lo | (((u64)addr_hi) << 32);
	u8 stream_idx = FIELD_GET(DART_T8110_ERROR_STREAM, error);

	if (!(error & DART_T8110_ERROR_FLAG))
		return IRQ_NONE;

	/* there should only be a single bit set but let's use == to be sure */
	if (error_code == DART_T8110_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8110_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8110_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PGD)
		fault_name = "NO PGD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(
		dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%llx",
		error, stream_idx, error_code, fault_name, addr);

	writel(error, dart->regs + DART_T8110_ERROR);
	for (int i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		writel(U32_MAX, dart->regs + DART_T8110_ERROR_STREAMS + 4 * i);

	return IRQ_HANDLED;
}

static int apple_dart_s5l8960x_parse_config(struct apple_dart *dart)
{
	struct device_node *np = dart->dev->of_node;
	u64 reflector;
	int ret;

	ret = of_property_read_u64(np, "apple,error-reflector", &reflector);
	if (!ret) {
		if (!IS_ALIGNED(reflector, SZ_4K) ||
		    reflector >> 12 > U32_MAX) {
			dev_err(dart->dev, "invalid apple,error-reflector %#llx\n",
				reflector);
			return -EINVAL;
		}
		dart->error_reflector = reflector >> 12;
		dart->has_error_reflector = 1;
	} else if (ret != -EINVAL) {
		return ret;
	}

	ret = of_property_read_u32(np, "apple,fetch-config", &dart->fetch_config);
	if (!ret)
		dart->has_fetch_config = 1;
	else if (ret != -EINVAL)
		return ret;

	ret = of_property_read_u32(np, "apple,diag-config", &dart->diag_config);
	if (!ret)
		dart->has_diag_config = 1;
	else if (ret != -EINVAL)
		return ret;

	return 0;
}

/*
 * Streams a coprocessor uses for its own accesses pass through untranslated,
 * with an upper address byte the DART adds (the ADT's "bypass" and
 * "bypass-address"); iBoot sets them up, and a reset clears them.
 */
static int apple_dart_parse_bypass_address(struct apple_dart *dart)
{
	struct device_node *np = dart->dev->of_node;
	u32 sid, addr;
	int i, n;

	n = of_property_count_u32_elems(np, "apple,bypass-address");
	if (n == -EINVAL)
		return 0;
	if (n < 0 || n % 2 || !dart->hw->tcr_bypass_address) {
		dev_err(dart->dev, "invalid apple,bypass-address\n");
		return -EINVAL;
	}
	for (i = 0; i < n; i += 2) {
		of_property_read_u32_index(np, "apple,bypass-address", i, &sid);
		of_property_read_u32_index(np, "apple,bypass-address", i + 1, &addr);
		if (sid >= dart->num_streams || addr > U8_MAX) {
			dev_err(dart->dev, "invalid apple,bypass-address entry %u\n", sid);
			return -EINVAL;
		}
		set_bit(sid, dart->bypass_address_streams);
		dart->bypass_address[sid] = addr;
	}

	return 0;
}

static int apple_dart_probe(struct platform_device *pdev)
{
	int ret;
	u32 dart_params[4];
	struct resource *res, *smmu_res = NULL;
	struct apple_dart *dart;
	struct device *dev = &pdev->dev;

	dart = devm_kzalloc_obj(dev, *dart);
	if (!dart)
		return -ENOMEM;

	dart->dev = dev;
	dart->hw = of_device_get_match_data(dev);
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->tcr_lock);
	spin_lock_init(&dart->fault_lock);
	atomic_set(&dart->fault_count, 0);
	dart->smmu_irq = -1;

	dart->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(dart->regs))
		return PTR_ERR(dart->regs);

	if (resource_size(res) < 0x2000) {
		dev_err(dev, "MMIO region too small (%pr)\n", res);
		return -EINVAL;
	}

	if (apple_dart_s5l8960x_family(dart)) {
		smmu_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "smmu");
		if (smmu_res) {
			dart->smmu = devm_ioremap_resource(dev, smmu_res);
			if (IS_ERR(dart->smmu))
				return PTR_ERR(dart->smmu);
			dart->smmu_irq = platform_get_irq_byname_optional(pdev, "smmu");
			if (dart->smmu_irq == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			if (dart->smmu_irq < 0 && platform_irq_count(pdev) > 1) {
				dart->smmu_irq = platform_get_irq(pdev, 1);
				if (dart->smmu_irq < 0)
					return dart->smmu_irq;
			}
			/*
			 * Otherwise the DART's interrupt covers the SMMU too
			 * (dart-isp), and the DART's handler looks at both.
			 */
		}
	}

	dart->irq = platform_get_irq(pdev, 0);
	if (dart->irq < 0)
		return -ENODEV;

	ret = devm_clk_bulk_get_all(dev, &dart->clks);
	if (ret < 0)
		return ret;
	dart->num_clks = ret;

	ret = clk_bulk_prepare_enable(dart->num_clks, dart->clks);
	if (ret)
		return ret;

	if (dart->hw->type == DART_S5L8960X) {
		if (dart->smmu)
			dev_info(dev, "SMMU at %pR: tcr %08x error %08x reflector %08x bypass %08x\n",
				 smmu_res, readl(dart->smmu + DART_S5L8960X_SMMU_TCR),
				 readl(dart->smmu + DART_S5L8960X_SMMU_ERROR),
				 readl(dart->smmu + DART_S5L8960X_SMMU_REFLECTOR),
				 readl(dart->smmu + DART_S5L8960X_SMMU_BYPASS));
		dart->pgsize = SZ_4K;
		/*
		 * These DARTs only support bypass with offset due to address
		 * space limitations. What supports_bypass really means is
		 * supporting identity mapping through bypass, which is not
		 * possible on these types of DART.
		 */
		dart->supports_bypass = 0;
	} else if (dart->hw->type == DART_T8015) {
		/* No PARAMS registers; same window limits as the S5L8960X */
		dart->pgsize = SZ_4K;
		dart->supports_bypass = 0;
	} else {
		dart_params[0] = readl(dart->regs + DART_PARAMS1);
		dart_params[1] = readl(dart->regs + DART_PARAMS2);
		dart->pgsize = 1 << FIELD_GET(DART_PARAMS1_PAGE_SHIFT, dart_params[0]);
		dart->supports_bypass = dart_params[1] & DART_PARAMS2_BYPASS_SUPPORT;
	}

	switch (dart->hw->type) {
	case DART_S5L8960X:
	case DART_T8015:
	case DART_T8020:
	case DART_T6000:
		dart->ias = 32;
		dart->oas = dart->hw->oas;
		dart->num_streams = dart->hw->max_sid_count;
		break;

	case DART_T8110:
		dart_params[2] = readl(dart->regs + DART_T8110_PARAMS3);
		dart_params[3] = readl(dart->regs + DART_T8110_PARAMS4);
		dart->ias = FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, dart_params[2]);
		dart->oas = FIELD_GET(DART_T8110_PARAMS3_PA_WIDTH, dart_params[2]);
		dart->num_streams = FIELD_GET(DART_T8110_PARAMS4_NUM_SIDS, dart_params[3]);
		dart->four_level = dart->ias > 36;
		break;
	}

	if (dart->num_streams > DART_MAX_STREAMS) {
		dev_err(&pdev->dev, "Too many streams (%d > %d)\n",
			dart->num_streams, DART_MAX_STREAMS);
		ret = -EINVAL;
		goto err_clk_disable;
	}

	if (apple_dart_s5l8960x_family(dart)) {
		ret = apple_dart_s5l8960x_parse_config(dart);
		if (ret)
			goto err_clk_disable;
	}

	ret = apple_dart_parse_bypass_address(dart);
	if (ret)
		goto err_clk_disable;

	ret = apple_dart_hw_reset(dart);
	if (ret)
		goto err_clk_disable;

	dart->rpm = of_property_read_bool(dev->of_node, "apple,runtime-pm");
	dart->ignore_read_faults = of_property_read_bool(dev->of_node,
							 "apple,ignore-read-faults");
	ret = request_irq(dart->irq, dart->rpm ? apple_dart_rpm_irq : dart->hw->irq_handler,
			  IRQF_SHARED, "apple-dart fault handler", dart);
	if (ret)
		goto err_clk_disable;

	if (dart->smmu && dart->smmu_irq >= 0) {
		ret = request_irq(dart->smmu_irq,
				  dart->rpm ? apple_dart_rpm_smmu_irq :
					      apple_dart_s5l8960x_smmu_irq,
				  IRQF_SHARED, "apple-dart SMMU fault handler", dart);
		if (ret)
			goto err_free_irq;
		dart->smmu_irq_requested = true;
	}

	platform_set_drvdata(pdev, dart);

	if (dart->rpm) {
		/* On now; it goes off once no master needs it */
		pm_runtime_set_active(dev);
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			goto err_free_irq;
	}

	ret = iommu_device_sysfs_add(&dart->iommu, dev, NULL, "apple-dart.%s",
				     dev_name(&pdev->dev));
	if (ret)
		goto err_free_irq;

	ret = iommu_device_register(&dart->iommu, &apple_dart_iommu_ops, dev);
	if (ret)
		goto err_sysfs_remove;

	dev_info(
		&pdev->dev,
		"DART [pagesize %x, %d streams, bypass support: %d, bypass forced: %d, AS %d -> %d] initialized\n",
		dart->pgsize, dart->num_streams, dart->supports_bypass,
		dart->pgsize > PAGE_SIZE, dart->ias, dart->oas);
	return 0;

err_sysfs_remove:
	iommu_device_sysfs_remove(&dart->iommu);
err_free_irq:
	apple_dart_s5l8960x_rearm_faults(dart);
	if (dart->smmu_irq_requested)
		free_irq(dart->smmu_irq, dart);
	free_irq(dart->irq, dart);
err_clk_disable:
	clk_bulk_disable_unprepare(dart->num_clks, dart->clks);

	return ret;
}

static void apple_dart_remove(struct platform_device *pdev)
{
	struct apple_dart *dart = platform_get_drvdata(pdev);

	apple_dart_hw_reset(dart);
	apple_dart_s5l8960x_rearm_faults(dart);
	if (dart->smmu_irq_requested)
		free_irq(dart->smmu_irq, dart);
	free_irq(dart->irq, dart);

	iommu_device_unregister(&dart->iommu);
	iommu_device_sysfs_remove(&dart->iommu);

	clk_bulk_disable_unprepare(dart->num_clks, dart->clks);
}

static const struct apple_dart_hw apple_dart_hw_s5l8960x = {
	.type = DART_S5L8960X,
	.irq_handler = apple_dart_s5l8960x_irq,
	.invalidate_tlb = apple_dart_s5l8960x_hw_invalidate_tlb,
	.read_tcr = apple_dart_s5l8960x_read_tcr,
	.write_tcr = apple_dart_s5l8960x_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = DART_S5L8960X_MAX_STREAMS,

	.enable_streams = 0,
	.lock = 0,
	.lock_bit = 0,

	.error = DART_S5L8960X_ERROR,

	.tcr = DART_S5L8960X_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = 0,

	.ttbr = DART_S5L8960X_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t8015 = {
	.type = DART_T8015,
	.irq_handler = apple_dart_t8015_irq,
	.invalidate_tlb = apple_dart_t8015_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8015_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 16,

	.enable_streams = 0,
	.lock = 0,
	.lock_bit = 0,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = 0,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t7000 = {
	.type = DART_S5L8960X,
	.irq_handler = apple_dart_s5l8960x_irq,
	.invalidate_tlb = apple_dart_s5l8960x_hw_invalidate_tlb,
	.read_tcr = apple_dart_s5l8960x_read_tcr,
	.write_tcr = apple_dart_s5l8960x_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = DART_S5L8960X_MAX_STREAMS,

	.enable_streams = 0,
	.lock = 0,
	.lock_bit = 0,

	.error = DART_S5L8960X_ERROR,

	.tcr = DART_S5L8960X_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = 0,

	.ttbr = DART_S5L8960X_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,

	/*
	 * iOS 8.1 (AppleS5L8960XDART::_dartRecoverFromPowerdown,
	 * 0xffffff80026c5d40 in the J81 kernelcache) writes the error
	 * reflector before it reads or writes anything else.
	 */
	.early_error_reflector = true,
	/*
	 * Leaf protection bits. iOS's AppleS5L8960XDART writes A8X leaves as
	 * (pfn << 12) | 3, without the no-read (bit 8) and no-write (bit 7)
	 * bits, and the J81 PCIe DART was brought up with such leaves. Linux
	 * keeps the bits by default (RX buffers are mapped bidirectionally in
	 * brcmfmac for this reason). Whether this DART enforces them hasn't
	 * been tested: if device DMA faults with them, set this to true to map
	 * every page read/write as iOS does.
	 */
	.no_perms = false,
};

static const struct apple_dart_hw apple_dart_hw_t8020 = {
	.type = DART_T8020,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8020_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 16,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,
	.tcr_bypass_address = DART_T8020_TCR_BYPASS_ADDRESS,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,

	.no_perms_4k = true,
};

static const struct apple_dart_hw apple_dart_hw_t8103 = {
	.type = DART_T8020,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8020_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 16,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t8103_usb4 = {
	.type = DART_T8020,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8020_write_tcr,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 64,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = 0,

	.ttbr = DART_T8020_USB4_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t6000 = {
	.type = DART_T6000,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8020_write_tcr,
	.oas = 42,
	.fmt = APPLE_DART2,
	.max_sid_count = 16,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t8110 = {
	.type = DART_T8110,
	.irq_handler = apple_dart_t8110_irq,
	.invalidate_tlb = apple_dart_t8110_hw_invalidate_tlb,
	.read_tcr = apple_dart_t8020_read_tcr,
	.write_tcr = apple_dart_t8020_write_tcr,
	.fmt = APPLE_DART2,
	.max_sid_count = 256,

	.enable_streams = DART_T8110_ENABLE_STREAMS,
	.lock = DART_T8110_PROTECT,
	.lock_bit = DART_T8110_PROTECT_TTBR_TCR,

	.error = DART_T8110_ERROR,

	.tcr = DART_T8110_TCR,
	.tcr_enabled = DART_T8110_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_BYPASS_DART,
	.tcr_4level = DART_T8110_TCR_FOUR_LEVEL,

	.ttbr = DART_T8110_TTBR,
	.ttbr_valid = DART_T8110_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8110_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8110_TTBR_SHIFT,
	.ttbr_count = 1,
};

static __maybe_unused int apple_dart_suspend(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx;

	for (sid = 0; sid < dart->num_streams; sid++) {
		dart->save_tcr[sid] = dart->hw->read_tcr(dart, sid);
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			dart->save_ttbr[sid][idx] =
				readl(dart->regs + DART_TTBR(dart, sid, idx));
	}

	return 0;
}

/*
 * Did the DART keep its translation state over the sleep? A DART whose power
 * domain stayed on (the display pipe's, always on while it scans out) reads
 * back what was saved, with translation set up on some stream; one that lost
 * power reads its reset values.
 */
static bool apple_dart_kept_state(struct apple_dart *dart)
{
	unsigned int sid, idx;
	bool active = false;

	for (sid = 0; sid < dart->num_streams; sid++) {
		if (dart->hw->read_tcr(dart, sid) != dart->save_tcr[sid])
			return false;
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			if (readl(dart->regs + DART_TTBR(dart, sid, idx)) !=
			    dart->save_ttbr[sid][idx])
				return false;
		active |= dart->save_tcr[sid] != 0;
	}
	return active;
}

static __maybe_unused int apple_dart_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx;
	int ret;

	/*
	 * A DART that kept its state may still be translating for a master
	 * that never stopped, such as a display pipe scanning out: a reset
	 * would turn its translation off under it. Leave it as it is.
	 */
	if (apple_dart_kept_state(dart))
		return 0;

	ret = apple_dart_hw_reset(dart);
	if (ret) {
		dev_err(dev, "Failed to reset DART on resume\n");
		return ret;
	}

	for (sid = 0; sid < dart->num_streams; sid++) {
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			writel(dart->save_ttbr[sid][idx],
			       dart->regs + DART_TTBR(dart, sid, idx));
		dart->hw->write_tcr(dart, sid, dart->save_tcr[sid]);
	}

	return 0;
}

/* System sleep: a runtime-suspended DART is off already and stays so */
static __maybe_unused int apple_dart_sys_suspend(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart->rpm && pm_runtime_status_suspended(dev))
		return 0;
	return apple_dart_suspend(dev);
}

static __maybe_unused int apple_dart_sys_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart->rpm && pm_runtime_status_suspended(dev))
		return 0;
	return apple_dart_resume(dev);
}

static const struct dev_pm_ops apple_dart_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(apple_dart_sys_suspend, apple_dart_sys_resume)
	RUNTIME_PM_OPS(apple_dart_suspend, apple_dart_resume, NULL)
};

static const struct of_device_id apple_dart_of_match[] = {
	{ .compatible = "apple,s5l8960x-dart", .data = &apple_dart_hw_s5l8960x },
	{ .compatible = "apple,t7000-dart", .data = &apple_dart_hw_t7000 },
	{ .compatible = "apple,t8015-dart", .data = &apple_dart_hw_t8015 },
	{ .compatible = "apple,t8020-dart", .data = &apple_dart_hw_t8020 },
	{ .compatible = "apple,t8103-dart", .data = &apple_dart_hw_t8103 },
	{ .compatible = "apple,t8103-usb4-dart", .data = &apple_dart_hw_t8103_usb4 },
	{ .compatible = "apple,t8110-dart", .data = &apple_dart_hw_t8110 },
	{ .compatible = "apple,t6000-dart", .data = &apple_dart_hw_t6000 },
	{},
};
MODULE_DEVICE_TABLE(of, apple_dart_of_match);

static struct platform_driver apple_dart_driver = {
	.driver	= {
		.name			= "apple-dart",
		.of_match_table		= apple_dart_of_match,
		.suppress_bind_attrs    = true,
		.pm			= pm_ptr(&apple_dart_pm_ops),
	},
	.probe	= apple_dart_probe,
	.remove = apple_dart_remove,
};

module_platform_driver(apple_dart_driver);

MODULE_DESCRIPTION("IOMMU API for Apple's DART");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_LICENSE("GPL v2");
