// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host bridge driver for Apple H8P/H9P (S8003/T8010/T8015) and A8/A8X
 * (T7000) SoCs.
 *
 * The controller exposes an ECAM-compatible root complex after the SoC-specific
 * power, clock and PHY sequence has brought a port out of reset. The hardware
 * differs enough from the Apple Silicon PCIe controller to keep the H9P
 * initialization sequence separate, while still using the generic PCI bridge
 * and MSI subsystems.
 *
 * Copyright (C) 2020 Corellium LLC
 * Copyright (C) 2026 Paul Praschl <praschlpaul@g-p.at>
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irqchip/irq-msi-lib.h>
#include <linux/irqdomain.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/kexec.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/of_pci.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/pci-ecam.h>
#include <linux/pci-pwrctrl.h>
#include <linux/pci_hotplug.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <linux/apple-dart.h>
#include <linux/apple-ans.h>

#include "pci-host-common.h"

#define H9P_NUM_PORTS			4
#define H9P_MAX_PORTS			6
#define H9P_NUM_MSI			32
#define H9P_MSI_PER_PORT		(H9P_NUM_MSI / H9P_NUM_PORTS)
#define H9P_NUM_CLOCKS			2

#define H9P_CFG_PORT_STRIDE		0x8000
#define H9P_CFG_PORT_MISC		0x08e0
#define H9P_CFG_AER_CAP			0x0100
#define H9P_BRIDGE_HEADER_FIRST		PCI_REVISION_ID
#define H9P_BRIDGE_HEADER_LAST		PCI_INTERRUPT_LINE
#define H9P_BRIDGE_HEADER_DWORDS		\
	((H9P_BRIDGE_HEADER_LAST - H9P_BRIDGE_HEADER_FIRST) / sizeof(u32) + 1)
#define H9P_BRIDGE_WINDOW_DISABLED	0x0000fff0
#define H9P_PORT_LINK_EVENT		BIT(12)
#define H9P_J172_QUIRK_CFG_FIRST		PCI_BASE_ADDRESS_0
#define H9P_J172_QUIRK_CFG_LAST		PCI_ROM_ADDRESS
#define H9P_J172_QUIRK_CFG_DWORDS	\
	((H9P_J172_QUIRK_CFG_LAST - H9P_J172_QUIRK_CFG_FIRST) / \
	 sizeof(u32) + 1)
#define H9P_ROOT_PORT_DEVCTL		(PCI_EXP_DEVCTL_CERE | \
					 PCI_EXP_DEVCTL_NFERE | \
					 PCI_EXP_DEVCTL_FERE | \
					 PCI_EXP_DEVCTL_URRE | \
					 PCI_EXP_DEVCTL_RELAX_EN | \
					 PCI_EXP_DEVCTL_PAYLOAD_256B | \
					 PCI_EXP_DEVCTL_READRQ_512B)

#define H9P_RC_COMMON_CTL0		0x0004
#define H9P_RC_COMMON_CTL1		0x0014
#define H9P_RC_COMMON_CTL2		0x0024
#define H9P_RC_COMMON_CTL3		0x0034
#define H9P_RC_COMMON_CTL_ENABLE	BIT(0)
#define H9P_RC_COMMON_CTL_INIT	BIT(4)
#define H9P_RC_PORT_STRIDE		0x0080
#define H9P_RC_PORT_CTL0(port)	(0x0100 + (port) * H9P_RC_PORT_STRIDE)
#define H9P_RC_PORT_CTL1(port)	(0x0124 + (port) * H9P_RC_PORT_STRIDE)
#define H9P_RC_PORT_CTL2(port)	(0x0134 + (port) * H9P_RC_PORT_STRIDE)
#define H9P_RC_COMMON_STAT		0x0028
#define H9P_RC_COMMON_STAT_INIT_DONE	BIT(4)
#define H9P_RC_COMMON_STAT_READY	BIT(0)
#define H9P_RC_PORT_LINK_RATE(port)	(0x4020 + (port) * 0x0040)
#define T8011_RC_COMMON_STAT		0x0024
#define T8011_RC_NAND_SYSCLK		0x0110
#define T8011_RC_PORT_STAT(port)		(0x0104 + (port) * H9P_RC_PORT_STRIDE)
#define T8011_RC_PORT_PIPE_RESET(port)	(0x0128 + (port) * H9P_RC_PORT_STRIDE)

#define H9P_PHY_PORTMASK		0x000c

#define H9P_PHY_IP_EQ_COMMON0		0x0180
#define H9P_PHY_IP_EQ_COMMON1		0x0184
#define H9P_PHY_IP_EQ_TIME0		0x0090
#define H9P_PHY_IP_EQ_TIME1		0x0098
#define H9P_PHY_IP_PORT_STRIDE		0x0800
#define H9P_PHY_IP_PORT(port, reg)	((reg) + (port) * H9P_PHY_IP_PORT_STRIDE)
#define H9P_PHY_IP_PORT_EQ_CTL		0x10088
#define H9P_PHY_IP_PORT_IDLE		0x10784
#define H9P_PHY_IP_PORT_EQ_PRESET	0x10004
#define H9P_PHY_IP_PORT_RX_CTL0		0x20788
#define H9P_PHY_IP_PORT_RX_CTL1		0x207a0
#define H9P_PHY_IP_PORT_RX_CTL2		0x207a8
#define H9P_PHY_IP_PORT_RX_CTL3		0x20400
#define H9P_PHY_IP_PORT_TIMER0		0x2009c
#define H9P_PHY_IP_PORT_TIMER1		0x200dc
#define H9P_PHY_IP_PORT_TIMER2		0x200a0
#define H9P_PHY_IP_PORT_TIMER3		0x200e0
#define H9P_PHY_IP_PORT_TIMER4		0x200a4
#define H9P_PHY_IP_PORT_TIMER5		0x200e4
#define H9P_PHY_IP_PORT_CLEAR0		0x20330
#define H9P_PHY_IP_PORT_CLEAR1		0x20340
#define H9P_PHY_IP_PORT_CLEAR2		0x20350
#define S8003_PHY_IP_PORT_GEN2_CTL	0x10188

#define H9P_PORT_LTSSMCTL		0x0080
#define H9P_PORT_LTSSM_ENABLE		BIT(0)
#define H9P_PORT_IRQSTAT		0x0100
#define H9P_PORT_IRQMASK		0x0104
#define H9P_PORT_IRQMASK_ALL		GENMASK(31, 0)
#define H9P_PORT_IRQMASK_PRE_LINK	0xff002fff
#define H9P_PORT_IRQSTAT_PRE_LINK	0x00ffd000
#define H9P_PORT_IRQMASK_LINK_UP	0xff002f0f
/* MSI control: enable | log2(vectors per port) << 4 (AppleS800xPCIePort) */
#define H9P_PORT_MSICTL			0x0124
#define H9P_PORT_MSIVECBASE		0x0128
#define H9P_PORT_ENABLE		0x0140
#define H9P_PORT_ENABLE_APPLE		BIT(31)
#define H9P_PORT_LINKSTS		0x0208
#define H9P_PORT_LINKSTS_HW_STATE	GENMASK(31, 24)
#define H9P_PORT_LINKSTS_HW_READY	0xab
#define H9P_PORT_LINKSTS_LTSSM		GENMASK(13, 8)
#define H9P_PORT_LINKSTS_LINK_PRESENT	BIT(3)
#define H9P_PORT_LTSSM_L0		0x11
#define H9P_PORT_LTSSM_L1_IDLE		0x14
#define H9P_J172_QUIRK_FIRST_SETTLE_MIN_US	52000
#define H9P_J172_QUIRK_FIRST_SETTLE_MAX_US	55000
#define H9P_J172_QUIRK_ACK_SETTLE_MIN_US		550
#define H9P_J172_QUIRK_ACK_SETTLE_MAX_US		650
#define H9P_J172_QUIRK_PREFIX_SETTLE_MIN_US	6400
#define H9P_J172_QUIRK_PREFIX_SETTLE_MAX_US	7000

/* perst-to-refclk-delay-us of the Apple device trees (J71t, J71b) */
#define H9P_PERST_TO_REFCLK_US		60

#define H9P_LINK_SPEED_2_5GT		1
#define H9P_LINK_SPEED_5GT		2
#define H9P_LINK_SPEED_8GT		3

/*
 * T8015 (A11). It keeps T8010's CTL0 and CTL3, but its common status register
 * is 0x24 -- T8010's CTL2 -- and the per-port root complex blocks move to
 * 0x4000 * (port + 1) with the enable, status and reset bits at offsets of
 * their own. The target speed is a standard LNKCTL2 field, so this SoC has no
 * root complex link-rate register (iOS: AppleT8015PCIe in the iPhone X
 * iOS 16.7.16 kernelcache, d221-adt.txt lines 9361-9498).
 */
#define T8015_RC_COMMON_CTL0		0x0004
#define T8015_RC_COMMON_STAT		0x0024
#define T8015_RC_COMMON_STAT_READY	BIT(0)
#define T8015_RC_COMMON_STAT_INIT_DONE	BIT(4)
/* Cleared at the end of the common init; purpose not decoded */
#define T8015_RC_COMMON_CTL_30		0x0030
#define T8015_RC_COMMON_CTL3		0x0034
#define T8015_RC_PORT_STRIDE		0x4000
#define T8015_RC_PORT_BLOCK(port)	(T8015_RC_PORT_STRIDE * ((port) + 1))
#define T8015_RC_PORT_CTL0(port)	(T8015_RC_PORT_BLOCK(port) + 0x0000)
#define T8015_RC_PORT_STAT(port)	(T8015_RC_PORT_BLOCK(port) + 0x0004)
#define T8015_RC_PORT_CTL1(port)	(T8015_RC_PORT_BLOCK(port) + 0x0124)
#define T8015_RC_PORT_CTL2(port)	(T8015_RC_PORT_BLOCK(port) + 0x0128)
#define T8015_RC_PORT_CTL3(port)	(T8015_RC_PORT_BLOCK(port) + 0x0134)
#define T8015_RC_PORT_CTL0_ENABLE	BIT(0)
#define T8015_RC_PORT_CTL0_REFCLK	BIT(8)
#define T8015_RC_PORT_CTL0_AUXCLK_AUTO_DIS	BIT(20)
#define T8015_RC_PORT_CTL1_ENABLE	BIT(0)
#define T8015_RC_PORT_CTL1_REFCLK_NOGATE	BIT(8)
#define T8015_RC_PORT_CTL2_PIPE_RESET	BIT(4)
#define T8015_RC_PORT_CTL3_ENABLE	BIT(0)
#define T8015_RC_PORT_STAT_BUSY		BIT(0)
/* Written for every port: link-state counter control */
#define T8015_RC_PORT_LSCNT(port)	(0x40000 + (port) * 0x4000 + 0x0020)
#define T8015_RC_PORT_LSCNT_ENABLE	3

/* PHY-IP handshake after the common status reports ready */
#define T8015_PHY_IP_PIPE_CTL0		0x0074
#define T8015_PHY_IP_PIPE_CTL0_CLK	0x6
#define T8015_PHY_IP_PIPE_CTL1		0x0134
#define T8015_PHY_IP_PIPE_CTL1_CLK	0x10

/* Port window: the pipe clock is running (same LINKSTS as T8010) */
#define T8015_PORT_PIPE_CLK		BIT(2)

/* DWC config-space registers: the x1 lane width and the retrain request */
#define T8015_DWC_LINK_CTL		0x0710
#define T8015_DWC_LINK_CTL_X1		BIT(16)
#define T8015_DWC_GEN2_CTL		0x080c
#define T8015_DWC_GEN2_CTL_X1		BIT(8)
#define T8015_DWC_GEN2_CTL_RETRAIN	BIT(17)
#define T8015_DWC_PORT3_CTL		0x08bc
#define T8015_DWC_PORT3_CTL_SET		BIT(0)
#define T8015_DWC_PORT3_X1		0x0154
#define T8015_DWC_PORT3_X1_VALUE	0x44444444
/*
 * iOS waits t-refclk-to-perst between REFCLK and PERST#. 100 us is the D221
 * ADT's value on both apcie ports (S8003 uses the same); the iPhone 8 and
 * 8 Plus ADTs have not been checked.
 */
#define T8015_REFCLK_TO_PERST_US	100
#define T8015_READY_TIMEOUT_US		250000
#define T8015_LINK_RETRAIN_TIMEOUT_US	100000

/*
 * S8003 (A9, TSMC). The register map is T8010's, but iOS
 * (AppleS800xPCIe/AppleS8003PCIe in the iPad6,11 iOS 16.7.10 kernelcache,
 * omarchy-ipad5 docs/pcie/kernelcache-notes.md and a9-vs-a10.md) drives it
 * differently: another common status register, other per-port root complex
 * registers, link status at port+0x88 and the PHY lanes indexed per physical
 * lane rather than per port.
 */
#define S8003_RC_LANE_CFG		0x0004	/* INIT | lane configuration */
#define S8003_RC_LANE_CFG_X2_X1_X1_X1	1
#define S8003_RC_LANE_CFG_X2_X1_X2	3
#define S8003_RC_NVME_MODE0		0x0014
#define S8003_RC_NVME_MODE1		0x0024
#define S8003_RC_STAT			0x002c
#define S8003_RC_STAT_COMMON_READY	BIT(0)
#define S8003_RC_STAT_PORT_READY	BIT(4)
#define S8003_RC_COMMON_DONE		0x0038
#define S8003_RC_PORT_CTL(port)		(0x0100 + (port) * H9P_RC_PORT_STRIDE)
#define S8003_RC_PORT_CTL_ENABLE	BIT(0)
#define S8003_RC_PORT_CTL_RESET		BIT(8)
#define S8003_RC_PORT_PWR(port)		(0x0114 + (port) * H9P_RC_PORT_STRIDE)
#define S8003_RC_PORT_PWR_ON		BIT(0)
#define S8003_RC_PORT_PWR_REFCLK_NOGATE	BIT(8)
#define S8003_RC_PORT_REFCLK(port)	(0x0124 + (port) * H9P_RC_PORT_STRIDE)
#define S8003_RC_PORT_REFCLK_ON		BIT(0)
#define S8003_RC_PORT_READY(port)	(0x012c + (port) * H9P_RC_PORT_STRIDE)
#define S8003_RC_PORT_READY_DONE	BIT(0)
/* Written for every port regardless of speed: link-state counter control */
#define S8003_RC_PORT_LSCNT(port)	(0x4020 + (port) * 0x0040)
#define S8003_RC_PORT_LSCNT_ENABLE	3

/*
 * S8001 (A9X, TSMC). Shares AppleS800xPCIe and the TSMC PHY-IP block with
 * S8003, with six root ports and shifted root-complex offsets (iOS:
 * AppleS8001PCIe::_commonRegOffset, initCommon and _enableNVMeMode).
 */
#define S8001_RC_NVME_MODE0_VAL		0x101
#define S8001_RC_NVME_MODE1		0x0104
#define S8001_RC_STAT			0x0028
#define S8001_RC_COMMON_DONE		0x0034
#define S8001_RC_PRE_READY		0x0124
#define S8001_RC_PORT_PWR_BASE		0x0124
#define S8001_RC_PORT_REFCLK_BASE	0x0134
#define S8001_RC_PORT_READY_BASE	0x013c

#define S8003_PORT_LINKSTS		0x0088
#define S8003_PORT_LINKSTS_UP		BIT(0)
/* PME_Turn_Off request (0x31 sends it, AppleS800xPCIePort::disableGated) */
#define S8003_PORT_PMETO		0x008c
#define S8003_PORT_PMETO_SEND		0x31
#define S8003_PORT_LINKPMGRSTS		0x0210
#define S8003_PORT_LINKCDMSTS		0x0804
#define S8003_PORT_LINKCDMSTS_LTSSM	GENMASK(14, 9)
#define S8003_LTSSM_L0			0x11
#define S8003_LTSSM_L2_IDLE		0x15

/* ADT perst-to-refclk-delay-us and pci-bridge t-refclk-to-perst (j71t) */
#define S8003_PERST_TO_REFCLK_US	60
#define S8003_REFCLK_TO_PERST_US	100
#define S8003_PERST_HOLD_MS		100
#define S8003_POWER_OFF_SETTLE_US	10000
#define S8003_LINK_UP_TIMEOUT_US	500000
#define S8003_L0_TIMEOUT_US		100000
#define S8003_READY_TIMEOUT_US		250000
/* Link attempts per power-up of the port, as in the validated bring-up */
#define S8003_PORT_LINK_TRIES		2
/* Endpoint power cycles of a port with a pci-pwrctrl endpoint */
#define S8003_ENDPOINT_POWER_CYCLES	2
#define S8003_ENDPOINT_OFF_MS		100
#define S8003_ENDPOINT_SETTLE_MS	100
#define S8003_PORT_OFF_HOLD_MS		100
/* Waiting for the endpoints' power control drivers: 60 x 500 ms */
#define S8003_LATE_PORT_RETRY_MS	500
#define S8003_LATE_PORT_TRIES		60

/*
 * NVMMU invalidate FIFO status, in the port 0 block (iBoot sets the live ADT
 * nvme-mmu0 invalidate-fifo-workaround = 1 on j71t). iOS (AppleNVMeMMU,
 * 0xfffffff005eebc9c) waits up to 20 ms for it to drain before every
 * invalidate and never reads the invalidate register back.
 */
#define S8003_PORT_NVMMU_INV_FIFO	0x022c
#define S8003_PORT_NVMMU_INV_FIFO_EMPTY	BIT(0)
#define S8003_NVMMU_INV_FIFO_TIMEOUT_US	20000

#define H9P_NVMMU_TCB_CTRL		0x0004
#define H9P_NVMMU_TCB_CTRL_INIT		BIT(16)
#define T8010_NVMMU_TCB_CTRL_INIT_BUSY	BIT(4)
#define H9P_NVMMU_TCB_BASE_LO		0x0008
#define H9P_NVMMU_TCB_BASE_HI		0x000c
#define H9P_NVMMU_TCB_TABLE_LO		0x0010
#define H9P_NVMMU_TCB_TABLE_HI		0x0014
#define H9P_NVMMU_SART_CTRL		0x0020
#define H9P_NVMMU_SART_VA_BASE		0x0024
#define H9P_NVMMU_SART_VA_END		0x0028
#define H9P_NVMMU_SART_PA_BASE		0x002c

#define H9P_NVMMU_TCB_BYTES		0x80
#define H9P_NVMMU_TCB_DWORDS		(H9P_NVMMU_TCB_BYTES / sizeof(u32))
#define H9P_NVMMU_SGL_WORDS		APPLE_ANS_NVMMU_MAX_PAGES
#define H9P_NVMMU_FLATDMA_BASE		0x40000000ULL
#define H9P_NVMMU_FLATDMA_STRIDE	SZ_8M
#define H9P_NVMMU_SART_ALIGNMENT	SZ_1M
/*
 * TCB layout: dword 0 direction, 1 page count, 2 first page, 4-5 page list.
 * The direction is the controller's view: READ when it reads memory (an NVMe
 * write), WRITE when it writes memory (an NVMe read).
 */
#define H9P_NVMMU_TCB_FLAGS		0
#define H9P_NVMMU_TCB_NPAGES		1
#define H9P_NVMMU_TCB_PAGE0		2
#define H9P_NVMMU_TCB_SGL		4
#define H9P_NVMMU_TCB_READ		0x100
#define H9P_NVMMU_TCB_WRITE		0x200

#define H9P_DEFAULT_MSI_DOORBELL	0xbffff000ULL

/*
 * A8/A8X (T7000) root complex. The shared "rc" window holds one 0x80-byte
 * block per port starting at 0x100 and one link register per port at 0x820;
 * the "portN" windows are the same block as on T8010. Offsets, values and
 * delays are those of iOS 8.1's _enablePortHardware() and enableGated()
 * and of the J81 ADT's apcie tunables; bits without a decoded meaning
 * are named after their register.
 */
#define T7000_RC_PORT_REFCLK(port)	(0x0100 + (port) * H9P_RC_PORT_STRIDE)
#define T7000_RC_PORT_REFCLK_EN		BIT(0)
#define T7000_RC_PORT_REFCLK_AUXCLK_AUTO_DIS	BIT(20)
#define T7000_RC_PORT_RESET(port)	(0x0108 + (port) * H9P_RC_PORT_STRIDE)
#define T7000_RC_PORT_RESET_ASSERT	BIT(0)
#define T7000_RC_PORT_RESET_BIT8	BIT(8)
#define T7000_RC_PORT_CTL_10C(port)	(0x010c + (port) * H9P_RC_PORT_STRIDE)
#define T7000_RC_PORT_CTL_10C_BIT0	BIT(0)
#define T7000_RC_PORT_LINK_EN(port)	(0x0118 + (port) * H9P_RC_PORT_STRIDE)
#define T7000_RC_PORT_LINK_EN_BIT	BIT(0)
#define T7000_RC_PORT_LINK_CTL(port)	(0x0820 + (port) * 0x0040)
#define T7000_RC_PORT_LINK_CTL_INIT	3

/*
 * Gate for the dbi-overrides, in the root port's config space. Offset and bit
 * match DesignWare's MISC_CONTROL_1 DBI_RO_WR_EN.
 */
#define T7000_CFG_DBI_RO_WR		0x08bc
#define T7000_CFG_DBI_RO_WR_EN		BIT(0)

#define T7000_PORT_CTL_114		0x0114
#define T7000_PORT_IRQMASK_INIT		0xff70afff
#define T7000_PORT_IRQSTAT_INIT		0x008f5000

#define T7000_LINK_ACTIVE_POLL_US	5000
#define T7000_LINK_ACTIVE_TIMEOUT_US	1000000

struct apple_h9p_pcie;

struct apple_h9p_tunable {
	u32 offset;
	u32 mask;
	u32 value;
};

/* Serialized by T8010 boot firmware as apcie-common-tunables. */
static const struct apple_h9p_tunable h9p_rc_common_tunables[] = {
	{ 0x0008, 0x7f7f7f7f, 0x00000000 },
	{ 0x000c, 0x00073f3f, 0x00043f00 },
	{ 0x0010, 0x00000700, 0x00000000 },
	{ 0x0018, 0x00ffffff, 0x000c0960 },
	{ 0x001c, 0x00001fff, 0x0000092c },
	{ 0x002c, 0x000000ff, 0x00000009 },
	{ 0x003c, 0x80000000, 0x00000000 },
	{ 0x0100, 0x31100010, 0x01000000 },
	{ 0x0108, 0x00000707, 0x00000000 },
	{ 0x010c, 0x00073f3f, 0x00043f00 },
	{ 0x0110, 0x00000011, 0x00000001 },
	{ 0x0114, 0x00000007, 0x00000000 },
	{ 0x0118, 0x00073f3f, 0x00043f00 },
	{ 0x0120, 0x0333003f, 0x0111000f },
	{ 0x0130, 0x000000ff, 0x0000000f },
	{ 0x0138, 0x0000007f, 0x0000003e },
	{ 0x0180, 0x31100010, 0x01000000 },
	{ 0x0188, 0x00000707, 0x00000000 },
	{ 0x018c, 0x00073f3f, 0x00043f00 },
	{ 0x01a0, 0x0333003f, 0x0111000f },
	{ 0x01b0, 0x000000ff, 0x0000000f },
	{ 0x01b8, 0x0000007f, 0x0000003e },
	{ 0x0200, 0x31100010, 0x01000000 },
	{ 0x0208, 0x00000707, 0x00000000 },
	{ 0x020c, 0x00073f3f, 0x00043f00 },
	{ 0x0220, 0x0333003f, 0x0111000f },
	{ 0x0230, 0x000000ff, 0x0000000f },
	{ 0x0238, 0x0000007f, 0x0000003e },
	{ 0x0280, 0x31100010, 0x01000000 },
	{ 0x0288, 0x00000707, 0x00000000 },
	{ 0x028c, 0x00073f3f, 0x00043f00 },
	{ 0x02a0, 0x0333003f, 0x0111000f },
	{ 0x02b0, 0x000000ff, 0x0000000f },
	{ 0x02b8, 0x0000007f, 0x0000003e },
	{ 0x0100, 0x00000010, 0x00000010 },
	{ 0x0180, 0x00000010, 0x00000000 },
	{ 0x0200, 0x00000010, 0x00000000 },
	{ 0x0280, 0x00000010, 0x00000000 },
};

/* Serialized per root port as pcie-rc-tunables. */
static const struct apple_h9p_tunable h9p_config_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0164, 0x00f8ff00, 0x00000000 },
	{ 0x08e0, 0x00000005, 0x00000005 },
};

/* Serialized per root port as apcie-config-tunables. */
static const struct apple_h9p_tunable h9p_port_tunables[] = {
	{ 0x0090, 0x000000ff, 0x00000028 },
	{ 0x0130, 0x0000000d, 0x00000005 },
	{ 0x0134, 0x00000001, 0x00000001 },
	{ 0x0138, 0x00007f7f, 0x00000000 },
	{ 0x013c, 0x00000002, 0x00000002 },
	{ 0x0140, 0x0073ffff, 0x00704c4b },
};

/*
 * Serialized per root port as dbi-overrides, relative to the root port's
 * config space; written with the DBI read-only write enable set.
 */
static const struct apple_h9p_tunable t7000_dbi_overrides[] = {
	{ 0x0024, 0x00000001, 0x00000001 },
	{ 0x007c, 0x00000400, 0x00000000 },
	{ 0x0b44, 0x00000003, 0x00000002 },
};

/* Serialized per root port as apcie-config-tunables. */
static const struct apple_h9p_tunable t7000_port_tunables[] = {
	{ 0x0090, 0x000000ff, 0x00000028 },
	{ 0x0130, 0x00000003, 0x00000003 },
	{ 0x0134, 0x00000001, 0x00000001 },
};

/*
 * S8003 tunables, which iBoot puts in the live ADT; copied from the j71t
 * live ADT (iOS 16.7.10 iBoot), where both bridges carry the same values.
 * apcie-phy-tunables and apcie-common-tunables apply after the common init,
 * in that order.
 */
static const struct apple_h9p_tunable s8003_phy_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0154, 0x00f8ff00, 0x00000000 },
	{ 0x0000, 0x0000318c, 0x00002108 },
	{ 0x0004, 0x0000318c, 0x00002108 },
};

static const struct apple_h9p_tunable s8003_rc_common_tunables[] = {
	{ 0x0008, 0x7f7f7f7f, 0x00000000 },
	{ 0x000c, 0x00073f3f, 0x00043f00 },
	{ 0x0010, 0x00000700, 0x00000000 },
	{ 0x0018, 0x00ffffff, 0x000c0960 },
	{ 0x001c, 0x00001fff, 0x0000092c },
	{ 0x0028, 0xffffffff, 0x02001000 },
	{ 0x0030, 0x000000ff, 0x00000009 },
	{ 0x0100, 0x31100010, 0x01000010 },
	{ 0x0104, 0x00000011, 0x00000001 },
	{ 0x0108, 0x00000007, 0x00000000 },
	{ 0x010c, 0x00073f3f, 0x00043f00 },
	{ 0x0110, 0x0333003f, 0x0111000f },
	{ 0x0120, 0x000000ff, 0x00000040 },
	{ 0x0128, 0x0000007f, 0x0000003e },
	{ 0x0130, 0x00000707, 0x00000000 },
	{ 0x0134, 0x00073f3f, 0x00043f00 },
	{ 0x0180, 0x31100010, 0x01000000 },
	{ 0x0190, 0x0333003f, 0x0111000f },
	{ 0x01a0, 0x000000ff, 0x00000040 },
	{ 0x01a8, 0x0000007f, 0x0000003e },
	{ 0x01b0, 0x00000707, 0x00000000 },
	{ 0x01b4, 0x00073f3f, 0x00043f00 },
	{ 0x0200, 0x31100010, 0x01000000 },
	{ 0x0210, 0x0333003f, 0x0111000f },
	{ 0x0220, 0x000000ff, 0x00000040 },
	{ 0x0228, 0x0000007f, 0x0000003e },
	{ 0x0230, 0x00000707, 0x00000000 },
	{ 0x0234, 0x00073f3f, 0x00043f00 },
	{ 0x0280, 0x31100010, 0x01000000 },
	{ 0x0290, 0x0333003f, 0x0111000f },
	{ 0x02a0, 0x000000ff, 0x00000040 },
	{ 0x02a8, 0x0000007f, 0x0000003e },
	{ 0x02b0, 0x00000707, 0x00000000 },
	{ 0x02b4, 0x00073f3f, 0x00043f00 },
};

/* Per root port, pcie-rc-tunables (root port configuration space) */
static const struct apple_h9p_tunable s8003_config_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0154, 0x00f8ff00, 0x00000000 },
};

/* Per root port, apcie-config-tunables (port block) */
static const struct apple_h9p_tunable s8003_port_tunables[] = {
	{ 0x0090, 0x000000ff, 0x00000028 },
	{ 0x0130, 0x00000005, 0x00000005 },
	{ 0x0134, 0x00000001, 0x00000001 },
	{ 0x0138, 0x00007f7f, 0x00000000 },
	{ 0x013c, 0x00000003, 0x00000002 },
	{ 0x0140, 0x0073ffff, 0x00704c4b },
};

/*
 * S8000 tunables, from the n66 live ADT (iOS 15.8.8 iBoot). Its
 * apcie-common-tunables and apcie-config-tunables equal the S8003 ones
 * above. Its apcie-phy-tunables differ: without a phy-ip window, they
 * carry the PHY lane setup (per lane, stride 0x200), and its
 * pcie-rc-tunables set the 0x154 field the S8003 clears.
 */
static const struct apple_h9p_tunable s8000_phy_tunables[] = {
	{ 0x1a18, 0x0000000f, 0x0000000b },
	{ 0x1a58, 0x000000ff, 0x00000099 },
	{ 0x0108, 0xffffffff, 0x0000212a },
	{ 0x0118, 0x00001800, 0x00001800 },
	{ 0x011c, 0x00001800, 0x00001800 },
	{ 0x0308, 0xffffffff, 0x0000212a },
	{ 0x0318, 0x00001800, 0x00001800 },
	{ 0x031c, 0x00001800, 0x00001800 },
	{ 0x0518, 0x00001800, 0x00001800 },
	{ 0x051c, 0x00001800, 0x00001800 },
	{ 0x0718, 0x00001800, 0x00001800 },
	{ 0x071c, 0x00001800, 0x00001800 },
	{ 0x0918, 0x00001800, 0x00001800 },
	{ 0x091c, 0x00001800, 0x00001800 },
	{ 0x0a24, 0x000000fc, 0x000000a0 },
	{ 0x0a34, 0x0000f000, 0x00005000 },
	{ 0x0a40, 0x00007eff, 0x00000018 },
	{ 0x0a44, 0x000000c0, 0x00000040 },
	{ 0x0c24, 0x000000fc, 0x000000a0 },
	{ 0x0c34, 0x0000f000, 0x00005000 },
	{ 0x0c40, 0x00007eff, 0x00000018 },
	{ 0x0c44, 0x000000c0, 0x00000040 },
	{ 0x0e24, 0x000000fc, 0x000000a0 },
	{ 0x0e34, 0x0000f000, 0x00005000 },
	{ 0x0e40, 0x00007eff, 0x00000018 },
	{ 0x0e44, 0x000000c0, 0x00000040 },
	{ 0x1024, 0x000000fc, 0x000000a0 },
	{ 0x1034, 0x0000f000, 0x00005000 },
	{ 0x1040, 0x00007eff, 0x00000018 },
	{ 0x1044, 0x000000c0, 0x00000040 },
	{ 0x1224, 0x000000fc, 0x000000a0 },
	{ 0x1234, 0x0000f000, 0x00005000 },
	{ 0x1240, 0x00007eff, 0x00000018 },
	{ 0x1244, 0x000000c0, 0x00000040 },
	{ 0x0b4c, 0xffffffff, 0x00000520 },
	{ 0x0b50, 0x000001ef, 0x000000e7 },
	{ 0x0d4c, 0xffffffff, 0x00000520 },
	{ 0x0d50, 0x000001ef, 0x000000e7 },
	{ 0x0f50, 0x000001ef, 0x000000e7 },
	{ 0x1150, 0x000001ef, 0x000000e7 },
	{ 0x1350, 0x000001ef, 0x000000e7 },
};

static const struct apple_h9p_tunable s8000_config_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0154, 0x00f8ff00, 0x00001900 },
};

/*
 * S8001 tunables, from the j128 live ADT (iPadOS 16.7.16 iBoot), where
 * pci-bridge0 and pci-bridge2 carry the same per-port tables.
 */
static const struct apple_h9p_tunable s8001_phy_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0164, 0x00f8ff00, 0x00000000 },
	{ 0x08e0, 0x00000001, 0x00000001 },
	{ 0x0000, 0x0000318c, 0x00002108 },
	{ 0x0004, 0x0000318c, 0x00002108 },
};

static const struct apple_h9p_tunable s8001_rc_common_tunables[] = {
	{ 0x0008, 0x7f7f7f7f, 0x00000000 },
	{ 0x000c, 0x00073f3f, 0x00043f00 },
	{ 0x0010, 0x00000700, 0x00000000 },
	{ 0x0018, 0x00ffffff, 0x000c0960 },
	{ 0x001c, 0x00001fff, 0x0000092c },
	{ 0x0024, 0xffffffff, 0x00000000 },
	{ 0x002c, 0x000000ff, 0x00000009 },
	{ 0x0100, 0x30100010, 0x00000010 },
	{ 0x0108, 0x00000010, 0x00000000 },
	{ 0x010c, 0x00000007, 0x00000000 },
	{ 0x0110, 0x00073f3f, 0x00043f00 },
	{ 0x0120, 0x0003003f, 0x0001000f },
	{ 0x0130, 0x000000ff, 0x0000000f },
	{ 0x0138, 0x0000007f, 0x0000003e },
	{ 0x0140, 0x00000707, 0x00000000 },
	{ 0x0144, 0x00073f3f, 0x00043f00 },
	{ 0x0180, 0x30100010, 0x00000000 },
	{ 0x01a0, 0x0003003f, 0x0001000f },
	{ 0x01b0, 0x000000ff, 0x0000000f },
	{ 0x01b8, 0x0000007f, 0x0000003e },
	{ 0x01c0, 0x00000707, 0x00000000 },
	{ 0x01c4, 0x00073f3f, 0x00043f00 },
	{ 0x0200, 0x30100010, 0x00000000 },
	{ 0x0208, 0x00000010, 0x00000000 },
	{ 0x020c, 0x00000007, 0x00000000 },
	{ 0x0210, 0x00073f3f, 0x00043f00 },
	{ 0x0220, 0x0003003f, 0x0001000f },
	{ 0x0230, 0x000000ff, 0x0000000f },
	{ 0x0238, 0x0000007f, 0x0000003e },
	{ 0x0240, 0x00000707, 0x00000000 },
	{ 0x0244, 0x00073f3f, 0x00043f00 },
	{ 0x0280, 0x30100010, 0x00000000 },
	{ 0x02a0, 0x0003003f, 0x0001000f },
	{ 0x02b0, 0x000000ff, 0x0000000f },
	{ 0x02b8, 0x0000007f, 0x0000003e },
	{ 0x02c0, 0x00000707, 0x00000000 },
	{ 0x02c4, 0x00073f3f, 0x00043f00 },
	{ 0x0300, 0x30100010, 0x00000000 },
	{ 0x0320, 0x0003003f, 0x0001000f },
	{ 0x0330, 0x000000ff, 0x0000000f },
	{ 0x0338, 0x0000007f, 0x0000003e },
	{ 0x0340, 0x00000707, 0x00000000 },
	{ 0x0344, 0x00073f3f, 0x00043f00 },
	{ 0x0380, 0x30100010, 0x00000000 },
	{ 0x03a0, 0x0003003f, 0x0001000f },
	{ 0x03b0, 0x000000ff, 0x0000000f },
	{ 0x03b8, 0x0000007f, 0x0000003e },
	{ 0x03c0, 0x00000707, 0x00000000 },
	{ 0x03c4, 0x00073f3f, 0x00043f00 },
};

static const struct apple_h9p_tunable s8001_config_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0164, 0x00f8ff00, 0x00000000 },
	{ 0x08e0, 0x00000001, 0x00000001 },
};

static const struct apple_h9p_tunable s8001_port_tunables[] = {
	{ 0x0090, 0x000000ff, 0x00000028 },
	{ 0x0130, 0x00000005, 0x00000005 },
	{ 0x0134, 0x00000001, 0x00000001 },
	{ 0x0138, 0x00007f7f, 0x00000000 },
	{ 0x013c, 0x00000003, 0x00000002 },
	{ 0x0140, 0x0073ffff, 0x00704c4b },
	{ 0x0144, 0x0fff0fff, 0x00440089 },
};

/*
 * T8015 tunables, from the d221 runtime ADT. apcie-phy-tunables go to the
 * "phy" window, apcie-common-tunables to the root complex window,
 * pcie-rc-tunables to the root port's configuration space and
 * apcie-config-tunables to the port block.
 */
static const struct apple_h9p_tunable t8015_phy_tunables[] = {
	{ 0x0000, 0x00003000, 0x00002000 },
	{ 0x0814, 0x00000001, 0x00000001 },
	{ 0x08dc, 0x00000001, 0x00000001 },
	{ 0x08ec, 0x00000001, 0x00000001 },
	{ 0x08fc, 0x0000000f, 0x0000000f },
	{ 0x090c, 0x00000007, 0x00000000 },
	{ 0x091c, 0x0000001f, 0x00000006 },
	{ 0x092c, 0x000000ff, 0x00000000 },
	{ 0x0934, 0x00000007, 0x00000003 },
	{ 0x0814, 0x00000001, 0x00000001 },
	{ 0x08dc, 0x00000001, 0x00000000 },
	{ 0x08ec, 0x00000001, 0x00000000 },
	{ 0x08fc, 0x0000000f, 0x00000000 },
	{ 0x090c, 0x00000007, 0x00000000 },
	{ 0x091c, 0x0000001f, 0x00000000 },
	{ 0x092c, 0x000000ff, 0x00000000 },
	{ 0x0934, 0x00000007, 0x00000003 },
	{ 0x0000, 0x00003000, 0x00001000 },
};

static const struct apple_h9p_tunable t8015_rc_common_tunables[] = {
	{ 0x0008, 0x7f7f7f7f, 0x00000000 },
	{ 0x000c, 0x00073f3f, 0x00043f00 },
	{ 0x0010, 0x00000700, 0x00000000 },
	{ 0x0018, 0x00ffffff, 0x000c0800 },
	{ 0x001c, 0x00001fff, 0x0000092c },
	{ 0x0028, 0x000000ff, 0x00000009 },
	{ 0x4000, 0x31100010, 0x21000000 },
	{ 0x4008, 0x00000707, 0x00000000 },
	{ 0x400c, 0x00073f3f, 0x00043f00 },
	{ 0x4014, 0x00000111, 0x00000010 },
	{ 0x4120, 0x0333003f, 0x0111000f },
	{ 0x4130, 0x000000ff, 0x0000000f },
	{ 0x4138, 0x000001ff, 0x000000f2 },
	{ 0x8000, 0x31100010, 0x21000000 },
	{ 0x8008, 0x00000707, 0x00000000 },
	{ 0x800c, 0x00073f3f, 0x00043f00 },
	{ 0x8120, 0x0333003f, 0x0111000f },
	{ 0x8130, 0x000000ff, 0x0000000f },
	{ 0x8138, 0x000001ff, 0x000000f2 },
	{ 0xc000, 0x31100010, 0x21000000 },
	{ 0xc008, 0x00000707, 0x00000000 },
	{ 0xc00c, 0x00073f3f, 0x00043f00 },
	{ 0xc120, 0x0333003f, 0x0111000f },
	{ 0xc130, 0x000000ff, 0x0000000f },
	{ 0xc138, 0x000001ff, 0x000000f2 },
	{ 0x10000, 0x31100010, 0x21000000 },
	{ 0x10008, 0x00000707, 0x00000000 },
	{ 0x1000c, 0x00073f3f, 0x00043f00 },
	{ 0x10120, 0x0333003f, 0x0111000f },
	{ 0x10130, 0x000000ff, 0x0000000f },
	{ 0x10138, 0x000001ff, 0x000000f2 },
};

static const struct apple_h9p_tunable t8015_config_tunables[] = {
	{ 0x0098, 0x0000000f, 0x00000000 },
	{ 0x0164, 0x00f8ff1f, 0x0000001f },
	{ 0x0890, 0x00000201, 0x00000200 },
	{ 0x08e0, 0x00000005, 0x00000005 },
	{ 0x0890, 0x00000201, 0x00000200 },
};

static const struct apple_h9p_tunable t8015_port_tunables[] = {
	{ 0x0090, 0xffffffff, 0x0003a980 },
	{ 0x0130, 0x0000000f, 0x00000007 },
	{ 0x0134, 0x00000001, 0x00000001 },
	{ 0x0138, 0x00007f7f, 0x00000000 },
	{ 0x013c, 0x00000003, 0x00000002 },
	{ 0x0140, 0x8073ffff, 0x00703d09 },
};

/*
 * AppleT8011PCIe's PHY and root complex tunables (ADT apcie, iPadOS 17.7.11
 * 21H461; the iPad Pro 10.5 and 12.9 (2017) trees carry the same values).
 * The per-port windows of the common table are applied only to enabled
 * ports; the order is the firmware's.
 */
static const struct apple_h9p_tunable t8011_phy_tunables[] = {
	{ 0x0814, 0x00000001, 0x00000001 },
	{ 0x0914, 0x0000001f, 0x00000006 },
	{ 0x0918, 0x0000001f, 0x00000006 },
	{ 0x091c, 0x0000001f, 0x00000006 },
	{ 0x0934, 0x00000007, 0x00000007 },
	{ 0x0958, 0x0000001f, 0x00000018 },
	{ 0x095c, 0x0000000f, 0x00000000 },
	{ 0x0960, 0x0000000f, 0x00000000 },
	{ 0x0964, 0x00000001, 0x00000001 },
	{ 0x09ac, 0x0000001f, 0x00000006 },
	{ 0x09b0, 0x0000001f, 0x00000006 },
	{ 0x09b4, 0x0000001f, 0x00000006 },
	{ 0x0a3c, 0x0000001f, 0x00000006 },
	{ 0x0a40, 0x0000001f, 0x00000006 },
	{ 0x0a44, 0x0000001f, 0x00000006 },
	{ 0x0acc, 0x0000001f, 0x00000006 },
	{ 0x0ad0, 0x0000001f, 0x00000006 },
	{ 0x0ad4, 0x0000001f, 0x00000006 },
	{ 0x0b5c, 0x0000001f, 0x00000006 },
	{ 0x0b60, 0x0000001f, 0x00000006 },
	{ 0x0b64, 0x0000001f, 0x00000006 },
	{ 0x0bec, 0x0000001f, 0x00000006 },
	{ 0x0bf0, 0x0000001f, 0x00000006 },
	{ 0x0bf4, 0x0000001f, 0x00000006 },
};

static const struct apple_h9p_tunable t8011_rc_common_tunables[] = {
	{ 0x0008, 0x7f7f7f7f, 0x00000000 },
	{ 0x000c, 0x00073f3f, 0x00043f00 },
	{ 0x0010, 0x00000700, 0x00000000 },
	{ 0x0018, 0x00ffffff, 0x000c0960 },
	{ 0x001c, 0x00001fff, 0x0000092c },
	{ 0x0028, 0x000000ff, 0x00000009 },
	{ 0x0100, 0x31100010, 0x21000000 },
	{ 0x0108, 0x00000707, 0x00000000 },
	{ 0x010c, 0x00073f3f, 0x00043f00 },
	{ 0x0114, 0x00000011, 0x00000001 },
	{ 0x0118, 0x00000007, 0x00000000 },
	{ 0x011c, 0x00073f3f, 0x00043f00 },
	{ 0x0120, 0x0333003f, 0x0111000f },
	{ 0x0130, 0x000000ff, 0x0000000f },
	{ 0x0138, 0x000001ff, 0x000000f2 },
	{ 0x0180, 0x31100010, 0x21000000 },
	{ 0x0188, 0x00000707, 0x00000000 },
	{ 0x018c, 0x00073f3f, 0x00043f00 },
	{ 0x01a0, 0x0333003f, 0x0111000f },
	{ 0x01b0, 0x000000ff, 0x0000000f },
	{ 0x01b8, 0x000001ff, 0x000000f2 },
	{ 0x0200, 0x31100010, 0x21000000 },
	{ 0x0208, 0x00000707, 0x00000000 },
	{ 0x020c, 0x00073f3f, 0x00043f00 },
	{ 0x0214, 0x00000011, 0x00000001 },
	{ 0x0218, 0x00000007, 0x00000000 },
	{ 0x021c, 0x00073f3f, 0x00043f00 },
	{ 0x0220, 0x0333003f, 0x0111000f },
	{ 0x0230, 0x000000ff, 0x0000000f },
	{ 0x0238, 0x000001ff, 0x000000f2 },
	{ 0x0280, 0x31100010, 0x21000000 },
	{ 0x0288, 0x00000707, 0x00000000 },
	{ 0x028c, 0x00073f3f, 0x00043f00 },
	{ 0x02a0, 0x0333003f, 0x0111000f },
	{ 0x02b0, 0x000000ff, 0x0000000f },
	{ 0x02b8, 0x000001ff, 0x000000f2 },
	{ 0x0300, 0x31100010, 0x21000000 },
	{ 0x0308, 0x00000707, 0x00000000 },
	{ 0x030c, 0x00073f3f, 0x00043f00 },
	{ 0x0320, 0x0333003f, 0x0111000f },
	{ 0x0330, 0x000000ff, 0x0000000f },
	{ 0x0338, 0x000001ff, 0x000000f2 },
	{ 0x0380, 0x31100010, 0x21000000 },
	{ 0x0388, 0x00000707, 0x00000000 },
	{ 0x038c, 0x00073f3f, 0x00043f00 },
	{ 0x03a0, 0x0333003f, 0x0111000f },
	{ 0x03b0, 0x000000ff, 0x0000000f },
	{ 0x03b8, 0x000001ff, 0x000000f2 },
	{ 0x0100, 0x00000010, 0x00000010 },
	{ 0x0180, 0x00000010, 0x00000000 },
	{ 0x0200, 0x00000010, 0x00000010 },
	{ 0x0280, 0x00000010, 0x00000000 },
	{ 0x0300, 0x00000010, 0x00000000 },
	{ 0x0380, 0x00000010, 0x00000000 },
};

/*
 * AppleT8011PCIe's per-port tunables (ADT apcie pci-bridge*), the same for
 * every root port; the storage port then clears bit 1 of 0x130.
 */
static const struct apple_h9p_tunable t8011_config_tunables[] = {
	{ 0x0164, 0x00f8ff00, 0x00000000 },
	{ 0x08a8, 0x00ffff0f, 0x00001001 },
	{ 0x08e0, 0x00000005, 0x00000005 },
};

static const struct apple_h9p_tunable t8011_port_tunables[] = {
	{ 0x0090, 0x00ffffff, 0x0003a980 },
	{ 0x0130, 0x0000000f, 0x00000007 },
	{ 0x0134, 0x00000001, 0x00000001 },
	{ 0x0138, 0x00007f7f, 0x00000000 },
	{ 0x013c, 0x00000003, 0x00000002 },
	{ 0x0140, 0x0073ffff, 0x00703d09 },
};

static const struct apple_h9p_tunable t8011_storage_port_tunables[] = {
	{ 0x0130, 0x00000002, 0x00000000 },
};

struct apple_h9p_tunables {
	const struct apple_h9p_tunable *regs;
	unsigned int count;
};

#define H9P_TUNABLES(table)	{ .regs = (table), .count = ARRAY_SIZE(table) }

struct apple_h9p_nvmmu {
	struct apple_h9p_pcie *pcie;
	void __iomem *base;
	/* Programmed: the ANS glue may map through it */
	bool ready;
	/* The ANS glue stopped the controller and retired its translations */
	bool ans_stopped;
	/* Serializes the invalidate FIFO wait and the invalidate write */
	spinlock_t inv_lock;
	/* With the invalidate FIFO: tags mapped since their last invalidate */
	DECLARE_BITMAP(mapped, APPLE_ANS_NVMMU_MAX_REQS);
	u64 pa_base;
	u32 va_base;
	u32 size;
	void *tcb;
	void *tcb_table;
	void *tcb_sgl;
	size_t tcb_size;
	size_t tcb_table_size;
	size_t tcb_sgl_size;
	dma_addr_t tcb_dma;
	dma_addr_t tcb_table_dma;
	dma_addr_t tcb_sgl_dma;
};

struct apple_h9p_port_irq {
	struct apple_h9p_pcie *pcie;
	unsigned int index;
	int irq;
	bool enabled;
};

struct apple_h9p_j172_bridge_quirk_state;

enum apple_h9p_port_result {
	APPLE_H9P_PORT_READY,
	APPLE_H9P_PORT_LINK_FAILED,
	APPLE_H9P_PORT_DISABLED,
};

/*
 * SoC (and, for J172, board) differences.
 *
 * @parse: SoC-specific device tree parsing, after the root ports (optional)
 * @setup_common: root complex bring-up, once, before any port (optional)
 * @setup_port: power up one root port and train its link
 * @setup_ports: bring up all root ports, replacing the generic loop around
 *               @setup_port (optional)
 * @port_down: take one root port down for system sleep: its link, PERST#, its
 *             reference clock and its power. Without it the controller is
 *             left as it is over a sleep.
 * @resume_port: bring one root port up again after @port_down (required with
 *               @port_down). It runs with device interrupts off, so it can't
 *               use the endpoint's power control.
 * @recover_port: bring up an endpoint port that @resume_port could not, with
 *                a power cycle of its endpoint (optional)
 * @default_link_speed: target link speed of a root port without
 *	max-link-speed (used by T7000)
 * @has_clocks: the controller takes "aux" and "ref" clocks
 * @has_phy: the controller has a "phy" register window
 * @has_phy_ip: the controller also has a "phy-ip" register window, through
 *              which the driver sets up the PHY lanes (all but the S8000,
 *              whose lane setup comes with its "phy" tunables)
 * @has_nvmmu: the storage port has an NVMMU ("nvmmu" window and interrupt)
 * @port3_link_events: port 3's event interrupt is armed by @setup_port, and
 *	its link event re-enables the root complex
 * @no_port_irqs: leave the per-port interrupts alone (iOS's T7000 and S8003
 *	code doesn't use them)
 * @nvme_mode_ports: ports carrying the ANS NVMe endpoint, for which the root
 *                   complex is switched into NVMe mode before they power up
 * @link_settle_ms: delay between link training and the first configuration
 *                  request below the root ports (required with @setup_ports)
 * @phy_tunables: "phy" block tunables (S8000/S8003 and T8015, T8010 has none)
 * @common_tunables: root complex tunables (S8000/S8003; see T8010's code)
 * @config_tunables: root port configuration space tunables (S8000/S8003)
 * @port_tunables: port block tunables (S8000/S8003)
 * @nvmmu_init_busy: NVMMU TCB control bit that is set while its init runs
 * @nvmmu_inv_fifo: wait for the NVMMU invalidate FIFO before invalidating
 *                  and before (re)initializing the NVMMU, in iOS's S8003 order
 * @nvmmu_optional: an NVMMU that can't be set up only disables storage
 * @j172_bridge_quirk: replay J172 firmware's bridge transactions on port 3
 * @l1ss_enable: use the L1 PM substates and clock PM on the endpoint ports
 * @ltr_max_latency: LTR Max Snoop and No-Snoop Latency of the endpoints, in the
 *                   format of the register (optional)
 * @ltr_l1_2_threshold: LTR_L1.2_THRESHOLD of the links, as in L1 PM Substates
 *                      Control 1 (optional)
 */
struct apple_s800x_regs {
	u32 stat;
	u32 common_done;
	u32 pre_ready_set;
	u32 nvme_mode0_val;
	u32 nvme_mode1_reg;
	u32 port_pwr_base;
	u32 port_refclk_base;
	u32 port_ready_base;
	u8 lane_start[H9P_MAX_PORTS];
};

struct apple_h9p_hw {
	u8 num_ports;
	const struct apple_s800x_regs *s800x;
	int (*parse)(struct apple_h9p_pcie *pcie);
	int (*setup_common)(struct apple_h9p_pcie *pcie);
	int (*setup_port)(struct apple_h9p_pcie *pcie, unsigned int port,
			  enum apple_h9p_port_result *result);
	int (*setup_ports)(struct apple_h9p_pcie *pcie);
	void (*port_down)(struct apple_h9p_pcie *pcie, unsigned int port);
	int (*resume_port)(struct apple_h9p_pcie *pcie, unsigned int port);
	int (*recover_port)(struct apple_h9p_pcie *pcie, unsigned int port);
	u8 default_link_speed;
	bool has_clocks;
	bool has_phy;
	bool has_phy_ip;
	bool has_nvmmu;
	bool port3_link_events;
	bool no_port_irqs;
	u32 nvme_mode_ports;
	unsigned int link_settle_ms;
	struct apple_h9p_tunables phy_tunables;
	struct apple_h9p_tunables common_tunables;
	struct apple_h9p_tunables config_tunables;
	struct apple_h9p_tunables port_tunables;
	u32 nvmmu_init_busy;
	bool nvmmu_inv_fifo;
	bool nvmmu_optional;
	bool j172_bridge_quirk;
	bool l1ss_enable;
	u16 ltr_max_latency;
	u32 ltr_l1_2_threshold;
};

struct apple_h9p_pcie {
	u8 num_ports;
	u8 msi_first[H9P_MAX_PORTS];
	u8 msi_count[H9P_MAX_PORTS];
	struct device *dev;
	struct platform_device *pdev;
	struct pci_host_bridge *bridge;
	struct pci_config_window *cfgwin;
	const struct apple_h9p_hw *hw;
	struct apple_h9p_j172_bridge_quirk_state *j172_quirk_state;

	void __iomem *base_config;
	void __iomem *base_rc;
	void __iomem *base_phy;
	void __iomem *base_phy_ip;
	void __iomem *base_port[H9P_MAX_PORTS];

	struct clk_bulk_data clks[H9P_NUM_CLOCKS];
	unsigned int clks_enabled;
	struct device_node *port_nodes[H9P_MAX_PORTS];
	struct device_node *manual_dart[H9P_MAX_PORTS];
	u32 manual_dart_sid[H9P_MAX_PORTS];
	struct gpio_desc *perst[H9P_MAX_PORTS];
	struct gpio_desc *clkreq[H9P_MAX_PORTS];
	struct apple_h9p_port_irq port_irq[H9P_MAX_PORTS];
	u8 phy_lane[H9P_MAX_PORTS];
	u8 max_link_speed[H9P_MAX_PORTS];
	u16 pcie_cap[H9P_MAX_PORTS];
	struct pinctrl *pinctrl;
	u32 enabled_ports;
	u32 preinit_phy_ports;
	u32 link_retry_ports;
	u32 hardware_trained_phy_ports;
	u32 deferred_power_ports;
	u32 inherited_perst_ports;
	u32 inherited_perst_pending;
	u32 lane_cfg;
	bool pwrctrl_powered;
	/* S8003: ports whose pci-pwrctrl endpoints are powered */
	u32 pwrctrl_ports;
	/* T8011: which teardown actions are registered (BIT(0) storage, BIT(1) endpoints) */
	u8 t8011_teardown;
	/* S8003: ports waiting for their endpoint's power control */
	u32 late_ports;
	unsigned int late_tries;
	struct delayed_work late_work;
	/* System sleep: the ports are down; the ports that were up before */
	bool asleep;
	u32 sleep_ports;
	/* Ports kept up during system sleep because a child is on the awake path */
	u32 awake_ports;
	/* Endpoint ports that need their endpoint power cycled after resume */
	u32 lost_ports;
	struct work_struct recover_work;
	/* Endpoint ports userspace can power off and on (PCI hotplug slots) */
	struct apple_h9p_slot *slots[H9P_MAX_PORTS];
	/* Endpoint ports left off at probe until userspace switches them on */
	u32 on_demand_ports;
	/* Serialises the slots' power changes and the recovery of lost ports */
	struct mutex slot_lock;

	struct apple_h9p_nvmmu nvmmu;

	struct device **pd_dev;
	struct device_link **pd_link;
	int pd_count;

	DECLARE_BITMAP(used_msi[H9P_MAX_PORTS], H9P_MSI_PER_PORT);
	u64 msi_doorbell;
	/* Protects the per-port MSI allocation bitmaps. */
	spinlock_t used_msi_lock;
	struct irq_domain *irq_dom;
	struct irq_fwspec msi_fwspec;
	u32 nvecs;
};

struct apple_h9p_j172_bridge_quirk_state {
	u32 root[3][H9P_J172_QUIRK_CFG_DWORDS];
	u32 root_aer_uncor_mask[3];
	u32 root_aer_cor_mask[3];
	u32 root_devctlsts[3];
	u32 nvme[H9P_J172_QUIRK_CFG_DWORDS];
	u32 rc_port_ctl1;
	bool nvme_valid;
};

static inline void h9p_rmw(void __iomem *addr, u32 clear, u32 set)
{
	writel((readl(addr) & ~clear) | set, addr);
}

static inline void h9p_rmww(void __iomem *addr, u16 clear, u16 set)
{
	writew((readw(addr) & ~clear) | set, addr);
}

static inline void h9p_writel_flush(u32 value, void __iomem *addr)
{
	writel(value, addr);
	readl(addr);
}

static void apple_h9p_apply_tunables(void __iomem *base,
				     const struct apple_h9p_tunable *tunables,
				     unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		void __iomem *addr = base + tunables[i].offset;
		u32 value = readl(addr);

		if ((value & tunables[i].mask) == tunables[i].value)
			continue;

		writel((value & ~tunables[i].mask) | tunables[i].value, addr);
	}
}

static void apple_h9p_apply_tunable_set(void __iomem *base,
					const struct apple_h9p_tunables *set)
{
	apple_h9p_apply_tunables(base, set->regs, set->count);
}

static void apple_h9p_save_bridge_header(void __iomem *config, u32 *header)
{
	unsigned int i;

	for (i = 0; i < H9P_BRIDGE_HEADER_DWORDS; i++)
		header[i] = readl(config + H9P_BRIDGE_HEADER_FIRST + i * sizeof(u32));
}

static void apple_h9p_restore_bridge_header(void __iomem *config,
					    const u32 *header)
{
	unsigned int i;

	for (i = 0; i < H9P_BRIDGE_HEADER_DWORDS; i++)
		writel(header[i], config + H9P_BRIDGE_HEADER_FIRST +
			       i * sizeof(u32));
}

static u32 apple_h9p_bridge_bus_numbers(unsigned int bus)
{
	return bus << 8 | bus << 16;
}

/*
 * Temporary J172-only compatibility quirk. This is an observed firmware
 * transaction sequence, not an understood H9P controller state, and must not
 * be included in an upstream series until the hardware operation is known.
 */
static const unsigned int h9p_j172_quirk_ports[] = { 0, 2, 3 };

static void apple_h9p_j172_quirk_read_capabilities(void __iomem *config)
{
	static const u16 legacy_caps[] = { 0x40, 0x50, 0x70 };
	unsigned int i;

	readl(config + PCI_COMMAND);
	readl(config + PCI_CAPABILITY_LIST);
	for (i = 0; i < ARRAY_SIZE(legacy_caps); i++)
		readl(config + legacy_caps[i]);
}

static void
apple_h9p_j172_quirk_postwrite_readback(struct apple_h9p_pcie *pcie, u64 cap)
{
	static const u16 extended_caps[] = {
		H9P_CFG_AER_CAP, 0x148, 0x160,
	};
	void __iomem *config;
	unsigned int i;
	unsigned int j;

	/*
	 * These reads reproduce the ordering barriers in the firmware bridge
	 * walk. They are MMIO transactions with hardware side effects, not
	 * values consumed by software, so they must not be folded together.
	 */
	config = pcie->base_config + 3 * H9P_CFG_PORT_STRIDE;
	apple_h9p_j172_quirk_read_capabilities(config);
	readl(config + PCI_COMMAND);
	apple_h9p_j172_quirk_read_capabilities(config);
	for (i = 0; i < ARRAY_SIZE(extended_caps); i++)
		readl(config + extended_caps[i]);
	readl(config + PCI_COMMAND);
	apple_h9p_j172_quirk_read_capabilities(config);
	for (i = 0; i < ARRAY_SIZE(extended_caps); i++)
		readl(config + extended_caps[i]);

	for (i = 0; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		for (j = PCI_VENDOR_ID; j <= PCI_INTERRUPT_LINE;
		     j += sizeof(u32))
			readl(config + j);
		readl(config + cap + PCI_EXP_LNKCAP);
	}
}

static void
apple_h9p_j172_quirk_save_state(struct apple_h9p_pcie *pcie, u64 cap,
				struct apple_h9p_j172_bridge_quirk_state *state)
{
	void __iomem *config;
	unsigned int i;
	unsigned int j;

	state->rc_port_ctl1 = readl(pcie->base_rc + H9P_RC_PORT_CTL1(0));
	for (i = 0; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		for (j = 0; j < H9P_J172_QUIRK_CFG_DWORDS; j++)
			state->root[i][j] =
				readl(config + H9P_J172_QUIRK_CFG_FIRST +
				      j * sizeof(u32));
		state->root_aer_uncor_mask[i] =
			readl(config + H9P_CFG_AER_CAP + PCI_ERR_UNCOR_MASK);
		state->root_aer_cor_mask[i] =
			readl(config + H9P_CFG_AER_CAP + PCI_ERR_COR_MASK);
		state->root_devctlsts[i] =
			readl(config + cap + PCI_EXP_DEVCTL);
	}
}

static void
apple_h9p_j172_quirk_replay(struct apple_h9p_pcie *pcie, u64 cap,
			    struct apple_h9p_j172_bridge_quirk_state *state)
{
	void __iomem *nvme = pcie->base_config + (3 << 20);
	void __iomem *config;
	u32 devctlsts = 0;
	unsigned int i;

	/*
	 * Replay the bounded firmware pre-enumeration transaction sequence.
	 * The caller saved every BAR/window dword, the AER masks, Device
	 * Control and the RC port control register that this sequence changes;
	 * apple_h9p_j172_quirk_restore_state() restores them before Linux
	 * enumerates the bus. W1C AER status writes intentionally acknowledge
	 * pending hardware state and therefore are not restorable.
	 */
	for (i = 0; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		writel(~0, config + PCI_BASE_ADDRESS_0);
		readl(config + PCI_BASE_ADDRESS_0);
		writel(0, config + PCI_BASE_ADDRESS_0);
		writel(~0, config + PCI_BASE_ADDRESS_1);
		readl(config + PCI_BASE_ADDRESS_1);
		writel(0, config + PCI_BASE_ADDRESS_1);
	}

	writel(apple_h9p_bridge_bus_numbers(3),
	       pcie->base_config + PCI_PRIMARY_BUS);
	writel(apple_h9p_bridge_bus_numbers(2),
	       pcie->base_config + 2 * H9P_CFG_PORT_STRIDE + PCI_PRIMARY_BUS);
	writel(apple_h9p_bridge_bus_numbers(1),
	       pcie->base_config + 3 * H9P_CFG_PORT_STRIDE + PCI_PRIMARY_BUS);
	readl(pcie->base_config + PCI_PRIMARY_BUS);

	writel(BIT(20), pcie->base_config + H9P_CFG_AER_CAP +
	       PCI_ERR_UNCOR_STATUS);

	state->nvme_valid = readl(nvme + PCI_VENDOR_ID) != ~0U;
	if (state->nvme_valid) {
		for (i = 0; i < H9P_J172_QUIRK_CFG_DWORDS; i++)
			state->nvme[i] =
				readl(nvme + H9P_J172_QUIRK_CFG_FIRST +
				      i * sizeof(u32));
	}

	writel(PCI_ROM_ADDRESS_MASK, nvme + PCI_ROM_ADDRESS);
	readl(nvme + PCI_ROM_ADDRESS);
	writel(0, nvme + PCI_ROM_ADDRESS);
	writel(~0, nvme + PCI_BASE_ADDRESS_0);
	readl(nvme + PCI_BASE_ADDRESS_0);
	writel(PCI_BASE_ADDRESS_MEM_TYPE_64, nvme + PCI_BASE_ADDRESS_0);
	writel(0, nvme + PCI_BASE_ADDRESS_1);
	for (i = PCI_BASE_ADDRESS_2; i <= PCI_BASE_ADDRESS_5;
	     i += sizeof(u32)) {
		writel(~0, nvme + i);
		readl(nvme + i);
		writel(0, nvme + i);
	}

	config = pcie->base_config;
	writel(0, config + PCI_IO_BASE_UPPER16);
	writel(H9P_BRIDGE_WINDOW_DISABLED, config + PCI_MEMORY_BASE);
	writel(H9P_BRIDGE_WINDOW_DISABLED, config + PCI_PREF_MEMORY_BASE);
	writel(0, config + PCI_PREF_LIMIT_UPPER32);
	writel(~0, config + PCI_PREF_BASE_UPPER32);

	for (i = 1; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		writel(0, config + PCI_IO_BASE_UPPER16);
		writel(H9P_BRIDGE_WINDOW_DISABLED,
		       config + PCI_MEMORY_BASE);
		writel(~0, config + PCI_PREF_BASE_UPPER32);
		writel(0, config + PCI_PREF_LIMIT_UPPER32);
		writel(H9P_BRIDGE_WINDOW_DISABLED,
		       config + PCI_PREF_MEMORY_BASE);
		/*
		 * Firmware repeats the prefetch-window disable after updating
		 * both upper dwords. Preserve the second transaction: omitting
		 * it does not reproduce the natural port-3 lifecycle.
		 */
		writel(H9P_BRIDGE_WINDOW_DISABLED,
		       config + PCI_PREF_MEMORY_BASE);
		writel(0, config + PCI_PREF_LIMIT_UPPER32);
		writel(~0, config + PCI_PREF_BASE_UPPER32);
	}

	config = pcie->base_config;
	writel(0xc000c000, config + PCI_MEMORY_BASE);
	writel(H9P_BRIDGE_WINDOW_DISABLED, config + PCI_PREF_MEMORY_BASE);
	writel(0, config + PCI_PREF_LIMIT_UPPER32);
	writel(~0, config + PCI_PREF_BASE_UPPER32);
	writel(0xc0000000, nvme + PCI_BASE_ADDRESS_0);

	for (i = 0; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		writel(1, config + H9P_CFG_AER_CAP + PCI_ERR_UNCOR_STATUS);
		writel(1, config + H9P_CFG_AER_CAP + PCI_ERR_UNCOR_MASK);
		writel(0, config + H9P_CFG_AER_CAP + PCI_ERR_COR_STATUS);
		writel(0, config + H9P_CFG_AER_CAP + PCI_ERR_COR_MASK);

		devctlsts = readl(config + cap + PCI_EXP_DEVCTL);
		devctlsts = (devctlsts & GENMASK(31, 16)) |
			    H9P_ROOT_PORT_DEVCTL;
		writel(devctlsts, config + cap + PCI_EXP_DEVCTL);
	}
	apple_h9p_j172_quirk_postwrite_readback(pcie, cap);
}

static void
apple_h9p_j172_quirk_restore_state(struct apple_h9p_pcie *pcie, u64 cap,
				   const struct apple_h9p_j172_bridge_quirk_state *state)
{
	void __iomem *nvme = pcie->base_config + (3 << 20);
	void __iomem *config;
	unsigned int i;
	unsigned int j;

	if (state->nvme_valid) {
		for (i = 0; i < H9P_J172_QUIRK_CFG_DWORDS; i++)
			writel(state->nvme[i],
			       nvme + H9P_J172_QUIRK_CFG_FIRST +
			       i * sizeof(u32));
	}

	for (i = 0; i < ARRAY_SIZE(h9p_j172_quirk_ports); i++) {
		config = pcie->base_config +
			 h9p_j172_quirk_ports[i] * H9P_CFG_PORT_STRIDE;
		for (j = 0; j < H9P_J172_QUIRK_CFG_DWORDS; j++)
			writel(state->root[i][j],
			       config + H9P_J172_QUIRK_CFG_FIRST +
			       j * sizeof(u32));
		writel(state->root_aer_uncor_mask[i],
		       config + H9P_CFG_AER_CAP + PCI_ERR_UNCOR_MASK);
		writel(state->root_aer_cor_mask[i],
		       config + H9P_CFG_AER_CAP + PCI_ERR_COR_MASK);
		writel(state->root_devctlsts[i],
		       config + cap + PCI_EXP_DEVCTL);
	}

	writel(state->rc_port_ctl1,
	       pcie->base_rc + H9P_RC_PORT_CTL1(0));
	readl(pcie->base_rc + H9P_RC_PORT_CTL1(0));
}

static void apple_h9p_run_j172_bridge_quirk(struct apple_h9p_pcie *pcie,
					    u64 cap)
{
	struct apple_h9p_j172_bridge_quirk_state *state =
		pcie->j172_quirk_state;

	usleep_range(H9P_J172_QUIRK_FIRST_SETTLE_MIN_US,
		     H9P_J172_QUIRK_FIRST_SETTLE_MAX_US);
	apple_h9p_j172_quirk_save_state(pcie, cap, state);
	usleep_range(H9P_J172_QUIRK_ACK_SETTLE_MIN_US,
		     H9P_J172_QUIRK_ACK_SETTLE_MAX_US);
	apple_h9p_j172_quirk_replay(pcie, cap, state);
	usleep_range(H9P_J172_QUIRK_PREFIX_SETTLE_MIN_US,
		     H9P_J172_QUIRK_PREFIX_SETTLE_MAX_US);
	apple_h9p_j172_quirk_restore_state(pcie, cap, state);
}

static void apple_h9p_pcie_detach_genpd(struct apple_h9p_pcie *pcie)
{
	int i;

	if (!pcie->pd_dev || !pcie->pd_link)
		return;

	for (i = pcie->pd_count - 1; i >= 0; i--) {
		if (pcie->pd_link[i])
			device_link_del(pcie->pd_link[i]);
		if (!IS_ERR_OR_NULL(pcie->pd_dev[i]))
			dev_pm_domain_detach(pcie->pd_dev[i], true);
	}
}

static int apple_h9p_pcie_attach_genpd(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	int i;

	pcie->pd_count = of_count_phandle_with_args(dev->of_node,
						    "power-domains",
						    "#power-domain-cells");
	if (pcie->pd_count <= 1)
		return 0;

	pcie->pd_dev = devm_kcalloc(dev, pcie->pd_count,
				    sizeof(*pcie->pd_dev), GFP_KERNEL);
	if (!pcie->pd_dev)
		return -ENOMEM;

	pcie->pd_link = devm_kcalloc(dev, pcie->pd_count,
				     sizeof(*pcie->pd_link), GFP_KERNEL);
	if (!pcie->pd_link)
		return -ENOMEM;

	for (i = 0; i < pcie->pd_count; i++) {
		pcie->pd_dev[i] = dev_pm_domain_attach_by_id(dev, i);
		if (IS_ERR(pcie->pd_dev[i])) {
			apple_h9p_pcie_detach_genpd(pcie);
			return PTR_ERR(pcie->pd_dev[i]);
		}

		pcie->pd_link[i] = device_link_add(dev, pcie->pd_dev[i],
						   DL_FLAG_STATELESS |
						   DL_FLAG_PM_RUNTIME |
						   DL_FLAG_RPM_ACTIVE);
		if (!pcie->pd_link[i]) {
			apple_h9p_pcie_detach_genpd(pcie);
			return -EINVAL;
		}
	}

	return 0;
}

static void apple_h9p_pcie_genpd_cleanup(void *data)
{
	apple_h9p_pcie_detach_genpd(data);
}

static void apple_h9p_pcie_clk_cleanup(void *data)
{
	struct apple_h9p_pcie *pcie = data;

	while (pcie->clks_enabled) {
		unsigned int index = --pcie->clks_enabled;

		clk_disable_unprepare(pcie->clks[index].clk);
	}
}

static irqreturn_t apple_h9p_port_irq(int irq, void *data)
{
	struct apple_h9p_port_irq *port_irq = data;
	struct apple_h9p_pcie *pcie = port_irq->pcie;
	void __iomem *base = pcie->base_port[port_irq->index];
	u32 mask, status;

	mask = readl(base + H9P_PORT_IRQMASK);
	status = readl(base + H9P_PORT_IRQSTAT) & ~mask;
	if (!status)
		return IRQ_NONE;

	if (pcie->hw->port3_link_events && port_irq->index == 3 &&
	    (status & H9P_PORT_LINK_EVENT))
		writel(1, pcie->base_rc + H9P_RC_PORT_CTL1(0));

	writel(status, base + H9P_PORT_IRQSTAT);
	readl(base + H9P_PORT_IRQSTAT);

	return IRQ_HANDLED;
}

static void apple_h9p_arm_port_irq(struct apple_h9p_pcie *pcie,
				   unsigned int port)
{
	struct apple_h9p_port_irq *port_irq = &pcie->port_irq[port];
	void __iomem *base = pcie->base_port[port];

	if (port_irq->enabled) {
		disable_irq(port_irq->irq);
		port_irq->enabled = false;
	}

	writel(H9P_PORT_IRQMASK_ALL, base + H9P_PORT_IRQMASK);
	writel(H9P_PORT_IRQSTAT_PRE_LINK, base + H9P_PORT_IRQSTAT);
	readl(base + H9P_PORT_IRQSTAT);
	writel(H9P_PORT_IRQMASK_PRE_LINK, base + H9P_PORT_IRQMASK);
	readl(base + H9P_PORT_IRQMASK);
	enable_irq(port_irq->irq);
	port_irq->enabled = true;
}

static void apple_h9p_disable_port_irq(struct apple_h9p_pcie *pcie,
				       unsigned int port)
{
	struct apple_h9p_port_irq *port_irq = &pcie->port_irq[port];

	if (!port_irq->enabled)
		return;

	disable_irq(port_irq->irq);
	port_irq->enabled = false;
}

static int apple_h9p_pcie_request_port_irqs(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	unsigned int port;

	if (pcie->hw->no_port_irqs)
		return 0;

	for (port = 0; port < pcie->num_ports; port++) {
		struct apple_h9p_port_irq *port_irq = &pcie->port_irq[port];
		bool armed_later;
		char name[8];
		int irq, ret;

		if (!(pcie->enabled_ports & BIT(port)))
			continue;

		snprintf(name, sizeof(name), "port%u", port);
		irq = platform_get_irq_byname(pcie->pdev, name);
		if (irq < 0)
			return irq;

		armed_later = pcie->hw->port3_link_events && port == 3;
		port_irq->pcie = pcie;
		port_irq->index = port;
		port_irq->irq = irq;
		ret = devm_request_irq(dev, irq, apple_h9p_port_irq,
				       armed_later ? IRQF_NO_AUTOEN : 0,
				       dev_name(dev), port_irq);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request port %u IRQ\n",
					     port);
		port_irq->enabled = !armed_later;
	}

	return 0;
}

static struct apple_h9p_pcie *apple_h9p_pcie_lookup(struct device *dev)
{
	struct pci_host_bridge *bridge = dev_get_drvdata(dev);

	return bridge ? pci_host_bridge_priv(bridge) : NULL;
}

static void apple_h9p_limit_config_field(u32 *val, int where, int size,
					 int reg, u32 mask, u32 value)
{
	u32 access_mask;
	unsigned int shift;

	if (where < reg || where + size > reg + sizeof(u32))
		return;

	shift = (where - reg) * 8;
	access_mask = GENMASK(size * 8 - 1, 0);
	mask = (mask >> shift) & access_mask;
	value = (value >> shift) & access_mask;
	*val = (*val & ~mask) | (value & mask);
}

/*
 * Devices below a root port that is down must not be reached: with the port
 * unpowered a configuration request has nowhere to go.
 */
static bool apple_h9p_config_blocked(struct pci_bus *bus)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(cfg->parent);
	struct pci_bus *root = bus;

	if (!pcie || bus->number == cfg->busr.start)
		return false;
	while (root->parent && root->parent->parent)
		root = root->parent;
	return root->self && !(READ_ONCE(pcie->enabled_ports) &
			      BIT(PCI_SLOT(root->self->devfn)));
}

static int apple_h9p_pcie_config_read(struct pci_bus *bus, unsigned int devfn,
				      int where, int size, u32 *val)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_h9p_pcie *pcie;
	unsigned int port;
	u32 max_speed;
	int ret;

	if (bus->number == cfg->busr.start) {
		pcie = apple_h9p_pcie_lookup(cfg->parent);
		port = PCI_SLOT(devfn);
		if (!pcie || port >= pcie->num_ports ||
		    !(pcie->enabled_ports & BIT(port)))
			return PCIBIOS_DEVICE_NOT_FOUND;
	} else {
		pcie = NULL;
	}

	if (apple_h9p_config_blocked(bus)) {
		PCI_SET_ERROR_RESPONSE(val);
		return PCIBIOS_DEVICE_NOT_FOUND;
	}

	ret = pci_generic_config_read(bus, devfn, where, size, val);
	if (ret != PCIBIOS_SUCCESSFUL || !pcie)
		return ret;

	max_speed = pcie->max_link_speed[port];
	if (!max_speed || !pcie->pcie_cap[port])
		return ret;

	/*
	 * The H9P capability dwords are hardwired. Expose the operational
	 * max-link-speed limit through config space for ports whose runtime
	 * speed-change sequence is not implemented.
	 */
	apple_h9p_limit_config_field(val, where, size,
				     pcie->pcie_cap[port] + PCI_EXP_LNKCAP,
				     PCI_EXP_LNKCAP_SLS, max_speed);
	apple_h9p_limit_config_field(val, where, size,
				     pcie->pcie_cap[port] + PCI_EXP_LNKCAP2,
				     PCI_EXP_LNKCAP2_SLS,
				     GENMASK(max_speed, 1));

	return ret;
}

static int apple_h9p_pcie_config_write(struct pci_bus *bus, unsigned int devfn,
				       int where, int size, u32 val)
{
	struct pci_config_window *cfg = bus->sysdata;
	struct apple_h9p_pcie *pcie;

	if (bus->number == cfg->busr.start) {
		pcie = apple_h9p_pcie_lookup(cfg->parent);
		if (!pcie || PCI_SLOT(devfn) >= pcie->num_ports ||
		    !(pcie->enabled_ports & BIT(PCI_SLOT(devfn))))
			return PCIBIOS_DEVICE_NOT_FOUND;
	}

	if (apple_h9p_config_blocked(bus))
		return PCIBIOS_DEVICE_NOT_FOUND;

	if (where <= PCI_INTERRUPT_LINE && where + size > PCI_INTERRUPT_LINE)
		val |= 0xffu << ((PCI_INTERRUPT_LINE - where) << 3);

	return pci_generic_config_write(bus, devfn, where, size, val);
}

static unsigned int apple_h9p_pcie_bus_to_port(struct apple_h9p_pcie *pcie,
					       unsigned int bus)
{
	unsigned int port;

	for (port = 0; port < pcie->num_ports; port++) {
		u32 cfg, sec, sub;

		if (!(pcie->enabled_ports & BIT(port)))
			continue;

		cfg = readl(pcie->base_config + port * H9P_CFG_PORT_STRIDE +
			    PCI_PRIMARY_BUS);
		sec = (cfg >> 8) & 0xff;
		sub = (cfg >> 16) & 0xff;

		if (!sec || !sub || sec == 0xff || sub == 0xff)
			continue;
		if (bus >= sec && bus <= sub)
			return port;
	}

	return pcie->num_ports;
}

static int apple_h9p_pcie_device_port(struct apple_h9p_pcie *pcie,
				      struct device *dev)
{
	struct pci_dev *pdev;

	if (!dev_is_pci(dev))
		return -ENODEV;

	pdev = to_pci_dev(dev);
	if (!pdev->bus)
		return -ENODEV;

	return apple_h9p_pcie_bus_to_port(pcie, pdev->bus->number);
}

static int apple_h9p_set_msi_range(struct apple_h9p_pcie *pcie,
				   unsigned int port, u32 first, u32 count)
{
	unsigned int i;

	if (port >= pcie->num_ports || !is_power_of_2(count) ||
	    count > H9P_MSI_PER_PORT || first > H9P_NUM_MSI - count ||
	    (first & (count - 1)))
		return -EINVAL;

	for (i = 0; i < pcie->num_ports; i++) {
		if (i == port || !pcie->msi_count[i])
			continue;
		if (first < pcie->msi_first[i] + pcie->msi_count[i] &&
		    pcie->msi_first[i] < first + count)
			return -EINVAL;
	}

	pcie->msi_first[port] = first;
	pcie->msi_count[port] = count;
	return 0;
}

static unsigned int apple_h9p_msi_port(struct apple_h9p_pcie *pcie,
				       irq_hw_number_t hwirq)
{
	unsigned int port;

	for (port = 0; port < pcie->num_ports; port++)
		if (pcie->msi_count[port] && hwirq >= pcie->msi_first[port] &&
		    hwirq - pcie->msi_first[port] < pcie->msi_count[port])
			return port;

	return pcie->num_ports;
}

static u32 apple_h9p_msi_control(struct apple_h9p_pcie *pcie, unsigned int port)
{
	return 1 | ilog2(pcie->msi_count[port]) << 4;
}

static u32 apple_h9p_msi_vector_base(struct apple_h9p_pcie *pcie,
				     unsigned int port)
{
	return pcie->msi_first[port] * 0x10001;
}

static void apple_h9p_msi_compose_msg(struct irq_data *d, struct msi_msg *msg)
{
	struct apple_h9p_pcie *pcie = irq_data_get_irq_chip_data(d);

	msg->address_lo = lower_32_bits(pcie->msi_doorbell);
	msg->address_hi = upper_32_bits(pcie->msi_doorbell);
	msg->data = d->hwirq;
}

static struct irq_chip apple_h9p_msi_bottom_chip = {
	.name = "Apple H9P PCIe MSI",
	.irq_mask = irq_chip_mask_parent,
	.irq_unmask = irq_chip_unmask_parent,
	.irq_eoi = irq_chip_eoi_parent,
	.irq_set_affinity = irq_chip_set_affinity_parent,
	.irq_compose_msi_msg = apple_h9p_msi_compose_msg,
};

static int apple_h9p_msi_alloc(struct irq_domain *domain, unsigned int virq,
			       unsigned int nr_irqs, void *args)
{
	struct apple_h9p_pcie *pcie = domain->host_data;
	struct irq_fwspec fwspec = pcie->msi_fwspec;
	msi_alloc_info_t *info = args;
	struct msi_desc *desc = info ? info->desc : NULL;
	struct device *msi_dev = desc ? msi_desc_to_dev(desc) : NULL;
	struct pci_dev *pdev;
	unsigned long flags;
	unsigned int port, base, i;
	int ret, slot;

	/*
	 * Multi-message MSI takes a power-of-two block whose first vector is
	 * aligned to its size: the device ORs the vector index into the
	 * message data, which is the first vector's hwirq (compose_msg).
	 */
	if (!nr_irqs || !is_power_of_2(nr_irqs) || !msi_dev || !dev_is_pci(msi_dev))
		return -ENOSPC;

	pdev = to_pci_dev(msi_dev);
	if (!pdev->bus)
		return -ENOSPC;

	port = apple_h9p_pcie_bus_to_port(pcie, pdev->bus->number);
	if (port >= pcie->num_ports)
		return -ENOSPC;
	if (!(pcie->enabled_ports & BIT(port)))
		return -ENOSPC;
	if (nr_irqs > pcie->msi_count[port] || pcie->msi_first[port] % nr_irqs)
		return -ENOSPC;

	spin_lock_irqsave(&pcie->used_msi_lock, flags);
	slot = bitmap_find_free_region(pcie->used_msi[port], pcie->msi_count[port],
				       ilog2(nr_irqs));
	spin_unlock_irqrestore(&pcie->used_msi_lock, flags);
	if (slot < 0)
		return -ENOSPC;

	base = pcie->msi_first[port] + slot;
	for (i = 0; i < nr_irqs; i++) {
		fwspec = pcie->msi_fwspec;
		fwspec.param[fwspec.param_count - 2] += base + i;
		ret = irq_domain_alloc_irqs_parent(domain, virq + i, 1, &fwspec);
		if (ret)
			goto err_free;
		irq_domain_set_hwirq_and_chip(domain, virq + i, base + i,
					      &apple_h9p_msi_bottom_chip, pcie);
	}
	return 0;

err_free:
	if (i)
		irq_domain_free_irqs_parent(domain, virq, i);
	spin_lock_irqsave(&pcie->used_msi_lock, flags);
	bitmap_release_region(pcie->used_msi[port], slot, ilog2(nr_irqs));
	spin_unlock_irqrestore(&pcie->used_msi_lock, flags);
	return ret;
}

static void apple_h9p_msi_free(struct irq_domain *domain, unsigned int virq,
			       unsigned int nr_irqs)
{
	struct irq_data *d = irq_domain_get_irq_data(domain, virq);
	struct apple_h9p_pcie *pcie = d ? irq_data_get_irq_chip_data(d) : NULL;
	irq_hw_number_t hwirq;
	unsigned long flags;
	unsigned int i;

	if (!pcie || !d)
		return;

	hwirq = d->hwirq;
	irq_domain_free_irqs_parent(domain, virq, nr_irqs);

	spin_lock_irqsave(&pcie->used_msi_lock, flags);
	for (i = 0; i < nr_irqs; i++) {
		irq_hw_number_t irq = hwirq + i;
		unsigned int port = apple_h9p_msi_port(pcie, irq);

		if (port < pcie->num_ports)
			__clear_bit(irq - pcie->msi_first[port],
				    pcie->used_msi[port]);
	}
	spin_unlock_irqrestore(&pcie->used_msi_lock, flags);
}

static const struct irq_domain_ops apple_h9p_msi_domain_ops = {
	.alloc = apple_h9p_msi_alloc,
	.free = apple_h9p_msi_free,
};

static const struct msi_parent_ops apple_h9p_msi_parent_ops = {
	.supported_flags = MSI_GENERIC_FLAGS_MASK | MSI_FLAG_PCI_MSIX |
			   MSI_FLAG_MULTI_PCI_MSI,
	.required_flags = MSI_FLAG_USE_DEF_DOM_OPS |
			  MSI_FLAG_USE_DEF_CHIP_OPS |
			  MSI_FLAG_PCI_MSI_MASK_PARENT,
	.chip_flags = MSI_CHIP_FLAG_SET_EOI,
	.bus_select_token = DOMAIN_BUS_PCI_MSI,
	.init_dev_msi_info = msi_lib_init_dev_msi_info,
};

static int apple_h9p_pcie_setup_msi(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev);
	struct irq_domain_info info = {
		.fwnode = fwnode,
		.ops = &apple_h9p_msi_domain_ops,
		.size = H9P_NUM_MSI,
		.host_data = pcie,
	};
	struct of_phandle_args args = {};
	int ret;

	ret = of_parse_phandle_with_args(to_of_node(fwnode), "msi-ranges",
					 "#interrupt-cells", 0, &args);
	if (ret)
		return ret;

	ret = of_property_read_u32_index(to_of_node(fwnode), "msi-ranges",
					 args.args_count + 1, &pcie->nvecs);
	if (ret)
		goto out_put_node;
	if (pcie->nvecs != H9P_NUM_MSI) {
		ret = -EINVAL;
		goto out_put_node;
	}

	of_phandle_args_to_fwspec(args.np, args.args, args.args_count,
				  &pcie->msi_fwspec);
	info.parent = irq_find_matching_fwspec(&pcie->msi_fwspec,
					       DOMAIN_BUS_WIRED);
	if (!info.parent) {
		ret = -ENXIO;
		goto out_put_node;
	}

	pcie->irq_dom = msi_create_parent_irq_domain(&info,
						     &apple_h9p_msi_parent_ops);
	if (!pcie->irq_dom)
		ret = -ENOMEM;

out_put_node:
	of_node_put(args.np);
	return ret;
}

static void apple_h9p_pcie_msi_cleanup(void *data)
{
	struct apple_h9p_pcie *pcie = data;

	irq_domain_remove(pcie->irq_dom);
}

static u64 apple_h9p_read_pci_cap(struct apple_h9p_pcie *pcie,
				  unsigned int busdevfn, u32 type)
{
	void __iomem *cfg = pcie->base_config + (busdevfn << 12);
	u32 ptr = readl(cfg + PCI_CAPABILITY_LIST) & 0xff;
	unsigned int ttl = 48;

	while (ptr && ttl--) {
		u32 next = readl(cfg + ptr);

		if (ptr < PCI_STD_HEADER_SIZEOF || ptr > 0xfc || (ptr & 3))
			break;
		if ((next & 0xff) == type)
			return ptr;
		ptr = (next >> 8) & 0xff;
	}

	return 0;
}

static int apple_h9p_wait(void __iomem *addr, u32 mask, u32 min, u32 max,
			  unsigned long timeout_us)
{
	u32 val;

	return readl_poll_timeout(addr, val, (val & mask) >= min &&
				  (val & mask) <= max, 1000, timeout_us);
}

static int apple_h9p_wait_gpio(struct gpio_desc *desc, int value,
			       unsigned long timeout_us)
{
	ktime_t timeout = ktime_add_us(ktime_get(), timeout_us);
	int ret;

	do {
		ret = gpiod_get_value_cansleep(desc);
		if (ret < 0)
			return ret;
		if (ret == value)
			return 0;
		usleep_range(1000, 2000);
	} while (ktime_before(ktime_get(), timeout));

	return -ETIMEDOUT;
}

static irqreturn_t apple_h9p_nvmmu_irq(int irq, void *data)
{
	struct apple_h9p_nvmmu *nvmmu = data;
	struct apple_h9p_pcie *pcie = nvmmu->pcie;

	dev_err_ratelimited(pcie->dev, "storage-port NVMMU fault interrupt\n");
	return IRQ_HANDLED;
}

/*
 * Program the NVMMU from the tables allocated by apple_h9p_setup_nvmmu(). The
 * storage port has to be powered; the tables have to be zeroed.
 */
static int apple_h9p_program_nvmmu(struct apple_h9p_pcie *pcie)
{
	struct apple_h9p_nvmmu *nvmmu = &pcie->nvmmu;
	u32 val;
	int ret;

	if (pcie->hw->nvmmu_inv_fifo) {
		/*
		 * iOS's S8003 order: the invalidate FIFO drained, the old SART
		 * aperture off before its address changes, the zeroed scratch
		 * page and TCBs visible, then scratch page, TCB base, init, SART.
		 */
		ret = readl_poll_timeout(pcie->base_port[0] +
					 S8003_PORT_NVMMU_INV_FIFO, val,
					 val & S8003_PORT_NVMMU_INV_FIFO_EMPTY,
					 10, S8003_NVMMU_INV_FIFO_TIMEOUT_US);
		if (ret)
			return ret;
		h9p_writel_flush(0, nvmmu->base + H9P_NVMMU_SART_CTRL);
		dma_wmb();
		h9p_writel_flush(lower_32_bits(nvmmu->tcb_table_dma),
				 nvmmu->base + H9P_NVMMU_TCB_TABLE_LO);
		h9p_writel_flush(upper_32_bits(nvmmu->tcb_table_dma),
				 nvmmu->base + H9P_NVMMU_TCB_TABLE_HI);
		h9p_writel_flush(lower_32_bits(nvmmu->tcb_dma),
				 nvmmu->base + H9P_NVMMU_TCB_BASE_LO);
		h9p_writel_flush(upper_32_bits(nvmmu->tcb_dma),
				 nvmmu->base + H9P_NVMMU_TCB_BASE_HI);
	} else {
		h9p_writel_flush(lower_32_bits(nvmmu->tcb_dma),
				 nvmmu->base + H9P_NVMMU_TCB_BASE_LO);
		h9p_writel_flush(upper_32_bits(nvmmu->tcb_dma),
				 nvmmu->base + H9P_NVMMU_TCB_BASE_HI);
		h9p_writel_flush(lower_32_bits(nvmmu->tcb_table_dma),
				 nvmmu->base + H9P_NVMMU_TCB_TABLE_LO);
		h9p_writel_flush(upper_32_bits(nvmmu->tcb_table_dma),
				 nvmmu->base + H9P_NVMMU_TCB_TABLE_HI);
	}
	h9p_writel_flush(H9P_NVMMU_TCB_CTRL_INIT,
			 nvmmu->base + H9P_NVMMU_TCB_CTRL);

	ret = apple_h9p_wait(nvmmu->base + H9P_NVMMU_TCB_CTRL,
			     pcie->hw->nvmmu_init_busy, 0, 0, 250000);
	if (ret)
		return ret;

	h9p_writel_flush(nvmmu->va_base - 0x80000000U,
			 nvmmu->base + H9P_NVMMU_SART_VA_BASE);
	h9p_writel_flush(round_up(nvmmu->va_base + nvmmu->size,
				  H9P_NVMMU_SART_ALIGNMENT) - 0x80100000U,
			 nvmmu->base + H9P_NVMMU_SART_VA_END);
	h9p_writel_flush(nvmmu->pa_base >> 20,
			 nvmmu->base + H9P_NVMMU_SART_PA_BASE);
	h9p_writel_flush(1, nvmmu->base + H9P_NVMMU_SART_CTRL);

	return 0;
}

static int apple_h9p_setup_nvmmu(struct apple_h9p_pcie *pcie)
{
	struct apple_h9p_nvmmu *nvmmu = &pcie->nvmmu;
	struct device *dev = pcie->dev;
	struct device_node *mem_np;
	struct resource res;
	resource_size_t size;
	u32 iova;
	int irq;
	int ret;

	if (!(pcie->enabled_ports & BIT(0)) || !nvmmu->base)
		return 0;

	mem_np = of_parse_phandle(dev->of_node, "apple,nvme-hmb", 0);
	if (!mem_np)
		return dev_err_probe(dev, -EINVAL,
				     "NVMMU is missing apple,nvme-hmb\n");

	ret = of_address_to_resource(mem_np, 0, &res);
	if (ret)
		goto out_put_node;

	ret = of_property_read_u32(dev->of_node, "apple,nvmmu-iova", &iova);
	if (ret)
		goto out_put_node;

	size = resource_size(&res);
	if (size < H9P_NVMMU_SART_ALIGNMENT || size > U32_MAX ||
	    !IS_ALIGNED(res.start, H9P_NVMMU_SART_ALIGNMENT) ||
	    !IS_ALIGNED(iova, H9P_NVMMU_SART_ALIGNMENT) ||
	    iova < 0x80000000U ||
	    iova > U32_MAX - (H9P_NVMMU_SART_ALIGNMENT - 1) ||
	    size > U32_MAX - iova - (H9P_NVMMU_SART_ALIGNMENT - 1)) {
		ret = -EINVAL;
		goto out_put_node;
	}

	nvmmu->pcie = pcie;
	nvmmu->pa_base = res.start;
	nvmmu->va_base = iova;
	nvmmu->size = size;
	nvmmu->tcb_size = round_up(APPLE_ANS_NVMMU_MAX_REQS *
				   H9P_NVMMU_TCB_BYTES, PAGE_SIZE);
	nvmmu->tcb_table_size = PAGE_SIZE * 16;
	nvmmu->tcb_sgl_size = round_up(APPLE_ANS_NVMMU_MAX_REQS *
				       H9P_NVMMU_SGL_WORDS * sizeof(u32),
				       PAGE_SIZE);

	nvmmu->tcb = dmam_alloc_attrs(dev, nvmmu->tcb_size, &nvmmu->tcb_dma,
				      GFP_KERNEL | __GFP_ZERO,
				      DMA_ATTR_WRITE_COMBINE);
	if (!nvmmu->tcb) {
		ret = -ENOMEM;
		goto out_put_node;
	}

	nvmmu->tcb_table = dmam_alloc_attrs(dev, nvmmu->tcb_table_size,
					    &nvmmu->tcb_table_dma,
					    GFP_KERNEL | __GFP_ZERO,
					    DMA_ATTR_WRITE_COMBINE);
	if (!nvmmu->tcb_table) {
		ret = -ENOMEM;
		goto out_put_node;
	}

	nvmmu->tcb_sgl = dmam_alloc_attrs(dev, nvmmu->tcb_sgl_size,
					  &nvmmu->tcb_sgl_dma,
					  GFP_KERNEL | __GFP_ZERO,
					  DMA_ATTR_WRITE_COMBINE);
	if (!nvmmu->tcb_sgl) {
		ret = -ENOMEM;
		goto out_put_node;
	}

	spin_lock_init(&nvmmu->inv_lock);
	ret = apple_h9p_program_nvmmu(pcie);
	if (ret)
		goto out_put_node;

	irq = platform_get_irq_byname_optional(pcie->pdev, "nvmmu");
	if (irq > 0) {
		ret = devm_request_irq(dev, irq, apple_h9p_nvmmu_irq, 0,
				       dev_name(dev), nvmmu);
		if (ret)
			goto out_put_node;
	} else if (irq != -ENXIO) {
		ret = irq;
		goto out_put_node;
	}

	nvmmu->ready = true;
	dev_dbg(dev, "storage-port NVMMU window %#x@%pa size %#x\n",
		nvmmu->va_base, &res.start, nvmmu->size);

out_put_node:
	of_node_put(mem_np);
	return ret;
}

static int apple_h9p_nvmmu_invalidate(struct apple_h9p_pcie *pcie,
				      unsigned int tag)
{
	struct apple_h9p_nvmmu *nvmmu = &pcie->nvmmu;
	unsigned long flags;
	u32 val;
	int ret;

	if (!pcie->hw->nvmmu_inv_fifo) {
		h9p_writel_flush(tag, nvmmu->base + H9P_NVMMU_TCB_CTRL);
		return 0;
	}

	/* Tags not mapped since their last invalidate aren't cached */
	if (!test_bit(tag, nvmmu->mapped))
		return 0;

	spin_lock_irqsave(&nvmmu->inv_lock, flags);
	ret = readl_poll_timeout_atomic(pcie->base_port[0] +
					S8003_PORT_NVMMU_INV_FIFO, val,
					val & S8003_PORT_NVMMU_INV_FIFO_EMPTY,
					1, S8003_NVMMU_INV_FIFO_TIMEOUT_US);
	if (!ret)
		writel(tag, nvmmu->base + H9P_NVMMU_TCB_CTRL);
	spin_unlock_irqrestore(&nvmmu->inv_lock, flags);

	if (ret) {
		dev_err_ratelimited(pcie->dev,
				    "NVMMU invalidate FIFO not empty (%#x), tag %u\n",
				    val, tag);
		return ret;
	}

	clear_bit(tag, nvmmu->mapped);
	return 0;
}

/*
 * Program TCBs the way iOS (AppleNVMeMMU) does: exactly one direction per
 * TCB, since iOS rejects in-out transfers, and the page count written last
 * when mapping and first when retiring, because a non-zero count is what
 * makes the TCB valid to the NVMMU.
 */
int apple_ans_nvmmu_map(struct device *dev, unsigned int tag,
			const u64 *pages, unsigned int npages,
			bool to_memory, dma_addr_t *iova)
{
	struct apple_h9p_nvmmu *nvmmu;
	struct apple_h9p_pcie *pcie;
	struct device *host_dev = dev;
	unsigned int port;
	unsigned int i;
	u64 sgl_dma;
	u32 *tcb;
	u32 *sgl;
	int ret;

	if (tag >= APPLE_ANS_NVMMU_MAX_REQS ||
	    npages > APPLE_ANS_NVMMU_MAX_PAGES)
		return -EINVAL;
	if (npages && !pages)
		return -EINVAL;

	while (host_dev && host_dev->bus == dev->bus)
		host_dev = host_dev->parent;
	if (!host_dev || !host_dev->parent)
		return -ENODEV;

	pcie = apple_h9p_pcie_lookup(host_dev->parent);
	if (!pcie)
		return -ENODEV;

	ret = apple_h9p_pcie_device_port(pcie, dev);
	if (ret < 0)
		return ret;
	port = ret;
	if (port != 0 || !(pcie->enabled_ports & BIT(0)))
		return -ENODEV;

	nvmmu = &pcie->nvmmu;
	if (!nvmmu->ready)
		return -EOPNOTSUPP;

	tcb = (u32 *)nvmmu->tcb + tag * H9P_NVMMU_TCB_DWORDS;
	sgl = (u32 *)nvmmu->tcb_sgl + tag * H9P_NVMMU_SGL_WORDS;

	WRITE_ONCE(tcb[H9P_NVMMU_TCB_NPAGES], 0);
	dma_wmb();
	memset(tcb, 0, H9P_NVMMU_TCB_BYTES);

	if (!npages) {
		dma_wmb();
		if (iova)
			*iova = 0;
		return apple_h9p_nvmmu_invalidate(pcie, tag);
	}

	memset(sgl, 0, H9P_NVMMU_SGL_WORDS * sizeof(*sgl));
	for (i = 0; i < npages; i++)
		sgl[i] = pages[i] >> ilog2(APPLE_ANS_NVMMU_PAGE_SIZE);

	tcb[H9P_NVMMU_TCB_FLAGS] = to_memory ? H9P_NVMMU_TCB_WRITE :
					       H9P_NVMMU_TCB_READ;
	tcb[H9P_NVMMU_TCB_PAGE0] = pages[0] >> ilog2(APPLE_ANS_NVMMU_PAGE_SIZE);
	sgl_dma = nvmmu->tcb_sgl_dma + tag * H9P_NVMMU_SGL_WORDS * sizeof(*sgl);
	memcpy(&tcb[H9P_NVMMU_TCB_SGL], &sgl_dma, sizeof(sgl_dma));

	dma_wmb();
	WRITE_ONCE(tcb[H9P_NVMMU_TCB_NPAGES], npages);
	dma_wmb();
	set_bit(tag, nvmmu->mapped);

	if (iova)
		*iova = H9P_NVMMU_FLATDMA_BASE + tag * H9P_NVMMU_FLATDMA_STRIDE;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_ans_nvmmu_map);

/* The host of the ANS endpoint @dev on the storage port, or NULL */
static struct apple_h9p_pcie *apple_ans_endpoint_host(struct device *dev)
{
	struct device *host = dev;
	struct apple_h9p_pcie *pcie;

	while (host && host->bus == dev->bus)
		host = host->parent;
	if (!host || !host->parent)
		return NULL;
	pcie = apple_h9p_pcie_lookup(host->parent);
	if (!pcie || apple_h9p_pcie_device_port(pcie, dev) != 0)
		return NULL;
	return pcie;
}

int apple_ans_nvmmu_drain(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_ans_endpoint_host(dev);
	u32 fifo;

	if (!pcie || !pcie->nvmmu.ready)
		return -ENODEV;
	if (!pcie->hw->nvmmu_inv_fifo)
		return 0;
	if (!bitmap_empty(pcie->nvmmu.mapped, APPLE_ANS_NVMMU_MAX_REQS))
		return -EBUSY;

	return readl_poll_timeout(pcie->base_port[0] +
				  S8003_PORT_NVMMU_INV_FIFO, fifo,
				  fifo & S8003_PORT_NVMMU_INV_FIFO_EMPTY, 10,
				  S8003_NVMMU_INV_FIFO_TIMEOUT_US);
}
EXPORT_SYMBOL_GPL(apple_ans_nvmmu_drain);

int apple_ans_stopped(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_ans_endpoint_host(dev);
	int ret;

	/* The last invalidate has to leave the FIFO as well */
	ret = apple_ans_nvmmu_drain(dev);
	if (ret)
		return ret;

	WRITE_ONCE(pcie->nvmmu.ans_stopped, true);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_ans_stopped);

static bool apple_h9p_ltssm_link_up(u32 ltssm)
{
	return ltssm >= H9P_PORT_LTSSM_L0 && ltssm <= H9P_PORT_LTSSM_L1_IDLE;
}

static bool apple_h9p_link_up(struct apple_h9p_pcie *pcie, unsigned int port)
{
	u32 linksts = readl(pcie->base_port[port] + H9P_PORT_LINKSTS);

	linksts = FIELD_GET(H9P_PORT_LINKSTS_LTSSM, linksts);
	return apple_h9p_ltssm_link_up(linksts);
}

static int apple_h9p_wait_link(struct apple_h9p_pcie *pcie, unsigned int port,
			       u32 timeout_us, u32 *last_linksts)
{
	ktime_t timeout = ktime_add_us(ktime_get(), timeout_us);

	do {
		u32 linksts = readl(pcie->base_port[port] + H9P_PORT_LINKSTS);
		u32 ltssm = FIELD_GET(H9P_PORT_LINKSTS_LTSSM, linksts);

		*last_linksts = linksts;

		if (apple_h9p_ltssm_link_up(ltssm))
			return 0;

		if (!ktime_before(ktime_get(), timeout))
			break;
		usleep_range(1000, 2000);
	} while (true);

	return -ETIMEDOUT;
}

static int apple_h9p_enable_rc_port(struct apple_h9p_pcie *pcie,
				    unsigned int port)
{
	u32 linksts;
	int ret;

	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL2(port), 1, 0);
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL1(port), 0, 1);

	ret = apple_h9p_wait(pcie->base_rc + H9P_RC_COMMON_STAT,
			     H9P_RC_COMMON_STAT_INIT_DONE,
			     H9P_RC_COMMON_STAT_INIT_DONE,
			     H9P_RC_COMMON_STAT_INIT_DONE, 250000);
	if (ret)
		return ret;

	usleep_range(100, 200);
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL0(port), 0, 1);
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL0(port), 0x100, 0);
	usleep_range(100, 200);
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL2(port), 0, 1);
	if (port == 3) {
		ret = readl_poll_timeout_atomic(pcie->base_port[port] +
						 H9P_PORT_LINKSTS,
						 linksts,
						 FIELD_GET(H9P_PORT_LINKSTS_HW_STATE,
							   linksts) ==
						 H9P_PORT_LINKSTS_HW_READY,
						 1, 100);
		if (ret)
			return ret;
	}
	writel(H9P_LINK_SPEED_8GT,
	       pcie->base_rc + H9P_RC_PORT_LINK_RATE(port));
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL1(port), 0x100, 0);

	return 0;
}

/*
 * The T8011 storage port's NVMe mode. The ADT has no no-nand-sysclk-gating
 * flag, so RC common control 1 takes 1 before the NAND system clock opens.
 */
static void apple_t8011_set_nvme_mode(struct apple_h9p_pcie *pcie,
				      bool enable)
{
	if (enable) {
		writel(1, pcie->base_rc + H9P_RC_COMMON_CTL1);
		usleep_range(100, 200);
	}
	h9p_writel_flush(enable, pcie->base_rc + T8011_RC_NAND_SYSCLK);
}

/*
 * T8011 uses LINKSTS bit 2 for pipe-clock gating. Require two consecutive
 * ungated samples, as AppleT8011PCIePort does, but always keep a deadline.
 */
static int apple_t8011_wait_pipe_clock(struct apple_h9p_pcie *pcie, unsigned int port)
{
	ktime_t deadline = ktime_add_us(ktime_get(), 250000);
	unsigned int ready = 0;

	while (ktime_before(ktime_get(), deadline)) {
		usleep_range(5000, 5500);
		if (readl(pcie->base_port[port] + H9P_PORT_LINKSTS) & BIT(2))
			ready = 0;
		else if (++ready == 2)
			return 0;
	}

	return -ETIMEDOUT;
}

static int apple_t8011_enable_rc_port(struct apple_h9p_pcie *pcie, unsigned int port,
				      bool appclk_auto_dis, bool muxed_auxclk_auto_dis,
				      unsigned int refclk_to_perst_us)
{
	void __iomem *rc = pcie->base_rc;
	int ret;

	h9p_rmw(rc + H9P_RC_PORT_CTL2(port), BIT(0), 0);
	h9p_rmw(rc + H9P_RC_PORT_CTL1(port), 0, BIT(0));

	ret = apple_h9p_wait(rc + T8011_RC_COMMON_STAT, BIT(4), BIT(4), BIT(4),
			     250000);
	if (ret) {
		dev_err(pcie->dev, "port %u common port-ready wait failed: %d (RC[%#x]=%#x)\n",
			port, ret, T8011_RC_COMMON_STAT, readl(rc + T8011_RC_COMMON_STAT));
		return ret;
	}

	usleep_range(100, 200);
	h9p_rmw(rc + T8011_RC_PORT_PIPE_RESET(port), BIT(4), 0);
	ret = apple_h9p_wait(rc + T8011_RC_PORT_STAT(port), BIT(0), 0, 0,
			     250000);
	if (ret) {
		dev_err(pcie->dev, "port %u port reset wait failed: %d (RC[%#x]=%#x)\n",
			port, ret, T8011_RC_PORT_STAT(port),
			readl(rc + T8011_RC_PORT_STAT(port)));
		return ret;
	}

	h9p_rmw(rc + H9P_RC_PORT_CTL0(port), 0, BIT(0));
	h9p_rmw(rc + H9P_RC_PORT_CTL0(port), BIT(8),
		appclk_auto_dis ? BIT(8) : 0);
	if (muxed_auxclk_auto_dis)
		h9p_rmw(rc + H9P_RC_PORT_CTL0(port), 0, BIT(20));

	usleep_range(refclk_to_perst_us, refclk_to_perst_us + 100);
	h9p_rmw(rc + H9P_RC_PORT_CTL2(port), 0, BIT(0));

	ret = apple_t8011_wait_pipe_clock(pcie, port);
	if (ret) {
		dev_err(pcie->dev, "port %u pipe clock wait failed: %d (LINKSTS=%#x)\n",
			port, ret, readl(pcie->base_port[port] + H9P_PORT_LINKSTS));
		return ret;
	}

	writel(H9P_LINK_SPEED_8GT, rc + H9P_RC_PORT_LINK_RATE(port));
	return 0;
}

static int apple_h9p_preinit_phy_port(struct apple_h9p_pcie *pcie,
				      unsigned int port)
{
	int ret;

	ret = apple_h9p_enable_rc_port(pcie, port);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "port %u preinit timeout\n", port);

	ret = apple_h9p_wait(pcie->base_phy + H9P_PHY_PORTMASK,
			     BIT(port), BIT(port), BIT(port), 250000);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "port %u preinit PHY timeout\n", port);

	return 0;
}

static void apple_h9p_program_phy_port(struct apple_h9p_pcie *pcie,
				       unsigned int port)
{
	unsigned int phy_lane = pcie->phy_lane[port];

	h9p_rmw(pcie->base_phy_ip + H9P_PHY_IP_EQ_COMMON0, 0, 0x4000);
	h9p_rmw(pcie->base_phy_ip + H9P_PHY_IP_EQ_COMMON1, 0, 0x4000);
	h9p_rmw(pcie->base_phy_ip + H9P_PHY_IP_EQ_TIME0, 0xfff, 100);
	h9p_rmw(pcie->base_phy_ip + H9P_PHY_IP_EQ_TIME1, 0xfff, 25);
	h9p_rmw(pcie->base_phy_ip +
		H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_EQ_CTL),
		0, 0x4000);
	writel(0, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_IDLE));
	h9p_rmw(pcie->base_phy_ip +
		H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_EQ_PRESET),
		0xfff, 0x600);
	writel(0x3105, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_RX_CTL0));
	h9p_rmw(pcie->base_phy_ip +
		H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_RX_CTL1),
		0xff, 0x9f);
	h9p_rmw(pcie->base_phy_ip +
		H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_RX_CTL2),
		0xff, 0x01);
	h9p_rmw(pcie->base_phy_ip +
		H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_RX_CTL3),
		0x1f, 0x0a);
	writel(175, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER0));
	writel(175, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER1));
	writel(333, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER2));
	writel(333, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER3));
	writel(530, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER4));
	writel(530, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_TIMER5));
	writel(0, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_CLEAR0));
	writel(0, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_CLEAR1));
	writel(0, pcie->base_phy_ip +
	       H9P_PHY_IP_PORT(phy_lane, H9P_PHY_IP_PORT_CLEAR2));
}

static int apple_t8010_setup_port(struct apple_h9p_pcie *pcie, unsigned int port,
				  enum apple_h9p_port_result *result)
{
	struct device *dev = pcie->dev;
	void __iomem *config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	unsigned int phy_lane = pcie->phy_lane[port];
	u32 bridge_header[H9P_BRIDGE_HEADER_DWORDS];
	u64 cap;
	u32 linksts;
	int ret;

	*result = APPLE_H9P_PORT_READY;
	if (apple_h9p_link_up(pcie, port))
		return 0;

	if (pcie->inherited_perst_pending & BIT(port)) {
		pcie->inherited_perst_pending &= ~BIT(port);
	} else {
		ret = gpiod_direction_output(pcie->perst[port], 1);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to assert port %u PERST#\n",
					     port);
		usleep_range(250, 1000);
	}

	ret = apple_h9p_enable_rc_port(pcie, port);
	if (ret)
		return dev_err_probe(dev, ret, "port %u init timeout\n", port);

	if (pcie->manual_dart[port]) {
		ret = apple_dart_reload_configuration(pcie->manual_dart[port],
						      pcie->manual_dart_sid[port]);
		/*
		 * -EBUSY: a device is attached to the stream, so this isn't
		 * the probe. Its translation is rebuilt by the DART driver's
		 * resume, or by the next attach.
		 */
		if (ret == -EBUSY)
			ret = 0;
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to reload port %u DART\n", port);
	}

	ret = apple_h9p_wait(pcie->base_phy + H9P_PHY_PORTMASK,
			     BIT(phy_lane), BIT(phy_lane), BIT(phy_lane),
			     250000);
	if (ret)
		return dev_err_probe(dev, ret,
				     "port %u PHY lane %u up timeout\n",
				     port, phy_lane);

	if (!(pcie->hardware_trained_phy_ports & BIT(port)))
		apple_h9p_program_phy_port(pcie, port);
	if (pcie->clkreq[port]) {
		ret = apple_h9p_wait_gpio(pcie->clkreq[port], 1, 250000);
		if (ret)
			return dev_err_probe(dev, ret,
					     "port %u CLKREQ# timeout\n", port);
	}

	cap = apple_h9p_read_pci_cap(pcie, port << 3, PCI_CAP_ID_EXP);
	if (cap) {
		pcie->pcie_cap[port] = cap;
		h9p_rmww(config + cap + PCI_EXP_LNKCTL2, PCI_EXP_LNKCTL2_TLS,
			 port ? H9P_LINK_SPEED_2_5GT : H9P_LINK_SPEED_8GT);
	}

	apple_h9p_apply_tunables(config, h9p_config_tunables,
				 ARRAY_SIZE(h9p_config_tunables));
	if (port != 3)
		apple_h9p_save_bridge_header(config, bridge_header);
	apple_h9p_apply_tunables(pcie->base_port[port], h9p_port_tunables,
				 ARRAY_SIZE(h9p_port_tunables));

	h9p_rmw(config + H9P_CFG_PORT_MISC, 0, 1);

	if (port == 3) {
		if (!cap) {
			linksts = readl(pcie->base_port[port] +
					H9P_PORT_LINKSTS);
			ret = -ENODEV;
			goto disable_port;
		}
	}

	if (port == 3) {
		apple_h9p_arm_port_irq(pcie, port);
	} else {
		writel(H9P_PORT_IRQMASK_PRE_LINK,
		       pcie->base_port[port] + H9P_PORT_IRQMASK);
		writel(H9P_PORT_IRQSTAT_PRE_LINK,
		       pcie->base_port[port] + H9P_PORT_IRQSTAT);
	}

	h9p_rmw(pcie->base_port[port] + H9P_PORT_ENABLE, 0,
		H9P_PORT_ENABLE_APPLE);
	writel(apple_h9p_msi_control(pcie, port), pcie->base_port[port] + H9P_PORT_MSICTL);
	writel(apple_h9p_msi_vector_base(pcie, port),
	       pcie->base_port[port] + H9P_PORT_MSIVECBASE);

	if (port == 3) {
		if (pcie->hw->j172_bridge_quirk)
			apple_h9p_run_j172_bridge_quirk(pcie, cap);
		h9p_rmww(config + cap + PCI_EXP_LNKCTL, 0,
			 PCI_EXP_LNKCTL_LBMIE | PCI_EXP_LNKCTL_LABIE);
	}

	writel(H9P_PORT_IRQMASK_LINK_UP,
	       pcie->base_port[port] + H9P_PORT_IRQMASK);
	if ((pcie->deferred_power_ports & BIT(port)) &&
	    !pcie->pwrctrl_powered) {
		ret = pci_pwrctrl_power_on_devices(pcie->dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to power port %u endpoint\n",
					     port);
		pcie->pwrctrl_powered = true;
	}
	if (port == 3) {
		linksts = readl(pcie->base_port[port] + H9P_PORT_LINKSTS);
		if (pcie->hw->j172_bridge_quirk &&
		    (linksts & H9P_PORT_LINKSTS_LINK_PRESENT)) {
			ret = -ETIMEDOUT;
			goto disable_port;
		}
		dev_dbg(dev, "port 3: linksts %#x before training\n", linksts);
	}
	if (port != 3)
		apple_h9p_restore_bridge_header(config, bridge_header);

	ret = gpiod_direction_output(pcie->perst[port], 0);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to deassert port %u PERST#\n", port);

	if (pcie->hardware_trained_phy_ports & BIT(port)) {
		h9p_rmww(config + cap + PCI_EXP_LNKCTL2,
			 PCI_EXP_LNKCTL2_TLS, H9P_LINK_SPEED_2_5GT);
		h9p_rmw(pcie->base_phy + H9P_PHY_PORTMASK, 0, BIT(phy_lane));
		apple_h9p_program_phy_port(pcie, port);
	}

	h9p_rmw(pcie->base_port[port] + H9P_PORT_LTSSMCTL, 0,
		H9P_PORT_LTSSM_ENABLE);
	/*
	 * The XMM7360 baseband on port 3 takes ~1 s to bring up its PCIe
	 * block after sw_sdn is released, longer than 500 ms.
	 */
	ret = apple_h9p_wait_link(pcie, port,
				  port == 3 ? 2000000 : 500000, &linksts);
	if (ret) {
		dev_warn(dev,
			 "port %u link did not reach L0 (linksts=%#x)\n",
			 port, linksts);
		*result = APPLE_H9P_PORT_LINK_FAILED;
	} else {
		writel(H9P_PORT_IRQMASK_LINK_UP,
		       pcie->base_port[port] + H9P_PORT_IRQMASK);
	}

	return 0;

disable_port:
	if (port == 3)
		apple_h9p_disable_port_irq(pcie, port);
	dev_warn(dev,
		 "disabling port %u after setup failed: %d (linksts=%#x)\n",
		 port, ret, linksts);
	*result = APPLE_H9P_PORT_DISABLED;
	return 0;
}

/*
 * System sleep on T8010. iOS's port take-down was decoded on S8003 only: it
 * asserts PERST#, waits perst-to-refclk-delay-us and clears the port's
 * reference clock and enable bits in the root complex. The per-port root
 * complex registers have the same layout here, and these are the bits
 * apple_h9p_enable_rc_port() sets, so the same is done. PME_Turn_Off is left
 * out: the request register of this SoC's port block isn't known, and iOS
 * goes on without the acknowledge anyway.
 */
static void apple_t8010_port_down(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	void __iomem *pb = pcie->base_port[port];
	void __iomem *rc = pcie->base_rc;

	/* A port that only has its PHY lane prepared has no port block here */
	if (pb) {
		if (pcie->hw->port3_link_events && port == 3)
			apple_h9p_disable_port_irq(pcie, port);
		writel(H9P_PORT_IRQMASK_ALL, pb + H9P_PORT_IRQMASK);
		gpiod_direction_output(pcie->perst[port], 1);
		h9p_rmw(pb + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE, 0);
		readl(pb + H9P_PORT_LTSSMCTL);
		fsleep(H9P_PERST_TO_REFCLK_US);
	}

	h9p_rmw(rc + H9P_RC_PORT_CTL1(port), 1, 0);
	h9p_rmw(rc + H9P_RC_PORT_CTL0(port), 1, 0);
}

/*
 * Resume with the SoC's port bring-up of the probe, once. The probe's retry
 * power cycles the endpoint, which can't be done with interrupts off.
 */
static int apple_h9p_resume_port(struct apple_h9p_pcie *pcie,
				 unsigned int port)
{
	enum apple_h9p_port_result result;
	int ret;

	ret = pcie->hw->setup_port(pcie, port, &result);
	if (ret)
		return ret;

	return result == APPLE_H9P_PORT_READY ? 0 : -ENOLINK;
}

/*
 * A port that didn't come up on resume: power cycle its endpoint and bring
 * the port up again, as the probe retries a port whose link failed.
 */
static int apple_h9p_recover_port(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	int ret;

	ret = gpiod_direction_output(pcie->perst[port], 1);
	if (ret)
		return ret;

	if (pcie->port_nodes[port]) {
		if (pcie->pwrctrl_powered) {
			pci_pwrctrl_power_off_port(pcie->port_nodes[port]);
			msleep(100);
		}

		ret = pci_pwrctrl_power_on_port(pcie->port_nodes[port]);
		if (ret)
			return ret;
	} else {
		if (pcie->pwrctrl_powered) {
			pci_pwrctrl_power_off_devices(pcie->dev);
			pcie->pwrctrl_powered = false;
			msleep(100);
		}

		ret = pci_pwrctrl_power_on_devices(pcie->dev);
		if (ret)
			return ret;
		pcie->pwrctrl_powered = true;
	}

	return apple_h9p_resume_port(pcie, port);
}

static void apple_t8011_pcie_power_off(void *data)
{
	struct apple_h9p_pcie *pcie = data;
	unsigned int port;

	for (port = 1; port < pcie->num_ports; port++) {
		if (!(pcie->enabled_ports & BIT(port)))
			continue;
		h9p_rmw(pcie->base_port[port] + H9P_PORT_LTSSMCTL,
			H9P_PORT_LTSSM_ENABLE, 0);
		readl(pcie->base_port[port] + H9P_PORT_LTSSMCTL);
		if (gpiod_direction_output(pcie->perst[port], 1))
			dev_warn(pcie->dev, "failed to assert port %u PERST#\n",
				 port);
	}
	if (pcie->pwrctrl_powered) {
		pci_pwrctrl_power_off_devices(pcie->dev);
		pcie->pwrctrl_powered = false;
	}
}

static void apple_t8011_storage_disable(void *data)
{
	struct apple_h9p_pcie *pcie = data;

	h9p_rmw(pcie->base_port[0] + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE, 0);
	if (gpiod_direction_output(pcie->perst[0], 1))
		dev_warn(pcie->dev, "failed to assert storage PERST#\n");
	apple_t8011_set_nvme_mode(pcie, false);
}

/*
 * One root port: AppleT8011PCIePort's sequence. Port 0 is the ANS storage
 * port on this SoC; it runs in NVMe mode and trains for 8 GT/s. The other
 * ports train at the speed the device tree gives (2.5 GT/s by default).
 */
static int apple_t8011_setup_port(struct apple_h9p_pcie *pcie, unsigned int port,
				  enum apple_h9p_port_result *result)
{
	struct device *dev = pcie->dev;
	bool storage = !port;
	void __iomem *config;
	void __iomem *base;
	u32 linksts, speed;
	u64 cap;
	int ret;

	*result = APPLE_H9P_PORT_DISABLED;
	config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	base = pcie->base_port[port];
	speed = storage ? H9P_LINK_SPEED_8GT :
		(pcie->max_link_speed[port] ?: H9P_LINK_SPEED_2_5GT);

	ret = gpiod_direction_output(pcie->perst[port], 1);
	if (ret)
		return ret;
	usleep_range(100, 200);

	if (storage)
		apple_t8011_set_nvme_mode(pcie, true);
	ret = apple_t8011_enable_rc_port(pcie, port, false, false, 100);
	if (ret) {
		if (storage)
			apple_t8011_set_nvme_mode(pcie, false);
		goto disable_port;
	}
	if (storage && !(pcie->t8011_teardown & BIT(0))) {
		ret = devm_add_action_or_reset(dev, apple_t8011_storage_disable,
					       pcie);
		if (ret)
			return ret;
		pcie->t8011_teardown |= BIT(0);
	}

	if (pcie->manual_dart[port]) {
		ret = apple_dart_reload_configuration(pcie->manual_dart[port],
						      pcie->manual_dart_sid[port]);
		if (ret)
			return ret;
	}

	cap = apple_h9p_read_pci_cap(pcie, port << 3, PCI_CAP_ID_EXP);
	if (!cap) {
		ret = -ENODEV;
		goto disable_port;
	}
	pcie->pcie_cap[port] = cap;
	h9p_rmww(config + cap + PCI_EXP_LNKCTL2, PCI_EXP_LNKCTL2_TLS, speed);
	apple_h9p_apply_tunables(config, t8011_config_tunables,
				 ARRAY_SIZE(t8011_config_tunables));
	apple_h9p_apply_tunables(base, t8011_port_tunables,
				 ARRAY_SIZE(t8011_port_tunables));
	if (storage)
		apple_h9p_apply_tunables(base, t8011_storage_port_tunables,
					 ARRAY_SIZE(t8011_storage_port_tunables));

	/* AppleT8011PCIePort's overrides after the parent port setup. */
	h9p_rmw(config + 0x8e0, 0, BIT(0));
	h9p_rmw(config + 0x80c, 0, BIT(17));
	h9p_rmw(config + 0x890, 0, BIT(9) | BIT(12));

	writel(H9P_PORT_IRQMASK_PRE_LINK, base + H9P_PORT_IRQMASK);
	writel(H9P_PORT_IRQSTAT_PRE_LINK, base + H9P_PORT_IRQSTAT);
	h9p_rmw(base + H9P_PORT_ENABLE, 0, H9P_PORT_ENABLE_APPLE);
	writel(apple_h9p_msi_control(pcie, port), base + H9P_PORT_MSICTL);
	writel(apple_h9p_msi_vector_base(pcie, port), base + H9P_PORT_MSIVECBASE);
	writel(H9P_PORT_IRQMASK_LINK_UP, base + H9P_PORT_IRQMASK);

	if ((pcie->deferred_power_ports & BIT(port)) && !pcie->pwrctrl_powered) {
		ret = pci_pwrctrl_power_on_devices(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to power port %u endpoint\n",
					     port);
		pcie->pwrctrl_powered = true;
	}
	if (!storage && !(pcie->t8011_teardown & BIT(1))) {
		ret = devm_add_action_or_reset(dev, apple_t8011_pcie_power_off,
					       pcie);
		if (ret)
			return ret;
		pcie->t8011_teardown |= BIT(1);
	}

	ret = gpiod_direction_output(pcie->perst[port], 0);
	if (ret)
		return ret;

	h9p_rmw(base + H9P_PORT_LTSSMCTL, 0, H9P_PORT_LTSSM_ENABLE);
	ret = apple_h9p_wait_link(pcie, port, 500000, &linksts);
	if (ret) {
		dev_warn(dev, "port %u link did not reach L0 (linksts=%#x)\n",
			 port, linksts);
		*result = APPLE_H9P_PORT_LINK_FAILED;
		return 0;
	}

	*result = APPLE_H9P_PORT_READY;
	return 0;

disable_port:
	dev_warn(dev, "disabling port %u after setup failed: %d\n", port, ret);
	return 0;
}

/*
 * The root ports share the PHY that apple_t8011_setup_common() starts, and
 * each port's DART reloads its configuration during port setup: wait for
 * every DART an enabled port names before touching the hardware.
 */
static int apple_t8011_pcie_parse(struct apple_h9p_pcie *pcie)
{
	struct platform_device *dart_pdev;
	unsigned int port;
	bool bound;

	for (port = 0; port < pcie->num_ports; port++) {
		if (!(pcie->enabled_ports & BIT(port)) || !pcie->manual_dart[port])
			continue;
		dart_pdev = of_find_device_by_node(pcie->manual_dart[port]);
		if (!dart_pdev)
			return -EPROBE_DEFER;
		bound = device_is_bound(&dart_pdev->dev);
		platform_device_put(dart_pdev);
		if (!bound)
			return -EPROBE_DEFER;
	}

	return 0;
}

static int apple_t8010_setup_common(struct apple_h9p_pcie *pcie)
{
	int ret;

	writel(H9P_RC_COMMON_CTL_INIT,
	       pcie->base_rc + H9P_RC_COMMON_CTL0);
	h9p_rmw(pcie->base_rc + H9P_RC_PORT_CTL1(0), 0,
		H9P_RC_COMMON_CTL_ENABLE);

	ret = apple_h9p_wait(pcie->base_rc + H9P_RC_COMMON_STAT,
			     H9P_RC_COMMON_STAT_INIT_DONE,
			     H9P_RC_COMMON_STAT_INIT_DONE,
			     H9P_RC_COMMON_STAT_INIT_DONE, 250000);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "global PHY init timeout\n");

	ret = apple_h9p_wait(pcie->base_rc + H9P_RC_COMMON_STAT,
			     H9P_RC_COMMON_STAT_READY,
			     H9P_RC_COMMON_STAT_READY,
			     H9P_RC_COMMON_STAT_READY, 250000);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "global PHY ready timeout\n");

	writel(H9P_RC_COMMON_CTL_ENABLE,
	       pcie->base_rc + H9P_RC_COMMON_CTL3);
	apple_h9p_apply_tunables(pcie->base_rc, h9p_rc_common_tunables,
				 ARRAY_SIZE(h9p_rc_common_tunables));
	writel(H9P_RC_COMMON_CTL_ENABLE,
	       pcie->base_rc + H9P_RC_COMMON_CTL1);
	usleep_range(5000, 10000);
	writel(H9P_RC_COMMON_CTL_ENABLE,
	       pcie->base_rc + H9P_RC_COMMON_CTL2);
	usleep_range(500, 1000);

	return 0;
}

/* Keep disabled port register windows untouched, including storage port 0. */
static void apple_t8011_apply_common_tunables(struct apple_h9p_pcie *pcie)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t8011_rc_common_tunables); i++) {
		const struct apple_h9p_tunable *t = &t8011_rc_common_tunables[i];

		if (t->offset >= 0x100 &&
		    t->offset < 0x100 + H9P_MAX_PORTS * H9P_RC_PORT_STRIDE) {
			unsigned int port = (t->offset - 0x100) / H9P_RC_PORT_STRIDE;

			if (!(pcie->enabled_ports & BIT(port)))
				continue;
		}
		apple_h9p_apply_tunables(pcie->base_rc, t, 1);
	}
}

/* T8011 common initialization: six independent x1 lanes. */
static int apple_t8011_setup_common(struct apple_h9p_pcie *pcie)
{
	int ret;

	/* Other lane configurations are not known on this SoC. */
	if (pcie->lane_cfg)
		return -EOPNOTSUPP;

	writel(H9P_RC_COMMON_CTL_INIT, pcie->base_rc + H9P_RC_COMMON_CTL0);
	apple_h9p_apply_tunables(pcie->base_phy, t8011_phy_tunables,
				 ARRAY_SIZE(t8011_phy_tunables));
	writel(H9P_RC_COMMON_CTL_ENABLE,
	       pcie->base_rc + H9P_RC_COMMON_CTL3);

	ret = apple_h9p_wait(pcie->base_rc + T8011_RC_COMMON_STAT,
			     BIT(0), BIT(0), BIT(0), 250000);
	if (ret) {
		dev_err(pcie->dev, "common PHY initialization wait failed: %d (RC[%#x]=%#x)\n",
			ret, T8011_RC_COMMON_STAT,
			readl(pcie->base_rc + T8011_RC_COMMON_STAT));
		return ret;
	}

	h9p_rmw(pcie->base_rc + 0x30, BIT(0), 0);
	apple_t8011_apply_common_tunables(pcie);
	return 0;
}

/*
 * AppleT8015PCIe's initCommon: the lane configuration and the PHY tunables
 * first, then the port-complex enable, then the common tunables. The D221
 * ADT's lane-cfg is 0, so only the INIT bit is written.
 */
static int apple_t8015_setup_common(struct apple_h9p_pcie *pcie)
{
	int ret;

	writel(H9P_RC_COMMON_CTL_INIT, pcie->base_rc + T8015_RC_COMMON_CTL0);

	apple_h9p_apply_tunable_set(pcie->base_phy, &pcie->hw->phy_tunables);

	writel(H9P_RC_COMMON_CTL_ENABLE, pcie->base_rc + T8015_RC_COMMON_CTL3);

	ret = apple_h9p_wait(pcie->base_rc + T8015_RC_COMMON_STAT,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_READY_TIMEOUT_US);
	if (ret)
		return dev_err_probe(pcie->dev, ret,
				     "global PHY ready timeout\n");

	h9p_rmw(pcie->base_phy_ip + T8015_PHY_IP_PIPE_CTL0, 0,
		T8015_PHY_IP_PIPE_CTL0_CLK);
	usleep_range(100, 200);
	h9p_rmw(pcie->base_phy_ip + T8015_PHY_IP_PIPE_CTL1, 0,
		T8015_PHY_IP_PIPE_CTL1_CLK);

	apple_h9p_apply_tunable_set(pcie->base_rc,
				    &pcie->hw->common_tunables);

	h9p_rmw(pcie->base_rc + T8015_RC_COMMON_CTL_30, BIT(0), 0);

	return 0;
}

/*
 * AppleT8015PCIe::enablePortHardware up to the pipe clock. Unlike T8010 the
 * REFCLK bit is cleared before the port is enabled, and the port's status
 * block has to drain before the enable bit is set.
 *
 * iOS also honours the muxed-auxclk-auto-dis and appclk-auto-dis ADT
 * properties here; D221 has neither, which is the path taken.
 */
static int apple_t8015_enable_rc_port(struct apple_h9p_pcie *pcie,
				      unsigned int port)
{
	void __iomem *rc = pcie->base_rc;
	int ret;

	h9p_rmw(rc + T8015_RC_PORT_CTL3(port), T8015_RC_PORT_CTL3_ENABLE, 0);
	h9p_rmw(rc + T8015_RC_PORT_CTL1(port), 0, T8015_RC_PORT_CTL1_ENABLE);

	ret = apple_h9p_wait(rc + T8015_RC_COMMON_STAT,
			     T8015_RC_COMMON_STAT_INIT_DONE,
			     T8015_RC_COMMON_STAT_INIT_DONE,
			     T8015_RC_COMMON_STAT_INIT_DONE,
			     T8015_READY_TIMEOUT_US);
	if (ret)
		return ret;

	usleep_range(100, 200);

	h9p_rmw(rc + T8015_RC_PORT_CTL0(port), T8015_RC_PORT_CTL0_REFCLK, 0);
	h9p_rmw(rc + T8015_RC_PORT_CTL2(port), T8015_RC_PORT_CTL2_PIPE_RESET, 0);

	ret = apple_h9p_wait(rc + T8015_RC_PORT_STAT(port),
			     T8015_RC_PORT_STAT_BUSY, 0, 0,
			     T8015_READY_TIMEOUT_US);
	if (ret)
		return ret;

	ret = apple_h9p_wait(rc + T8015_RC_COMMON_STAT,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_RC_COMMON_STAT_READY,
			     T8015_READY_TIMEOUT_US);
	if (ret)
		return ret;

	h9p_rmw(rc + T8015_RC_PORT_CTL0(port), 0, T8015_RC_PORT_CTL0_ENABLE);
	usleep_range(T8015_REFCLK_TO_PERST_US, T8015_REFCLK_TO_PERST_US + 100);
	h9p_rmw(rc + T8015_RC_PORT_CTL3(port), 0, T8015_RC_PORT_CTL3_ENABLE);

	ret = apple_h9p_wait(pcie->base_port[port] + H9P_PORT_LINKSTS,
			     T8015_PORT_PIPE_CLK, T8015_PORT_PIPE_CLK,
			     T8015_PORT_PIPE_CLK, T8015_READY_TIMEOUT_US);
	if (ret)
		return ret;

	h9p_rmw(rc + T8015_RC_PORT_CTL1(port),
		T8015_RC_PORT_CTL1_REFCLK_NOGATE, 0);

	return 0;
}

/*
 * iOS retrains a link that came up below the port's maximum-link-speed with
 * the DWC direct-speed-change bit, then waits up to 100 ms for it.
 */
static void apple_t8015_retrain_link(struct apple_h9p_pcie *pcie,
				     unsigned int port, u64 cap)
{
	void __iomem *config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	u32 target = pcie->max_link_speed[port] ?:
		pcie->hw->default_link_speed;
	ktime_t timeout = ktime_add_us(ktime_get(),
				       T8015_LINK_RETRAIN_TIMEOUT_US);
	u16 lnksta;

	if (!cap)
		return;

	lnksta = readw(config + cap + PCI_EXP_LNKSTA);
	if (FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta) >= target)
		return;

	h9p_rmw(config + T8015_DWC_GEN2_CTL, 0, T8015_DWC_GEN2_CTL_RETRAIN);

	do {
		lnksta = readw(config + cap + PCI_EXP_LNKSTA);
		if (FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta) >= target)
			return;
		usleep_range(1000, 2000);
	} while (ktime_before(ktime_get(), timeout));

	dev_warn(pcie->dev, "port %u trained at %u, target %u\n", port,
		 (u32)FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta), target);
}

static int apple_t8015_setup_port(struct apple_h9p_pcie *pcie, unsigned int port,
				  enum apple_h9p_port_result *result)
{
	struct device *dev = pcie->dev;
	void __iomem *config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	void __iomem *base = pcie->base_port[port];
	u32 speed, linksts;
	u64 cap;
	int ret;

	*result = APPLE_H9P_PORT_READY;
	if (apple_h9p_link_up(pcie, port))
		return 0;

	if (pcie->inherited_perst_pending & BIT(port)) {
		pcie->inherited_perst_pending &= ~BIT(port);
	} else {
		ret = gpiod_direction_output(pcie->perst[port], 1);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to assert port %u PERST#\n",
					     port);
		usleep_range(250, 1000);
	}

	ret = apple_t8015_enable_rc_port(pcie, port);
	if (ret)
		return dev_err_probe(dev, ret, "port %u init timeout\n", port);

	if (pcie->manual_dart[port]) {
		ret = apple_dart_reload_configuration(pcie->manual_dart[port],
						      pcie->manual_dart_sid[port]);
		/*
		 * -EBUSY: a device is attached to the stream, so this isn't
		 * the probe. Its translation is rebuilt by the DART driver's
		 * resume, or by the next attach.
		 */
		if (ret == -EBUSY)
			ret = 0;
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to reload port %u DART\n",
					     port);
	}

	apple_h9p_apply_tunable_set(base, &pcie->hw->port_tunables);

	cap = apple_h9p_read_pci_cap(pcie, port << 3, PCI_CAP_ID_EXP);
	if (!cap) {
		linksts = readl(base + H9P_PORT_LINKSTS);
		ret = -ENODEV;
		goto disable_port;
	}
	pcie->pcie_cap[port] = cap;

	apple_h9p_apply_tunable_set(config, &pcie->hw->config_tunables);

	/* The target speed is LNKCTL2's, limited to what the slot advertises. */
	speed = pcie->max_link_speed[port] ?: pcie->hw->default_link_speed;
	if (readl(config + cap + PCI_EXP_LNKCAP2) & BIT(speed))
		h9p_rmww(config + cap + PCI_EXP_LNKCTL2,
			 PCI_EXP_LNKCTL2_TLS, speed);
	else
		dev_warn(dev, "port %u does not advertise speed %u\n",
			 port, speed);

	/* Every port is a single lane; port 3 also needs its own lane setup. */
	h9p_rmw(config + T8015_DWC_LINK_CTL, 0, T8015_DWC_LINK_CTL_X1);
	h9p_rmw(config + T8015_DWC_GEN2_CTL, 0, T8015_DWC_GEN2_CTL_X1);
	if (port == 3) {
		h9p_rmw(config + T8015_DWC_PORT3_CTL, 0,
			T8015_DWC_PORT3_CTL_SET);
		writel(T8015_DWC_PORT3_X1_VALUE,
		       config + T8015_DWC_PORT3_X1);
		h9p_rmw(config + T8015_DWC_PORT3_CTL,
			T8015_DWC_PORT3_CTL_SET, 0);
	}

	writel(T8015_RC_PORT_LSCNT_ENABLE,
	       pcie->base_rc + T8015_RC_PORT_LSCNT(port));

	if (port == 3) {
		apple_h9p_arm_port_irq(pcie, port);
	} else {
		writel(H9P_PORT_IRQMASK_PRE_LINK, base + H9P_PORT_IRQMASK);
		writel(H9P_PORT_IRQSTAT_PRE_LINK, base + H9P_PORT_IRQSTAT);
	}

	h9p_rmw(base + H9P_PORT_ENABLE, 0, H9P_PORT_ENABLE_APPLE);
	writel(apple_h9p_msi_control(pcie, port), base + H9P_PORT_MSICTL);
	writel(apple_h9p_msi_vector_base(pcie, port),
	       base + H9P_PORT_MSIVECBASE);

	ret = gpiod_direction_output(pcie->perst[port], 0);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to deassert port %u PERST#\n",
				     port);

	h9p_rmw(base + H9P_PORT_LTSSMCTL, 0, H9P_PORT_LTSSM_ENABLE);
	ret = apple_h9p_wait_link(pcie, port, 500000, &linksts);
	if (ret) {
		dev_warn(dev,
			 "port %u link did not reach L0 (linksts=%#x)\n",
			 port, linksts);
		*result = APPLE_H9P_PORT_LINK_FAILED;
	} else {
		writel(H9P_PORT_IRQMASK_LINK_UP, base + H9P_PORT_IRQMASK);
		apple_t8015_retrain_link(pcie, port, cap);
	}

	return 0;

disable_port:
	if (port == 3)
		apple_h9p_disable_port_irq(pcie, port);
	dev_warn(dev,
		 "disabling port %u after setup failed: %d (linksts=%#x)\n",
		 port, ret, linksts);
	*result = APPLE_H9P_PORT_DISABLED;
	return 0;
}

/*
 * System sleep on T8015: assert PERST#, stop LTSSM, and reverse
 * apple_t8015_enable_rc_port() so the port REFCLK and RC hardware go down
 * over s2idle instead of keeping the Wi-Fi link and endpoint powered.
 */
static void apple_t8015_port_down(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	void __iomem *pb = pcie->base_port[port];
	void __iomem *rc = pcie->base_rc;

	if (pb) {
		if (port == 3)
			apple_h9p_disable_port_irq(pcie, port);
		writel(H9P_PORT_IRQMASK_ALL, pb + H9P_PORT_IRQMASK);
		gpiod_direction_output(pcie->perst[port], 1);
		h9p_rmw(pb + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE, 0);
		readl(pb + H9P_PORT_LTSSMCTL);
		fsleep(H9P_PERST_TO_REFCLK_US);
	}

	h9p_rmw(rc + T8015_RC_PORT_CTL3(port), T8015_RC_PORT_CTL3_ENABLE, 0);
	h9p_rmw(rc + T8015_RC_PORT_CTL0(port), T8015_RC_PORT_CTL0_ENABLE, 0);
	h9p_rmw(rc + T8015_RC_PORT_CTL2(port), 0, T8015_RC_PORT_CTL2_PIPE_RESET);
	h9p_rmw(rc + T8015_RC_PORT_CTL0(port), 0, T8015_RC_PORT_CTL0_REFCLK);
	h9p_rmw(rc + T8015_RC_PORT_CTL1(port), T8015_RC_PORT_CTL1_ENABLE, 0);
}

/* Read-modify-write every entry, as iOS does, even when it already matches. */
static void apple_t7000_write_tunables(void __iomem *base,
				       const struct apple_h9p_tunable *tunables,
				       unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		void __iomem *addr = base + tunables[i].offset;

		h9p_writel_flush((readl(addr) & ~tunables[i].mask) |
				 tunables[i].value, addr);
	}
}

static void apple_t7000_enable_rc_port(struct apple_h9p_pcie *pcie,
				       unsigned int port)
{
	void __iomem *rc = pcie->base_rc;

	h9p_rmw(rc + T7000_RC_PORT_LINK_EN(port), T7000_RC_PORT_LINK_EN_BIT, 0);
	h9p_rmw(rc + T7000_RC_PORT_RESET(port), 0, T7000_RC_PORT_RESET_ASSERT);
	usleep_range(10, 20);
	h9p_rmw(rc + T7000_RC_PORT_CTL_10C(port), T7000_RC_PORT_CTL_10C_BIT0, 0);
	h9p_rmw(rc + T7000_RC_PORT_REFCLK(port), 0, T7000_RC_PORT_REFCLK_EN);
	h9p_rmw(rc + T7000_RC_PORT_REFCLK(port), 0,
		T7000_RC_PORT_REFCLK_AUXCLK_AUTO_DIS);
	/* iOS waits t-refclk-to-perst (100 us) after enabling the refclk. */
	usleep_range(100, 200);
	h9p_rmw(rc + T7000_RC_PORT_LINK_EN(port), 0, T7000_RC_PORT_LINK_EN_BIT);
	h9p_rmw(rc + T7000_RC_PORT_RESET(port), T7000_RC_PORT_RESET_BIT8, 0);
	writel(T7000_RC_PORT_LINK_CTL_INIT, rc + T7000_RC_PORT_LINK_CTL(port));
	/* enableGated() repeats the last _enablePortHardware() write. */
	writel(T7000_RC_PORT_LINK_CTL_INIT, rc + T7000_RC_PORT_LINK_CTL(port));
}

static int apple_t7000_setup_port(struct apple_h9p_pcie *pcie, unsigned int port,
				  enum apple_h9p_port_result *result)
{
	struct device *dev = pcie->dev;
	void __iomem *config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	void __iomem *base = pcie->base_port[port];
	u32 speed, dbi;
	u16 lnksta;
	u64 cap;
	int ret;

	*result = APPLE_H9P_PORT_READY;

	ret = gpiod_direction_output(pcie->perst[port], 1);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to assert port %u PERST#\n", port);

	apple_t7000_enable_rc_port(pcie, port);

	/* iOS applies the port's maximum-link-speed to Link Control 2. */
	cap = apple_h9p_read_pci_cap(pcie, port << 3, PCI_CAP_ID_EXP);
	if (cap) {
		pcie->pcie_cap[port] = cap;
		speed = pcie->max_link_speed[port] ?:
			pcie->hw->default_link_speed;
		if (readl(config + cap + PCI_EXP_LNKCAP2) & BIT(speed))
			h9p_rmww(config + cap + PCI_EXP_LNKCTL2,
				 PCI_EXP_LNKCTL2_TLS, speed);
	}

	dbi = readl(config + T7000_CFG_DBI_RO_WR);
	writel(dbi | T7000_CFG_DBI_RO_WR_EN, config + T7000_CFG_DBI_RO_WR);
	apple_t7000_write_tunables(config, t7000_dbi_overrides,
				   ARRAY_SIZE(t7000_dbi_overrides));
	h9p_writel_flush(dbi, config + T7000_CFG_DBI_RO_WR);

	apple_t7000_write_tunables(base, t7000_port_tunables,
				   ARRAY_SIZE(t7000_port_tunables));

	/* enableGated()'s tail: port events, then the port's MSI slice. */
	h9p_writel_flush(0, base + T7000_PORT_CTL_114);
	h9p_writel_flush(T7000_PORT_IRQMASK_INIT, base + H9P_PORT_IRQMASK);
	h9p_writel_flush(T7000_PORT_IRQSTAT_INIT, base + H9P_PORT_IRQSTAT);
	/* MSI enable with 2^3 vectors. */
	h9p_writel_flush(apple_h9p_msi_control(pcie, port), base + H9P_PORT_MSICTL);
	h9p_writel_flush(apple_h9p_msi_vector_base(pcie, port),
			 base + H9P_PORT_MSIVECBASE);

	ret = gpiod_direction_output(pcie->perst[port], 0);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to deassert port %u PERST#\n", port);
	msleep(PCIE_RESET_CONFIG_WAIT_MS);

	h9p_rmw(base + H9P_PORT_LTSSMCTL, 0, H9P_PORT_LTSSM_ENABLE);

	/*
	 * The port window has no decoded link-state register, so wait for the
	 * root port's Data Link Layer Link Active bit. If the port cannot
	 * report it, leave the result to enumeration.
	 */
	if (!cap ||
	    !(readl(config + cap + PCI_EXP_LNKCAP) & PCI_EXP_LNKCAP_DLLLARC))
		return 0;

	ret = readw_poll_timeout(config + cap + PCI_EXP_LNKSTA, lnksta,
				 lnksta & PCI_EXP_LNKSTA_DLLLA,
				 T7000_LINK_ACTIVE_POLL_US,
				 T7000_LINK_ACTIVE_TIMEOUT_US);
	if (ret) {
		dev_warn(dev, "port %u link did not become active (lnksta=%#x)\n",
			 port, lnksta);
		*result = APPLE_H9P_PORT_LINK_FAILED;
	}

	return 0;
}

/*
 * System sleep on T7000. iOS's take-down wasn't decoded for this SoC; this
 * takes back what apple_t7000_enable_rc_port() enabled, in the order iOS uses
 * on S8003: PERST#, the link, then the port's reference clock. The delay is
 * the perst-to-refclk-delay-us of the S8003 and T8010 device trees; the
 * T7000 one wasn't read. The bring-up starts from this state: it clears the
 * link enable and asserts the port's reset itself.
 */
static void apple_t7000_port_down(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	void __iomem *pb = pcie->base_port[port];
	void __iomem *rc = pcie->base_rc;

	gpiod_direction_output(pcie->perst[port], 1);
	h9p_rmw(pb + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE, 0);
	readl(pb + H9P_PORT_LTSSMCTL);
	fsleep(H9P_PERST_TO_REFCLK_US);
	h9p_rmw(rc + T7000_RC_PORT_LINK_EN(port), T7000_RC_PORT_LINK_EN_BIT, 0);
	h9p_rmw(rc + T7000_RC_PORT_REFCLK(port), T7000_RC_PORT_REFCLK_EN, 0);
}

static u32 apple_s8003_lanes(struct apple_h9p_pcie *pcie, unsigned int port)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;
	unsigned int width = 1;

	if (port == 0 ||
	    (port == 2 && pcie->lane_cfg == S8003_RC_LANE_CFG_X2_X1_X2))
		width = 2;

	return GENMASK(width - 1, 0) << regs->lane_start[port];
}

/*
 * S8001 (A9X) has six ports in lane configuration 1 (x2, unused, x1, x1, x1,
 * x1): port 0 uses lanes 0-1 (making port 1 unusable) and ports 2-5 use lanes
 * 2-5. Other lane configurations are not described yet.
 */
static int apple_s8001_parse(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	struct device_node *np;
	u32 reg, port, lanes;
	int ret;

	pcie->lane_cfg = S8003_RC_LANE_CFG_X2_X1_X1_X1;

	for_each_child_of_node(dev->of_node, np) {
		if (!of_node_name_eq(np, "pci"))
			continue;

		ret = of_property_read_u32_index(np, "reg", 0, &reg);
		if (ret)
			goto err_put;
		port = reg >> 11;
		if (port >= pcie->num_ports) {
			ret = -EINVAL;
			goto err_put;
		}

		ret = of_property_read_u32(np, "num-lanes", &lanes);
		if (ret == -EINVAL)
			continue;
		if (ret)
			goto err_put;

		if (lanes != (port == 0 ? 2 : 1)) {
			ret = -EINVAL;
			goto err_put;
		}
	}

	if (pcie->enabled_ports & BIT(1))
		return dev_err_probe(dev, -EINVAL,
				     "port 1 is unusable with port 0 at x2\n");

	return 0;

err_put:
	dev_err_probe(dev, ret, "%pOF: invalid lane configuration\n", np);
	of_node_put(np);
	return ret;
}

/*
 * iOS (AppleS8003PCIe setLaneCfg) only accepts lane configurations 1 and 3:
 * port 0 is always x2, port 2 is x2 in configuration 3. Derive it from the
 * root ports' num-lanes, including ports that are disabled.
 */
static int apple_s8003_parse(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	struct device_node *np;
	u32 reg, port, lanes;
	int ret;

	pcie->lane_cfg = S8003_RC_LANE_CFG_X2_X1_X1_X1;

	for_each_child_of_node(dev->of_node, np) {
		if (!of_node_name_eq(np, "pci"))
			continue;

		ret = of_property_read_u32_index(np, "reg", 0, &reg);
		if (ret)
			goto err_put;
		port = reg >> 11;
		if (port >= H9P_NUM_PORTS) {
			ret = -EINVAL;
			goto err_put;
		}

		ret = of_property_read_u32(np, "num-lanes", &lanes);
		if (ret == -EINVAL)
			continue;
		if (ret)
			goto err_put;

		if (port == 2 && lanes == 2) {
			pcie->lane_cfg = S8003_RC_LANE_CFG_X2_X1_X2;
		} else if (lanes != (port == 0 ? 2 : 1)) {
			ret = -EINVAL;
			goto err_put;
		}
	}

	if (pcie->lane_cfg == S8003_RC_LANE_CFG_X2_X1_X2 &&
	    (pcie->enabled_ports & BIT(3)))
		return dev_err_probe(dev, -EINVAL,
				     "port 3 is unusable with port 2 at x2\n");

	return 0;

err_put:
	dev_err_probe(dev, ret, "%pOF: invalid lane configuration\n", np);
	of_node_put(np);
	return ret;
}

/* AppleS800xPCIe common init (initCommon) */
static int apple_s8003_setup_common(struct apple_h9p_pcie *pcie)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;
	int ret;

	writel(H9P_RC_COMMON_CTL_INIT | pcie->lane_cfg,
	       pcie->base_rc + S8003_RC_LANE_CFG);
	if (regs->pre_ready_set)
		h9p_rmw(pcie->base_rc + regs->pre_ready_set, 0, BIT(0));

	ret = apple_h9p_wait(pcie->base_rc + regs->stat,
			     S8003_RC_STAT_COMMON_READY,
			     S8003_RC_STAT_COMMON_READY,
			     S8003_RC_STAT_COMMON_READY, S8003_READY_TIMEOUT_US);
	if (ret)
		return dev_err_probe(pcie->dev, ret, "common init timeout\n");

	writel(1, pcie->base_rc + regs->common_done);

	/* iOS: apcie-phy-tunables, then apcie-common-tunables */
	apple_h9p_apply_tunable_set(pcie->base_phy, &pcie->hw->phy_tunables);
	apple_h9p_apply_tunable_set(pcie->base_rc,
				    &pcie->hw->common_tunables);
	return 0;
}

/* NVMe mode of the root complex, set before the storage port powers up */
static void apple_s8003_set_nvme_mode(struct apple_h9p_pcie *pcie)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;

	writel(regs->nvme_mode0_val, pcie->base_rc + S8003_RC_NVME_MODE0);
	usleep_range(100, 200);
	h9p_writel_flush(1, pcie->base_rc + regs->nvme_mode1_reg);
}

static inline u32 apple_s800x_port_pwr(const struct apple_s800x_regs *regs,
				       unsigned int port)
{
	return regs->port_pwr_base + port * H9P_RC_PORT_STRIDE;
}

static inline u32 apple_s800x_port_refclk(const struct apple_s800x_regs *regs,
					  unsigned int port)
{
	return regs->port_refclk_base + port * H9P_RC_PORT_STRIDE;
}

static inline u32 apple_s800x_port_ready(const struct apple_s800x_regs *regs,
					 unsigned int port)
{
	return regs->port_ready_base + port * H9P_RC_PORT_STRIDE;
}

/*
 * AppleS800xPCIePort::enablePortHardware: port power, root complex ready,
 * port enable and ready, release the port's reset, then the reference clock.
 * Nothing touches the port block before this succeeded.
 */
static int apple_s8003_port_power_on(struct apple_h9p_pcie *pcie,
				     unsigned int port)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;
	void __iomem *rc = pcie->base_rc;
	u32 val;
	int ret;

	h9p_rmw(rc + apple_s800x_port_refclk(regs, port),
		S8003_RC_PORT_REFCLK_ON, 0);
	/* Keep the reference clock running: no CLKREQ# gating */
	h9p_rmw(rc + apple_s800x_port_pwr(regs, port), 0,
		S8003_RC_PORT_PWR_ON | S8003_RC_PORT_PWR_REFCLK_NOGATE);
	ret = apple_h9p_wait(rc + regs->stat, S8003_RC_STAT_PORT_READY,
			     S8003_RC_STAT_PORT_READY, S8003_RC_STAT_PORT_READY,
			     S8003_READY_TIMEOUT_US);
	if (ret)
		return ret;
	fsleep(100);

	h9p_rmw(rc + S8003_RC_PORT_CTL(port), 0, S8003_RC_PORT_CTL_ENABLE);
	ret = readl_poll_timeout(rc + apple_s800x_port_ready(regs, port), val,
				 val & S8003_RC_PORT_READY_DONE, 10,
				 S8003_READY_TIMEOUT_US);
	if (ret)
		return ret;
	h9p_rmw(rc + S8003_RC_PORT_CTL(port), S8003_RC_PORT_CTL_RESET, 0);

	h9p_rmw(rc + apple_s800x_port_refclk(regs, port), 0,
		S8003_RC_PORT_REFCLK_ON);
	readl(rc + apple_s800x_port_refclk(regs, port));
	fsleep(S8003_REFCLK_TO_PERST_US);

	return 0;
}

/* iOS port power-down: reference clock off, then port power and enable */
static void apple_s8003_port_off(struct apple_h9p_pcie *pcie,
				 unsigned int port)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;
	void __iomem *rc = pcie->base_rc;

	h9p_rmw(rc + apple_s800x_port_refclk(regs, port),
		S8003_RC_PORT_REFCLK_ON, 0);
	fsleep(S8003_PERST_TO_REFCLK_US);
	h9p_rmw(rc + apple_s800x_port_pwr(regs, port), S8003_RC_PORT_PWR_ON, 0);
	h9p_rmw(rc + S8003_RC_PORT_CTL(port), S8003_RC_PORT_CTL_ENABLE, 0);
}

/* The port block may only be touched while the port is enabled and powered */
static bool apple_s8003_port_is_on(struct apple_h9p_pcie *pcie,
				   unsigned int port)
{
	const struct apple_s800x_regs *regs = pcie->hw->s800x;
	void __iomem *rc = pcie->base_rc;

	return (readl(rc + S8003_RC_PORT_CTL(port)) & S8003_RC_PORT_CTL_ENABLE) &&
	       (readl(rc + apple_s800x_port_pwr(regs, port)) &
		S8003_RC_PORT_PWR_ON);
}

/* Stop a link training state machine left running by the boot loader */
static int apple_s8003_port_stop(struct apple_h9p_pcie *pcie,
				 unsigned int port)
{
	void __iomem *pb = pcie->base_port[port];

	writel(H9P_PORT_IRQMASK_PRE_LINK, pb + H9P_PORT_IRQMASK);
	h9p_rmw(pb + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE, 0);
	readl(pb + H9P_PORT_LTSSMCTL);
	/* No PME_Turn_Off/L2 request may stay pending across the restart */
	h9p_writel_flush(0, pb + S8003_PORT_PMETO);
	writel(H9P_PORT_IRQSTAT_PRE_LINK, pb + H9P_PORT_IRQSTAT);

	return apple_h9p_wait(pb + H9P_PORT_LTSSMCTL, H9P_PORT_LTSSM_ENABLE,
			      0, 0, S8003_READY_TIMEOUT_US);
}

/*
 * The storage port: a full off/on cycle from whatever iBoot left behind (it
 * read the kernel over this link), with the root complex in NVMe mode before
 * the port powers up again.
 */
static int apple_s8003_power_cycle_port(struct apple_h9p_pcie *pcie,
					unsigned int port)
{
	void __iomem *rc = pcie->base_rc;
	int ret;

	if (apple_s8003_port_is_on(pcie, port)) {
		ret = apple_s8003_port_stop(pcie, port);
		if (ret)
			return ret;
	}

	apple_s8003_port_off(pcie, port);
	usleep_range(S8003_POWER_OFF_SETTLE_US, S8003_POWER_OFF_SETTLE_US + 1000);
	ret = apple_h9p_wait(rc + S8003_RC_PORT_CTL(port),
			     S8003_RC_PORT_CTL_ENABLE, 0, 0,
			     S8003_READY_TIMEOUT_US);
	if (ret)
		return ret;

	if (pcie->hw->nvme_mode_ports & BIT(port))
		apple_s8003_set_nvme_mode(pcie);

	ret = apple_s8003_port_power_on(pcie, port);
	if (ret)
		return ret;

	return apple_s8003_port_stop(pcie, port);
}

/*
 * The other ports (Wi-Fi): power the port, stop it, power it off, 1 ms, and
 * power it on again. This is the only sequence that has run on the Wi-Fi
 * port; whether the storage port's sequence works there as well is open.
 */
static int apple_s8003_restart_port(struct apple_h9p_pcie *pcie,
				    unsigned int port)
{
	int ret;

	if (pcie->hw->nvme_mode_ports & BIT(port))
		apple_s8003_set_nvme_mode(pcie);
	ret = apple_s8003_port_power_on(pcie, port);
	if (ret)
		return ret;
	apple_s8003_port_stop(pcie, port);
	apple_s8003_port_off(pcie, port);
	usleep_range(1000, 2000);

	if (pcie->hw->nvme_mode_ports & BIT(port))
		apple_s8003_set_nvme_mode(pcie);
	ret = apple_s8003_port_power_on(pcie, port);
	if (ret)
		return ret;
	apple_s8003_port_stop(pcie, port);

	return 0;
}

/* AppleS8003PCIe PHY lane init: per physical lane, speed dependent */
static void apple_s8003_program_phy_lanes(struct apple_h9p_pcie *pcie,
					  u32 lane_mask, u32 speed)
{
	void __iomem *pip = pcie->base_phy_ip;
	unsigned long lanes = lane_mask;
	unsigned int lane;

	h9p_rmw(pip + H9P_PHY_IP_EQ_COMMON0, 0, 0x4000);
	h9p_rmw(pip + H9P_PHY_IP_EQ_COMMON1, 0, 0x4000);
	h9p_rmw(pip + H9P_PHY_IP_EQ_TIME0, 0xfff, 100);
	h9p_rmw(pip + H9P_PHY_IP_EQ_TIME1, 0xfff, 25);

	for_each_set_bit(lane, &lanes, BITS_PER_LONG) {
		void __iomem *b = pip + lane * H9P_PHY_IP_PORT_STRIDE;

		h9p_rmw(b + H9P_PHY_IP_PORT_EQ_CTL, 0, 0x4000);
		writel(0, b + H9P_PHY_IP_PORT_IDLE);
		h9p_rmw(b + H9P_PHY_IP_PORT_EQ_PRESET, 0xfff, 0x600);
		writel(0x3105, b + H9P_PHY_IP_PORT_RX_CTL0);
		h9p_rmw(b + H9P_PHY_IP_PORT_RX_CTL1, 0xff, 0x9f);
		h9p_rmw(b + H9P_PHY_IP_PORT_RX_CTL2, 0xff, 0x01);
		if (speed == H9P_LINK_SPEED_5GT)
			writel(0x100, b + S8003_PHY_IP_PORT_GEN2_CTL);
		if (speed <= H9P_LINK_SPEED_5GT)
			h9p_rmw(b + H9P_PHY_IP_PORT_RX_CTL3, 0x1f, 0x0a);
		writel(169, b + H9P_PHY_IP_PORT_TIMER0);
		writel(169, b + H9P_PHY_IP_PORT_TIMER1);
		writel(333, b + H9P_PHY_IP_PORT_TIMER2);
		writel(333, b + H9P_PHY_IP_PORT_TIMER3);
		writel(0, b + H9P_PHY_IP_PORT_CLEAR0);
		writel(0, b + H9P_PHY_IP_PORT_CLEAR1);
		writel(0, b + H9P_PHY_IP_PORT_CLEAR2);
	}
}

static int apple_s8003_wait_link(struct apple_h9p_pcie *pcie,
				 unsigned int port, u32 *ltssm)
{
	void __iomem *pb = pcie->base_port[port];
	u32 val;
	int ret;

	ret = readl_poll_timeout(pb + S8003_PORT_LINKSTS, val,
				 val & S8003_PORT_LINKSTS_UP, 100,
				 S8003_LINK_UP_TIMEOUT_US);
	if (!ret)
		/* Link up is reported during the Gen2 recovery: wait for L0 */
		ret = readl_poll_timeout(pb + S8003_PORT_LINKCDMSTS, val,
					 FIELD_GET(S8003_PORT_LINKCDMSTS_LTSSM,
						   val) == S8003_LTSSM_L0,
					 100, S8003_L0_TIMEOUT_US);
	*ltssm = FIELD_GET(S8003_PORT_LINKCDMSTS_LTSSM,
			   readl(pb + S8003_PORT_LINKCDMSTS));
	if (!ret && !(readl(pb + S8003_PORT_LINKSTS) & S8003_PORT_LINKSTS_UP))
		ret = -ENOLINK;

	return ret;
}

/*
 * AppleEmbeddedPCIEPort::enableGated and AppleS800xPCIePort's link setup,
 * after the port is powered and stopped: link counters, speed limit, port
 * block setup and MSI, PERST# release after 100 ms with a stable reference
 * clock, PHY lanes, then link training.
 */
static int apple_s8003_start_link(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	void __iomem *config = pcie->base_config + port * H9P_CFG_PORT_STRIDE;
	void __iomem *pb = pcie->base_port[port];
	struct device *dev = pcie->dev;
	u32 lanes = apple_s8003_lanes(pcie, port);
	u32 speed = pcie->max_link_speed[port] ?: H9P_LINK_SPEED_2_5GT;
	u32 val, lnkcap2;
	u64 cap;
	int ret;

	writel(S8003_RC_PORT_LSCNT_ENABLE,
	       pcie->base_rc + S8003_RC_PORT_LSCNT(port));
	val = readl(pb + S8003_PORT_LINKPMGRSTS);
	if (val)
		writel(val, pb + S8003_PORT_LINKPMGRSTS);

	cap = apple_h9p_read_pci_cap(pcie, port << 3, PCI_CAP_ID_EXP);
	if (!cap)
		return -ENODEV;
	pcie->pcie_cap[port] = cap;

	/* iOS setMaximumLinkSpeed: the root port's target speed, within LNKCAP2 */
	lnkcap2 = FIELD_GET(PCI_EXP_LNKCAP2_SLS, readl(config + cap +
						      PCI_EXP_LNKCAP2));
	while (speed > H9P_LINK_SPEED_2_5GT && !(lnkcap2 & BIT(speed - 1)))
		speed--;
	h9p_rmww(config + cap + PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC |
		 PCI_EXP_LNKCTL_LD | PCI_EXP_LNKCTL_RL, 0);
	h9p_rmww(config + cap + PCI_EXP_LNKCTL2, PCI_EXP_LNKCTL2_TLS |
		 PCI_EXP_LNKCTL2_ENTER_COMP, speed);

	/* iOS: pcie-rc-tunables, then apcie-config-tunables */
	apple_h9p_apply_tunable_set(config, &pcie->hw->config_tunables);
	apple_h9p_apply_tunable_set(pb, &pcie->hw->port_tunables);

	writel(H9P_PORT_IRQMASK_PRE_LINK, pb + H9P_PORT_IRQMASK);
	writel(H9P_PORT_IRQSTAT_PRE_LINK, pb + H9P_PORT_IRQSTAT);
	h9p_rmw(pb + H9P_PORT_ENABLE, 0, H9P_PORT_ENABLE_APPLE);
	writel(apple_h9p_msi_control(pcie, port), pb + H9P_PORT_MSICTL);
	writel(apple_h9p_msi_vector_base(pcie, port), pb + H9P_PORT_MSIVECBASE);

	msleep(S8003_PERST_HOLD_MS);
	ret = gpiod_direction_output(pcie->perst[port], 0);
	if (ret)
		return ret;

	/*
	 * AppleS8003PCIe's lane init. The S8000 has no phy-ip window, and iOS
	 * neither waits for its lanes nor programs them: their setup comes
	 * with the apcie-phy-tunables of the common init.
	 */
	if (pcie->hw->has_phy_ip) {
		ret = apple_h9p_wait(pcie->base_phy + H9P_PHY_PORTMASK, lanes,
				     lanes, lanes, S8003_READY_TIMEOUT_US);
		if (ret) {
			dev_warn(dev, "port %u PHY lanes %#x not ready (%#x)\n",
				 port, lanes,
				 readl(pcie->base_phy + H9P_PHY_PORTMASK));
			return ret;
		}

		apple_s8003_program_phy_lanes(pcie, lanes, speed);
	}

	writel(H9P_PORT_IRQMASK_LINK_UP, pb + H9P_PORT_IRQMASK);
	h9p_rmw(pb + H9P_PORT_LTSSMCTL, 0, H9P_PORT_LTSSM_ENABLE);

	ret = apple_s8003_wait_link(pcie, port, &val);
	if (ret)
		dev_warn(dev, "port %u link did not reach L0 (LTSSM %#x)\n",
			 port, val);

	return ret;
}

/* Power the port up as validated for its kind, and train its link once */
static int apple_s8003_setup_port_once(struct apple_h9p_pcie *pcie,
				       unsigned int port)
{
	int ret;

	ret = gpiod_direction_output(pcie->perst[port], 1);
	if (ret)
		return ret;

	/*
	 * Deliberately per port: the storage port takes the full power cycle
	 * validated on it, the other ports the restart sequence that is the
	 * only one validated on the Wi-Fi port.
	 */
	if (pcie->hw->nvme_mode_ports & BIT(port))
		ret = apple_s8003_power_cycle_port(pcie, port);
	else
		ret = apple_s8003_restart_port(pcie, port);
	if (!ret)
		ret = apple_s8003_start_link(pcie, port);
	if (ret)
		gpiod_direction_output(pcie->perst[port], 1);

	return ret;
}

static int apple_s8003_setup_port_tries(struct apple_h9p_pcie *pcie,
					unsigned int port)
{
	unsigned int try;
	int ret;

	for (try = 0; try < S8003_PORT_LINK_TRIES; try++) {
		ret = apple_s8003_setup_port_once(pcie, port);
		if (ret != -ETIMEDOUT)
			break;
		if (try + 1 < S8003_PORT_LINK_TRIES)
			dev_warn(pcie->dev, "port %u: no link, retrying\n", port);
	}

	return ret;
}

/*
 * The storage port: if its link doesn't come up, take the port down
 * completely, hold it off for 100 ms and run the full bring-up once more.
 */
static int apple_s8003_setup_storage_port(struct apple_h9p_pcie *pcie,
					  unsigned int port)
{
	void __iomem *rc = pcie->base_rc;
	int ret;

	ret = apple_s8003_setup_port_tries(pcie, port);
	if (ret != -ETIMEDOUT && ret != -ENOLINK)
		return ret;

	dev_warn(pcie->dev, "port %u: no link (%d), power cycling the port\n",
		 port, ret);
	if (apple_s8003_port_is_on(pcie, port)) {
		ret = apple_s8003_port_stop(pcie, port);
		if (ret)
			return ret;
	}
	apple_s8003_port_off(pcie, port);
	if ((readl(rc + S8003_RC_PORT_CTL(port)) |
	     readl(rc + apple_s800x_port_pwr(pcie->hw->s800x, port)) |
	     readl(rc + apple_s800x_port_refclk(pcie->hw->s800x, port))) & BIT(0))
		return -EIO;
	msleep(S8003_PORT_OFF_HOLD_MS);

	return apple_s8003_setup_port_once(pcie, port);
}

/*
 * System sleep, as AppleS800xPCIePort::disableGated takes a port down:
 * PME_Turn_Off with a bounded wait for L2, neither of which iOS insists on,
 * PERST#, then the port's reference clock and power. The endpoint's driver
 * has put its device to rest before; for the storage controller that means
 * disabled (CC.EN clear), which is what makes powering its port off safe.
 */
static void apple_s8003_port_down(struct apple_h9p_pcie *pcie,
				  unsigned int port)
{
	void __iomem *pb = pcie->base_port[port];
	bool on = apple_s8003_port_is_on(pcie, port);
	u32 val;

	if (on && (readl(pb + S8003_PORT_LINKSTS) & S8003_PORT_LINKSTS_UP)) {
		writel(S8003_PORT_PMETO_SEND, pb + S8003_PORT_PMETO);
		if (readl_poll_timeout(pb + S8003_PORT_LINKCDMSTS, val,
				       FIELD_GET(S8003_PORT_LINKCDMSTS_LTSSM,
						 val) == S8003_LTSSM_L2_IDLE,
				       100, PCIE_PME_TO_L2_TIMEOUT_US))
			dev_info(pcie->dev,
				 "port %u: no L2 after PME_Turn_Off (LTSSM %#lx)\n",
				 port,
				 FIELD_GET(S8003_PORT_LINKCDMSTS_LTSSM, val));
	}

	gpiod_direction_output(pcie->perst[port], 1);
	if (on)
		apple_s8003_port_stop(pcie, port);
	fsleep(S8003_PERST_TO_REFCLK_US);
	apple_s8003_port_off(pcie, port);
}

/*
 * Resume: the storage port exactly as at probe. An endpoint port without the
 * power cycle of its endpoint, which was held in reset over the sleep: the
 * power control hangs off the PMIC, out of reach with interrupts off.
 */
static int apple_s8003_resume_port(struct apple_h9p_pcie *pcie,
				   unsigned int port)
{
	if (pcie->hw->nvme_mode_ports & BIT(port))
		return apple_s8003_setup_storage_port(pcie, port);

	return apple_s8003_setup_port_tries(pcie, port);
}

static int apple_s8003_endpoint_power_on(struct apple_h9p_pcie *pcie,
					 unsigned int port)
{
	int ret;

	ret = pci_pwrctrl_power_on_port(pcie->port_nodes[port]);
	if (ret)
		return ret;
	pcie->pwrctrl_ports |= BIT(port);
	return 0;
}

static void apple_s8003_endpoint_power_off(struct apple_h9p_pcie *pcie,
					   unsigned int port)
{
	if (!(pcie->pwrctrl_ports & BIT(port)))
		return;
	pci_pwrctrl_power_off_port(pcie->port_nodes[port]);
	pcie->pwrctrl_ports &= ~BIT(port);
}

/* Power off every pci-pwrctrl endpoint, however it was powered */
static void apple_h9p_pcie_pwrctrl_power_off(struct apple_h9p_pcie *pcie)
{
	unsigned long ports = pcie->pwrctrl_ports;
	unsigned int port;

	if (pcie->pwrctrl_powered) {
		pci_pwrctrl_power_off_devices(pcie->dev);
		pcie->pwrctrl_powered = false;
		pcie->pwrctrl_ports = 0;
		return;
	}

	for_each_set_bit(port, &ports, pcie->num_ports)
		apple_s8003_endpoint_power_off(pcie, port);
}

/*
 * A port whose endpoint is powered through pci-pwrctrl (Wi-Fi, baseband):
 * power the endpoint, give it time to settle and train the link; if that
 * fails, power the endpoint off and try once more. -EPROBE_DEFER: the
 * endpoint's power control isn't there yet. Only this port's endpoint is
 * power cycled: the endpoints of the other ports may already have trained
 * their links, and nothing would train them again.
 */
static int apple_s8003_setup_endpoint_port(struct apple_h9p_pcie *pcie,
					   unsigned int port)
{
	unsigned int cycle;
	int ret = 0;

	for (cycle = 0; cycle < S8003_ENDPOINT_POWER_CYCLES; cycle++) {
		gpiod_direction_output(pcie->perst[port], 1);
		if (pcie->pwrctrl_ports & BIT(port)) {
			apple_s8003_endpoint_power_off(pcie, port);
			msleep(S8003_ENDPOINT_OFF_MS);
		}

		ret = apple_s8003_endpoint_power_on(pcie, port);
		if (ret)
			return ret;
		msleep(S8003_ENDPOINT_SETTLE_MS);

		ret = apple_s8003_setup_port_tries(pcie, port);
		if (!ret)
			return 0;
	}

	gpiod_direction_output(pcie->perst[port], 1);
	apple_s8003_endpoint_power_off(pcie, port);
	return ret;
}

/*
 * Storage first, and independent of every other port: the endpoint ports
 * are powered and trained only after it, and wait for their power control
 * without holding up the host. The iommu-map routes bus 1 to the storage
 * port's DART and bus 2 to the next one; with the storage port down, the
 * enumeration would give the next port bus 1 and so the storage DART. Leave
 * the other ports off in that case.
 */
static int apple_s8003_setup_ports(struct apple_h9p_pcie *pcie)
{
	u32 storage = pcie->enabled_ports & pcie->hw->nvme_mode_ports;
	u32 others = pcie->enabled_ports & ~storage;
	unsigned long ports = storage;
	unsigned int port;
	int ret;

	for_each_set_bit(port, &ports, pcie->num_ports) {
		ret = apple_s8003_setup_storage_port(pcie, port);
		if (ret) {
			dev_warn(pcie->dev, "disabling port %u: %d\n", port, ret);
			pcie->enabled_ports &= ~BIT(port);
		}
	}

	pcie->enabled_ports &= ~others;
	if (!others)
		return 0;
	if (storage & ~pcie->enabled_ports) {
		dev_warn(pcie->dev,
			 "storage port down, leaving ports %#x off to keep their bus numbers\n",
			 others);
		return 0;
	}

	ports = others;
	for_each_set_bit(port, &ports, pcie->num_ports) {
		ret = apple_s8003_setup_endpoint_port(pcie, port);
		if (ret == -EPROBE_DEFER)
			pcie->late_ports |= BIT(port);
		else if (ret)
			dev_warn(pcie->dev, "disabling port %u: %d\n", port, ret);
		else
			pcie->enabled_ports |= BIT(port);
	}

	return 0;
}

static void apple_s8003_late_ports_work(struct work_struct *work)
{
	struct apple_h9p_pcie *pcie = container_of(to_delayed_work(work),
						   struct apple_h9p_pcie,
						   late_work);
	unsigned long pending = pcie->late_ports;
	bool rescan = false, retry = false;
	unsigned int port;
	int ret;

	for_each_set_bit(port, &pending, pcie->num_ports) {
		ret = apple_s8003_setup_endpoint_port(pcie, port);
		if (ret == -EPROBE_DEFER) {
			retry = true;
			continue;
		}

		pcie->late_ports &= ~BIT(port);
		if (ret) {
			dev_warn(pcie->dev, "disabling port %u: %d\n", port, ret);
			continue;
		}
		WRITE_ONCE(pcie->enabled_ports, pcie->enabled_ports | BIT(port));
		rescan = true;
	}

	if (rescan) {
		/* PCIe r6.0 sec 6.6.1: 100 ms after link-up before configuration */
		msleep(pcie->hw->link_settle_ms);
		pci_lock_rescan_remove();
		pci_rescan_bus(pcie->bridge->bus);
		pci_unlock_rescan_remove();
	}

	if (!retry)
		return;
	if (++pcie->late_tries < S8003_LATE_PORT_TRIES) {
		schedule_delayed_work(&pcie->late_work,
				      msecs_to_jiffies(S8003_LATE_PORT_RETRY_MS));
		return;
	}

	dev_warn(pcie->dev, "ports %#x: endpoint power control never ready\n",
		 pcie->late_ports);
	pcie->late_ports = 0;
}

static void apple_h9p_pcie_cancel_late_ports(void *data)
{
	struct apple_h9p_pcie *pcie = data;

	cancel_delayed_work_sync(&pcie->late_work);
	cancel_work_sync(&pcie->recover_work);
}

static int apple_h9p_prepare_phy_ports(struct apple_h9p_pcie *pcie)
{
	unsigned int port;
	int ret;

	for (port = 0; port < pcie->num_ports; port++) {
		if (!(pcie->preinit_phy_ports & BIT(port)))
			continue;

		ret = apple_h9p_preinit_phy_port(pcie, port);
		if (ret)
			return ret;
	}

	return 0;
}

static bool apple_h9p_has_slots(struct apple_h9p_pcie *pcie)
{
	return IS_ENABLED(CONFIG_HOTPLUG_PCI) && pcie->hw->recover_port &&
	       pcie->hw->port_down;
}

static bool apple_h9p_storage_port(struct apple_h9p_pcie *pcie,
				   unsigned int port)
{
	return (pcie->hw->nvme_mode_ports & BIT(port)) ||
	       (pcie->hw->has_nvmmu && port == 0);
}

/*
 * An endpoint powered on demand (pci-pwrctrl's on_demand, a modem) is left
 * off with its port, and its port becomes a hotplug slot that is off: the
 * endpoint is powered and enumerated when userspace switches the slot on.
 * Without hotplug slots it is powered like any other endpoint.
 */
static int apple_h9p_on_demand_port(struct apple_h9p_pcie *pcie,
				    unsigned int port)
{
	struct device_node *np = pcie->port_nodes[port];

	if (!np || apple_h9p_storage_port(pcie, port) ||
	    !pci_pwrctrl_port_on_demand(np))
		return 0;

	if (!apple_h9p_has_slots(pcie))
		return pci_pwrctrl_power_on_port(np);

	pcie->enabled_ports &= ~BIT(port);
	pcie->on_demand_ports |= BIT(port);
	dev_info(pcie->dev, "port %u: endpoint left off until its slot is powered\n",
		 port);
	return 0;
}

static int apple_h9p_setup_ports(struct apple_h9p_pcie *pcie)
{
	unsigned int port;
	int ret;

	for (port = 0; port < pcie->num_ports; port++) {
		enum apple_h9p_port_result result;

		if (!(pcie->enabled_ports & BIT(port)))
			continue;

		ret = apple_h9p_on_demand_port(pcie, port);
		if (ret)
			return dev_err_probe(pcie->dev, ret,
					     "failed to power port %u endpoint\n",
					     port);
		if (!(pcie->enabled_ports & BIT(port)))
			continue;

		ret = pcie->hw->setup_port(pcie, port, &result);
		if (ret)
			return ret;

		if (result == APPLE_H9P_PORT_READY)
			continue;
		if (!(pcie->link_retry_ports & BIT(port))) {
			if (result == APPLE_H9P_PORT_DISABLED)
				pcie->enabled_ports &= ~BIT(port);
			continue;
		}

		h9p_rmw(pcie->base_port[port] + H9P_PORT_LTSSMCTL,
			H9P_PORT_LTSSM_ENABLE, 0);
		ret = gpiod_direction_output(pcie->perst[port], 1);
		if (ret)
			return dev_err_probe(pcie->dev, ret,
					     "failed to assert port %u PERST# for retry\n",
					     port);

		if (pcie->pwrctrl_powered) {
			pci_pwrctrl_power_off_devices(pcie->dev);
			pcie->pwrctrl_powered = false;
			msleep(100);
		}

		ret = pci_pwrctrl_power_on_devices(pcie->dev);
		if (ret)
			return dev_err_probe(pcie->dev, ret,
					     "failed to repower port %u endpoint\n",
					     port);
		pcie->pwrctrl_powered = true;

		ret = pcie->hw->setup_port(pcie, port, &result);
		if (ret)
			return ret;
		if (result == APPLE_H9P_PORT_DISABLED)
			pcie->enabled_ports &= ~BIT(port);
	}

	return 0;
}

/* Cut the devices of a port off for good, so that nothing reaches for them */
static void apple_h9p_disconnect_port(struct apple_h9p_pcie *pcie,
				      unsigned int port)
{
	struct pci_dev *rp;

	rp = pci_get_slot(pcie->bridge->bus, PCI_DEVFN(port, 0));
	if (!rp)
		return;
	if (rp->subordinate)
		pci_walk_bus(rp->subordinate, pci_dev_set_disconnected, NULL);
	pci_dev_set_disconnected(rp, NULL);
	pci_dev_put(rp);
}

/*
 * A port that did not come back from sleep is powered off again, and
 * configuration access to its devices is refused. An endpoint port gets a
 * second chance once the system is up, with a power cycle of its endpoint;
 * the devices of any other port are cut off.
 */
static void apple_h9p_port_lost(struct apple_h9p_pcie *pcie, unsigned int port,
				int err)
{
	bool storage = pcie->hw->has_nvmmu && port == 0;

	WRITE_ONCE(pcie->enabled_ports, pcie->enabled_ports & ~BIT(port));
	pcie->hw->port_down(pcie, port);

	if (pcie->hw->recover_port && !storage) {
		dev_warn(pcie->dev,
			 "port %u: no link after sleep (%d), power cycling its endpoint\n",
			 port, err);
		pcie->lost_ports |= BIT(port);
		return;
	}

	dev_err(pcie->dev,
		"port %u did not come back after sleep (%d), its devices are cut off\n",
		port, err);
	apple_h9p_disconnect_port(pcie, port);
}

struct apple_h9p_aspm_ctx {
	struct apple_h9p_pcie *pcie;
	int only_port;
};

/*
 * The PCI core derives the threshold from the time the link needs to enter
 * and leave L1.2. iOS uses a longer one, so that an endpoint in use stays out
 * of L1.2. L1.2 has to be off while the threshold changes, in the endpoint
 * first (PCIe r6.0, sec 5.5.4).
 */
static void apple_h9p_set_l1_2_threshold(struct pci_dev *rp,
					 struct pci_dev *pdev, u32 threshold)
{
	const u32 mask = PCI_L1SS_CTL1_LTR_L12_TH_VALUE |
			 PCI_L1SS_CTL1_LTR_L12_TH_SCALE;
	u32 rp_ctl1, ep_ctl1;

	if (!threshold || !rp->l1ss || !pdev->l1ss)
		return;

	pci_read_config_dword(rp, rp->l1ss + PCI_L1SS_CTL1, &rp_ctl1);
	pci_read_config_dword(pdev, pdev->l1ss + PCI_L1SS_CTL1, &ep_ctl1);

	pci_write_config_dword(pdev, pdev->l1ss + PCI_L1SS_CTL1,
			       ep_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);
	pci_write_config_dword(rp, rp->l1ss + PCI_L1SS_CTL1,
			       rp_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);

	rp_ctl1 = (rp_ctl1 & ~mask) | threshold;
	ep_ctl1 = (ep_ctl1 & ~mask) | threshold;
	pci_write_config_dword(rp, rp->l1ss + PCI_L1SS_CTL1,
			       rp_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);
	pci_write_config_dword(pdev, pdev->l1ss + PCI_L1SS_CTL1,
			       ep_ctl1 & ~PCI_L1SS_CTL1_L1_2_MASK);

	if ((rp_ctl1 | ep_ctl1) & PCI_L1SS_CTL1_L1_2_MASK) {
		pci_write_config_dword(rp, rp->l1ss + PCI_L1SS_CTL1, rp_ctl1);
		pci_write_config_dword(pdev, pdev->l1ss + PCI_L1SS_CTL1, ep_ctl1);
	}
}

static int apple_h9p_enable_aspm(struct pci_dev *pdev, void *data)
{
	struct apple_h9p_aspm_ctx *ctx = data;
	struct apple_h9p_pcie *pcie = ctx->pcie;
	struct pci_dev *rp;
	unsigned int port;

	if (!pci_is_pcie(pdev) ||
	    (pci_pcie_type(pdev) != PCI_EXP_TYPE_ENDPOINT &&
	     pci_pcie_type(pdev) != PCI_EXP_TYPE_LEG_END))
		return 0;

	rp = pcie_find_root_port(pdev);
	if (!rp)
		return 0;

	port = PCI_SLOT(rp->devfn);
	if (ctx->only_port >= 0 && port != (unsigned int)ctx->only_port)
		return 0;

	/*
	 * Storage on port 0 is configured by the ANS NVMe glue before its
	 * reset work starts. Ports with a software GPIO clkreq-gpios cannot
	 * gate REFCLK via hardware CLKREQ#.
	 */
	if ((!port && pcie->hw->has_nvmmu) ||
	    port >= pcie->num_ports || pcie->clkreq[port])
		return 0;

	/*
	 * Downstream devices must be in D0 before enabling PCI-PM L1 PM
	 * Substates (PCIe r6.0, sec 5.5.4).
	 */
	if (pci_set_power_state_locked(pdev, PCI_D0))
		return 0;
	apple_h9p_set_l1_2_threshold(rp, pdev, pcie->hw->ltr_l1_2_threshold);
	pci_enable_link_state_locked(pdev, PCIE_LINK_STATE_ALL);
	return 0;
}

static void apple_h9p_configure_aspm(struct apple_h9p_pcie *pcie, int only_port)
{
	struct apple_h9p_aspm_ctx ctx = {
		.pcie = pcie,
		.only_port = only_port,
	};

	if (IS_ENABLED(CONFIG_PCIEASPM) && pcie->hw->l1ss_enable)
		pci_walk_bus(pcie->bridge->bus, apple_h9p_enable_aspm, &ctx);
}

/*
 * Runs when the system is up again, so the endpoint's power control works.
 * The devices of the port resumed without their hardware: their drivers have
 * to stay away from a device that isn't present. Once the link is back, the
 * devices get their configuration space again, so that their drivers can let
 * go of them, and the port is enumerated afresh as at boot.
 */
static void apple_h9p_recover_ports_work(struct work_struct *work)
{
	struct apple_h9p_pcie *pcie = container_of(work, struct apple_h9p_pcie,
						   recover_work);
	unsigned long ports;
	unsigned int port;

	guard(mutex)(&pcie->slot_lock);
	ports = pcie->lost_ports;
	pcie->lost_ports = 0;
	for_each_set_bit(port, &ports, pcie->num_ports) {
		struct pci_dev *rp, *child;
		int ret;

		ret = pcie->hw->recover_port(pcie, port);
		if (ret) {
			dev_err(pcie->dev,
				"port %u did not come back after sleep (%d), its devices are cut off\n",
				port, ret);
			pcie->hw->port_down(pcie, port);
			apple_h9p_disconnect_port(pcie, port);
			continue;
		}

		/* PCIe r6.0 sec 6.6.1: 100 ms after link-up before configuration */
		msleep(PCIE_RESET_CONFIG_WAIT_MS);
		WRITE_ONCE(pcie->enabled_ports,
			   pcie->enabled_ports | BIT(port));

		pci_lock_rescan_remove();
		rp = pci_get_slot(pcie->bridge->bus, PCI_DEVFN(port, 0));
		if (rp) {
			pci_set_power_state(rp, PCI_D0);
			pci_restore_state(rp);
			if (rp->subordinate) {
				list_for_each_entry(child,
						    &rp->subordinate->devices,
						    bus_list) {
					pci_set_power_state(child, PCI_D0);
					pci_restore_state(child);
				}
			}
			pci_stop_and_remove_bus_device(rp);
			pci_dev_put(rp);
		}
		pci_rescan_bus(pcie->bridge->bus);
		apple_h9p_configure_aspm(pcie, port);
		pci_unlock_rescan_remove();
		dev_info(pcie->dev, "port %u back after an endpoint power cycle\n",
			 port);
	}
}

/*
 * Endpoint ports are PCI hotplug slots, so that userspace can power off an
 * endpoint it has no use for and power it on again when it needs it
 * (/sys/bus/pci/slots/<port>/power). The reason is the baseband: it draws
 * about 42 mA as soon as it is powered, before its firmware is even loaded
 * (measured on the iPhone 7, OrchardLinux/linux#510), and whether
 * it is of any use, that is whether a SIM is in the tray, only its own
 * firmware can tell: the Apple Device Tree gives the AP no SIM signal. So
 * the modem's port is left off at probe (apple_h9p_on_demand_port()), and
 * the userspace that talks to the modem switches it on when it wants it, and
 * off again when it finds no SIM.
 *
 * Off is the sleep take-down of one port: its devices are removed, the port
 * is taken down and the endpoint's power is cut. On is the recovery of a
 * port lost over sleep: the endpoint is powered, the port trained and
 * enumerated afresh. A port that is off stays off over system sleep.
 */
struct apple_h9p_slot {
	struct hotplug_slot hp;
	struct apple_h9p_pcie *pcie;
	unsigned int port;
};

static struct apple_h9p_slot *to_apple_h9p_slot(struct hotplug_slot *hp)
{
	return container_of(hp, struct apple_h9p_slot, hp);
}

static void apple_h9p_endpoint_power_off(struct apple_h9p_pcie *pcie,
					 unsigned int port)
{
	if (pcie->pwrctrl_powered)
		pci_pwrctrl_power_off_port(pcie->port_nodes[port]);
	else
		apple_s8003_endpoint_power_off(pcie, port);
}

static int apple_h9p_enable_slot(struct hotplug_slot *hp)
{
	struct apple_h9p_slot *slot = to_apple_h9p_slot(hp);
	struct apple_h9p_pcie *pcie = slot->pcie;
	unsigned int port = slot->port;
	struct pci_dev *rp;
	int ret;

	guard(mutex)(&pcie->slot_lock);
	if (READ_ONCE(pcie->enabled_ports) & BIT(port))
		return 0;

	ret = pcie->hw->recover_port(pcie, port);
	if (ret) {
		dev_err(pcie->dev, "port %u: endpoint did not come up: %d\n",
			port, ret);
		pcie->hw->port_down(pcie, port);
		apple_h9p_endpoint_power_off(pcie, port);
		return ret;
	}

	/* PCIe r6.0 sec 6.6.1: 100 ms after link-up before configuration */
	msleep(PCIE_RESET_CONFIG_WAIT_MS);
	WRITE_ONCE(pcie->enabled_ports, pcie->enabled_ports | BIT(port));

	pci_lock_rescan_remove();
	/* A port cut off after sleep still has its stale devices */
	rp = pci_get_slot(pcie->bridge->bus, PCI_DEVFN(port, 0));
	if (rp) {
		pci_stop_and_remove_bus_device(rp);
		pci_dev_put(rp);
	}
	pci_rescan_bus(pcie->bridge->bus);
	apple_h9p_configure_aspm(pcie, port);
	pci_unlock_rescan_remove();
	dev_info(pcie->dev, "port %u: endpoint powered on\n", port);
	return 0;
}

static int apple_h9p_disable_slot(struct hotplug_slot *hp)
{
	struct apple_h9p_slot *slot = to_apple_h9p_slot(hp);
	struct apple_h9p_pcie *pcie = slot->pcie;
	unsigned int port = slot->port;
	struct pci_dev *rp;

	guard(mutex)(&pcie->slot_lock);
	if (!(READ_ONCE(pcie->enabled_ports) & BIT(port)))
		return 0;

	pci_lock_rescan_remove();
	rp = pci_get_slot(pcie->bridge->bus, PCI_DEVFN(port, 0));
	if (rp) {
		pci_stop_and_remove_bus_device(rp);
		pci_dev_put(rp);
	}
	pci_unlock_rescan_remove();

	WRITE_ONCE(pcie->enabled_ports, pcie->enabled_ports & ~BIT(port));
	pcie->hw->port_down(pcie, port);
	apple_h9p_endpoint_power_off(pcie, port);
	dev_info(pcie->dev, "port %u: endpoint powered off\n", port);
	return 0;
}

static int apple_h9p_get_power_status(struct hotplug_slot *hp, u8 *value)
{
	struct apple_h9p_slot *slot = to_apple_h9p_slot(hp);

	*value = !!(READ_ONCE(slot->pcie->enabled_ports) & BIT(slot->port));
	return 0;
}

static const struct hotplug_slot_ops apple_h9p_slot_ops = {
	.enable_slot = apple_h9p_enable_slot,
	.disable_slot = apple_h9p_disable_slot,
	.get_power_status = apple_h9p_get_power_status,
};

static void apple_h9p_remove_slots(void *data)
{
	struct apple_h9p_pcie *pcie = data;
	unsigned int port;

	for (port = 0; port < pcie->num_ports; port++) {
		if (pcie->slots[port]) {
			pci_hp_deregister(&pcie->slots[port]->hp);
			pcie->slots[port] = NULL;
		}
	}
}

/*
 * A slot for every port that is up with an endpoint described in the device
 * tree, storage excepted: the system runs from it. And for every port left
 * off until its endpoint is wanted.
 */
static int apple_h9p_add_slots(struct apple_h9p_pcie *pcie)
{
	u32 ports = pcie->enabled_ports | pcie->on_demand_ports;
	unsigned int port;
	int ret;

	if (!apple_h9p_has_slots(pcie))
		return 0;

	for (port = 0; port < pcie->num_ports; port++) {
		struct apple_h9p_slot *slot;
		char name[4];

		if (!(ports & BIT(port)) || apple_h9p_storage_port(pcie, port) ||
		    !pcie->port_nodes[port])
			continue;

		slot = devm_kzalloc(pcie->dev, sizeof(*slot), GFP_KERNEL);
		if (!slot)
			return -ENOMEM;
		slot->hp.ops = &apple_h9p_slot_ops;
		slot->pcie = pcie;
		slot->port = port;

		snprintf(name, sizeof(name), "%u", port);
		ret = pci_hp_register(&slot->hp, pcie->bridge->bus, port, name);
		if (ret) {
			dev_warn(pcie->dev, "port %u: no hotplug slot: %d\n",
				 port, ret);
			continue;
		}
		pcie->slots[port] = slot;
	}

	return devm_add_action_or_reset(pcie->dev, apple_h9p_remove_slots, pcie);
}

/*
 * System sleep, the way iOS's platform quiesce and active actions do it
 * (AppleS8003PCIe, AppleT8010PCIe): every port is taken down before the
 * controller's power domains go off, and resume runs the bring-up of the
 * probe again: common block and tunables, the ports, link training, NVMMU.
 * Nothing is kept powered and nothing is expected to survive.
 *
 * Ordering. The endpoints are children: their drivers suspend before and
 * resume after these callbacks, and the PCI core restores their configuration
 * space after resume_noirq found the links again. A port's DART sits inside
 * the port; the DART driver saves it in the suspend phase, with the port
 * still up, and rebuilds it in the resume phase, after the noirq phase has
 * brought the port back and before the endpoint's driver resumes (the
 * endpoint is the DART's consumer).
 */
static int apple_h9p_pcie_prepare(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(dev);

	if (!pcie || !pcie->hw->port_down)
		return 0;

	/*
	 * Let a port recovery finish. Ports still waiting for their endpoint's
	 * power wait for the wake.
	 */
	flush_work(&pcie->recover_work);
	cancel_delayed_work_sync(&pcie->late_work);
	WRITE_ONCE(pcie->nvmmu.ans_stopped, false);

	return 0;
}

static void apple_h9p_pcie_complete(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(dev);

	if (!pcie)
		return;

	if (pcie->lost_ports)
		schedule_work(&pcie->recover_work);
	if (pcie->late_ports)
		schedule_delayed_work(&pcie->late_work,
				      msecs_to_jiffies(S8003_LATE_PORT_RETRY_MS));
}

static u32 apple_h9p_awake_ports(struct apple_h9p_pcie *pcie)
{
	u32 awake = 0;
	unsigned int port;

	if (!pcie->bridge || !pcie->bridge->bus)
		return 0;

	for (port = 0; port < pcie->num_ports; port++) {
		struct pci_dev *rp;

		if (!(pcie->enabled_ports & BIT(port)))
			continue;
		rp = pci_get_slot(pcie->bridge->bus, PCI_DEVFN(port, 0));
		if (!rp)
			continue;
		if (device_awake_path(&rp->dev))
			awake |= BIT(port);
		pci_dev_put(rp);
	}

	return awake;
}

static int apple_h9p_pcie_suspend_noirq(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(dev);
	unsigned int port;
	u32 awake;
	u32 down_ports;

	if (!pcie || !pcie->hw->port_down)
		return 0;

	/*
	 * A storage controller that its driver did not stop (none is bound)
	 * may still be enabled, and power cycling the port of an enabled
	 * controller hangs the SoC. Leave everything as it is then.
	 */
	if (pcie->hw->has_nvmmu && (pcie->enabled_ports & BIT(0)) &&
	    !READ_ONCE(pcie->nvmmu.ans_stopped)) {
		dev_warn(dev,
			 "storage controller not stopped, ports stay up over sleep\n");
		return 0;
	}

	awake = apple_h9p_awake_ports(pcie);
	pcie->awake_ports = awake;
	pcie->sleep_ports = pcie->enabled_ports & ~awake;
	WRITE_ONCE(pcie->enabled_ports, awake);
	if (pcie->sleep_ports & BIT(0))
		pcie->nvmmu.ready = false;

	/*
	 * Keep preinit PHY ports and controller clocks up when any port stays
	 * awake so the shared root-complex and PHY state survives sleep.
	 */
	down_ports = pcie->sleep_ports;
	if (!awake)
		down_ports |= pcie->preinit_phy_ports;

	/* The reverse of the bring-up: the storage port goes last */
	for (port = pcie->num_ports; port-- > 0;)
		if (down_ports & BIT(port))
			pcie->hw->port_down(pcie, port);

	if (!awake && pcie->hw->has_clocks)
		clk_bulk_disable_unprepare(ARRAY_SIZE(pcie->clks), pcie->clks);

	pcie->asleep = true;
	return 0;
}

static int apple_h9p_pcie_resume_noirq(struct device *dev)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(dev);
	struct apple_h9p_nvmmu *nvmmu;
	unsigned long ports;
	unsigned int port;
	bool kept_up;
	int ret = 0;

	if (!pcie || !pcie->asleep)
		return 0;

	kept_up = pcie->awake_ports != 0;
	pcie->asleep = false;
	pcie->awake_ports = 0;
	nvmmu = &pcie->nvmmu;
	ports = pcie->sleep_ports;

	if (!kept_up) {
		if (pcie->hw->has_clocks) {
			ret = clk_bulk_prepare_enable(ARRAY_SIZE(pcie->clks),
						      pcie->clks);
			if (ret)
				pcie->clks_enabled = 0;
		}
		if (!ret && pcie->hw->setup_common)
			ret = pcie->hw->setup_common(pcie);
		if (!ret)
			ret = apple_h9p_prepare_phy_ports(pcie);
	}

	for_each_set_bit(port, &ports, pcie->num_ports) {
		int err = ret ?: pcie->hw->resume_port(pcie, port);

		if (err) {
			apple_h9p_port_lost(pcie, port, err);
			continue;
		}
		WRITE_ONCE(pcie->enabled_ports,
			   pcie->enabled_ports | BIT(port));
	}

	/* PCIe r6.0 sec 6.6.1: 100 ms after link-up before configuration */
	if (pcie->hw->link_settle_ms && (pcie->enabled_ports & ports))
		msleep(pcie->hw->link_settle_ms);

	/* Storage needs its NVMMU as the probe set it up, on zeroed tables */
	if (nvmmu->tcb_sgl && (ports & BIT(0)) &&
	    (pcie->enabled_ports & BIT(0))) {
		memset(nvmmu->tcb, 0, nvmmu->tcb_size);
		memset(nvmmu->tcb_table, 0, nvmmu->tcb_table_size);
		memset(nvmmu->tcb_sgl, 0, nvmmu->tcb_sgl_size);
		bitmap_zero(nvmmu->mapped, APPLE_ANS_NVMMU_MAX_REQS);
		ret = apple_h9p_program_nvmmu(pcie);
		if (ret)
			apple_h9p_port_lost(pcie, 0, ret);
		else
			nvmmu->ready = true;
	}

	return 0;
}

static const struct dev_pm_ops apple_h9p_pcie_pm_ops = {
	.prepare = pm_sleep_ptr(apple_h9p_pcie_prepare),
	.complete = pm_sleep_ptr(apple_h9p_pcie_complete),
	NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_h9p_pcie_suspend_noirq,
				  apple_h9p_pcie_resume_noirq)
};

static int apple_h9p_pcie_init(struct pci_config_window *cfg)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(cfg->parent);
	int ret;

	if (!pcie)
		return -ENODEV;

	pcie->cfgwin = cfg;
	pcie->base_config = cfg->win;

	if (pcie->hw->setup_ports)
		ret = pcie->hw->setup_ports(pcie);
	else
		ret = apple_h9p_setup_ports(pcie);
	if (ret)
		return ret;

	/* PCIe r6.0 sec 6.6.1: 100 ms after link-up before configuration */
	if (pcie->hw->link_settle_ms && pcie->enabled_ports)
		msleep(pcie->hw->link_settle_ms);

	ret = apple_h9p_setup_nvmmu(pcie);
	if (ret && pcie->hw->nvmmu_optional) {
		/*
		 * Without the NVMMU only storage is lost: keep the other ports.
		 * The storage port stays enumerated so that the others keep
		 * their bus numbers; the ANS glue can't map through the NVMMU.
		 */
		dev_err(pcie->dev, "NVMMU setup failed (%d), storage disabled\n",
			ret);
		return 0;
	}

	return ret;
}

static const struct pci_ecam_ops apple_h9p_pcie_ecam_ops = {
	.bus_shift = 20,
	.init = apple_h9p_pcie_init,
	.pci_ops = {
		.map_bus = pci_ecam_map_bus,
		.read = apple_h9p_pcie_config_read,
		.write = apple_h9p_pcie_config_write,
	},
};

/*
 * No firmware tells the endpoints how much latency the platform puts up with.
 * Left at zero, an endpoint may not report that it tolerates any, although
 * L1.2 depends on these reports, and a quirk keeps the Intel modems out of
 * L1.2. Give the endpoints what iOS gives them, before the PCI core enables
 * LTR.
 */
static void apple_h9p_set_ltr_max_latency(struct pci_dev *pdev)
{
	struct apple_h9p_pcie *pcie;
	struct pci_config_window *cfg;
	u16 ltr;

	if (pdev->bus->ops != &apple_h9p_pcie_ecam_ops.pci_ops ||
	    pci_pcie_type(pdev) != PCI_EXP_TYPE_ENDPOINT)
		return;

	cfg = pdev->bus->sysdata;
	pcie = apple_h9p_pcie_lookup(cfg->parent);
	if (!pcie || !pcie->hw->ltr_max_latency)
		return;

	/* One dword, max snoop below max no-snoop latency */
	ltr = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_LTR);
	if (ltr)
		pci_write_config_dword(pdev, ltr + PCI_LTR_MAX_SNOOP_LAT,
				       (u32)pcie->hw->ltr_max_latency << 16 |
				       pcie->hw->ltr_max_latency);
}
DECLARE_PCI_FIXUP_EARLY(PCI_ANY_ID, PCI_ANY_ID, apple_h9p_set_ltr_max_latency);

static int apple_h9p_pcie_map_resources(struct platform_device *pdev,
					struct apple_h9p_pcie *pcie)
{
	unsigned int i;

	pcie->base_rc = devm_platform_ioremap_resource_byname(pdev, "rc");
	if (IS_ERR(pcie->base_rc))
		return PTR_ERR(pcie->base_rc);

	if (pcie->hw->has_phy) {
		pcie->base_phy =
			devm_platform_ioremap_resource_byname(pdev, "phy");
		if (IS_ERR(pcie->base_phy))
			return PTR_ERR(pcie->base_phy);
	}

	if (pcie->hw->has_phy_ip) {
		pcie->base_phy_ip =
			devm_platform_ioremap_resource_byname(pdev, "phy-ip");
		if (IS_ERR(pcie->base_phy_ip))
			return PTR_ERR(pcie->base_phy_ip);
	}

	for (i = 0; i < pcie->num_ports; i++) {
		char name[8];

		if (!(pcie->enabled_ports & BIT(i)))
			continue;

		snprintf(name, sizeof(name), "port%u", i);
		pcie->base_port[i] = devm_platform_ioremap_resource_byname(pdev,
									   name);
		if (IS_ERR(pcie->base_port[i]))
			return PTR_ERR(pcie->base_port[i]);
	}

	if (pcie->hw->has_nvmmu && (pcie->enabled_ports & BIT(0))) {
		pcie->nvmmu.base =
			devm_platform_ioremap_resource_byname(pdev, "nvmmu");
		if (IS_ERR(pcie->nvmmu.base))
			return PTR_ERR(pcie->nvmmu.base);
	}

	return 0;
}

static void apple_h9p_pcie_put_port_nodes(void *data)
{
	struct apple_h9p_pcie *pcie = data;
	unsigned int i;

	for (i = 0; i < pcie->num_ports; i++)
		of_node_put(pcie->port_nodes[i]);
	for (i = 0; i < pcie->num_ports; i++)
		of_node_put(pcie->manual_dart[i]);
}

static int apple_h9p_pcie_parse_ports(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	struct device_node *np;
	u32 reg, port, phy_lane;
	int max_link_speed, ret;

	ret = of_property_read_u32(dev->of_node,
				   "apple,preinit-phy-port-mask",
				   &pcie->preinit_phy_ports);
	if (ret && ret != -EINVAL)
		return ret;
	if (pcie->preinit_phy_ports & ~GENMASK(pcie->num_ports - 1, 0))
		return -EINVAL;
	if (pcie->preinit_phy_ports && !pcie->hw->has_phy_ip)
		return -EINVAL;

	for_each_available_child_of_node(dev->of_node, np) {
		if (!of_node_name_eq(np, "pci"))
			continue;

		ret = of_property_read_u32_index(np, "reg", 0, &reg);
		if (ret)
			goto out_put_child;

		port = reg >> 11;
		if (port >= pcie->num_ports || pcie->port_nodes[port]) {
			ret = -EINVAL;
			goto out_put_child;
		}

		{
			u32 range[2] = { port * H9P_MSI_PER_PORT, H9P_MSI_PER_PORT };

			if (of_find_property(np, "apple,msi-vector-range", NULL)) {
				ret = of_property_count_u32_elems(np,
								  "apple,msi-vector-range");
				if (ret != ARRAY_SIZE(range)) {
					ret = -EINVAL;
					goto out_put_child;
				}
				ret = of_property_read_u32_array(np,
								 "apple,msi-vector-range",
								 range, ARRAY_SIZE(range));
				if (ret)
					goto out_put_child;
			}
			ret = apple_h9p_set_msi_range(pcie, port, range[0], range[1]);
			if (ret)
				goto out_put_child;
		}

		pcie->port_nodes[port] = of_node_get(np);
		pcie->enabled_ports |= BIT(port);
		if (of_property_read_bool(np,
					  "apple,link-retry-after-power-cycle"))
			pcie->link_retry_ports |= BIT(port);
		if (of_property_read_bool(np,
					  "apple,hardware-trained-phy-lane"))
			pcie->hardware_trained_phy_ports |= BIT(port);
		if (of_property_read_bool(np,
					  "apple,endpoint-power-after-link-setup"))
			pcie->deferred_power_ports |= BIT(port);
		if (of_property_read_bool(np,
					  "apple,inherited-perst-before-link-setup"))
			pcie->inherited_perst_ports |= BIT(port);

		phy_lane = port;
		ret = of_property_read_u32(np, "apple,phy-lane", &phy_lane);
		if (ret && ret != -EINVAL)
			goto out_put_child;
		if (phy_lane >= pcie->num_ports) {
			ret = -EINVAL;
			goto out_put_child;
		}
		pcie->phy_lane[port] = phy_lane;

		max_link_speed = of_pci_get_max_link_speed(np);
		if (max_link_speed > H9P_LINK_SPEED_8GT) {
			ret = -EINVAL;
			goto out_put_child;
		}
		if (max_link_speed > 0)
			pcie->max_link_speed[port] = max_link_speed;

		{
			struct of_phandle_args dart;

			ret = of_parse_phandle_with_fixed_args(np,
							       "apple,manual-availability-iommu",
							       1, 0, &dart);
			if (!ret) {
				pcie->manual_dart[port] = dart.np;
				pcie->manual_dart_sid[port] = dart.args[0];
			} else if (ret != -ENOENT) {
				goto out_put_child;
			}
		}
	}

	if (!pcie->enabled_ports)
		return -ENODEV;
	if (pcie->preinit_phy_ports & pcie->enabled_ports)
		return -EINVAL;
	if (hweight32(pcie->deferred_power_ports) > 1)
		return -EINVAL;
	pcie->inherited_perst_pending = pcie->inherited_perst_ports;

	return devm_add_action_or_reset(dev, apple_h9p_pcie_put_port_nodes,
					pcie);

out_put_child:
	of_node_put(np);
	apple_h9p_pcie_put_port_nodes(pcie);
	return ret;
}

static int apple_h9p_pcie_get_gpios(struct apple_h9p_pcie *pcie)
{
	struct device *dev = pcie->dev;
	unsigned int i;

	for (i = 0; i < pcie->num_ports; i++) {
		struct fwnode_handle *fwnode;
		struct gpio_desc *gpio;
		enum gpiod_flags flags;

		if (!(pcie->enabled_ports & BIT(i)))
			continue;

		fwnode = of_fwnode_handle(pcie->port_nodes[i]);
		flags = pcie->inherited_perst_ports & BIT(i) ?
			GPIOD_IN : GPIOD_OUT_HIGH;
		gpio = devm_fwnode_gpiod_get(dev, fwnode, "reset",
					     flags, "PERST#");
		pcie->perst[i] = gpio;
		if (IS_ERR(pcie->perst[i]))
			return dev_err_probe(dev, PTR_ERR(pcie->perst[i]),
					     "failed to get PERST#%u\n", i);

		gpio = devm_fwnode_gpiod_get(dev, fwnode, "clkreq", GPIOD_IN, "CLKREQ#");
		if (IS_ERR(gpio) && PTR_ERR(gpio) == -ENOENT) {
			pcie->clkreq[i] = NULL;
			continue;
		}
		if (IS_ERR(gpio))
			return dev_err_probe(dev, PTR_ERR(gpio),
					     "failed to get CLKREQ#%u\n", i);
		pcie->clkreq[i] = gpio;
	}

	return 0;
}

static void apple_h9p_pcie_pwrctrl_cleanup(void *data)
{
	struct apple_h9p_pcie *pcie = data;

	apple_h9p_pcie_pwrctrl_power_off(pcie);
	pci_pwrctrl_destroy_devices(pcie->dev);
}

static int apple_h9p_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pci_host_bridge *bridge;
	struct apple_h9p_pcie *pcie;
	u32 doorbell;
	int ret;

	bridge = devm_pci_alloc_host_bridge(dev, sizeof(*pcie));
	if (!bridge)
		return -ENOMEM;

	pcie = pci_host_bridge_priv(bridge);
	pcie->dev = dev;
	pcie->pdev = pdev;
	pcie->bridge = bridge;
	spin_lock_init(&pcie->used_msi_lock);
	ret = devm_mutex_init(dev, &pcie->slot_lock);
	if (ret)
		return ret;
	pcie->hw = of_device_get_match_data(dev);
	if (!pcie->hw)
		return -ENODEV;
	pcie->num_ports = pcie->hw->num_ports ?: H9P_NUM_PORTS;
	if (pcie->num_ports > H9P_MAX_PORTS)
		return -EINVAL;
	if (pcie->hw->j172_bridge_quirk) {
		pcie->j172_quirk_state =
			devm_kzalloc(dev, sizeof(*pcie->j172_quirk_state),
				     GFP_KERNEL);
		if (!pcie->j172_quirk_state)
			return -ENOMEM;
	}

	ret = apple_h9p_pcie_parse_ports(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse root ports\n");

	if (pcie->hw->parse) {
		ret = pcie->hw->parse(pcie);
		if (ret)
			return ret;
	}

	ret = apple_h9p_pcie_map_resources(pdev, pcie);
	if (ret)
		return ret;

	ret = pci_pwrctrl_create_devices(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to create PCI power controls\n");

	ret = devm_add_action_or_reset(dev, apple_h9p_pcie_pwrctrl_cleanup,
				       pcie);
	if (ret)
		return ret;

	/*
	 * With late endpoint power, the storage port must not wait for the
	 * other endpoints' power controls: they are powered after it.
	 */
	if (!pcie->hw->setup_ports) {
		ret = pci_pwrctrl_devices_ready(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "waiting for PCI power controls\n");
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	if (pcie->hw->has_clocks) {
		pcie->clks[0].id = "aux";
		pcie->clks[1].id = "ref";
		ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pcie->clks),
					pcie->clks);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to get clocks\n");
	}

	ret = apple_h9p_pcie_attach_genpd(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach power domains\n");
	ret = devm_add_action_or_reset(dev, apple_h9p_pcie_genpd_cleanup, pcie);
	if (ret)
		return ret;

	while (pcie->hw->has_clocks &&
	       pcie->clks_enabled < ARRAY_SIZE(pcie->clks)) {
		struct clk *clock =
			pcie->clks[pcie->clks_enabled].clk;
		const char *clock_name =
			pcie->clks[pcie->clks_enabled].id;

		ret = clk_prepare_enable(clock);
		if (ret) {
			apple_h9p_pcie_clk_cleanup(pcie);
			return dev_err_probe(dev, ret,
					     "failed to enable %s clock\n",
					     clock_name);
		}
		pcie->clks_enabled++;
	}

	ret = devm_add_action_or_reset(dev, apple_h9p_pcie_clk_cleanup, pcie);
	if (ret)
		return ret;

	pcie->pinctrl = devm_pinctrl_get_select_default(dev);
	if (PTR_ERR(pcie->pinctrl) == -ENODEV)
		pcie->pinctrl = NULL;
	else if (IS_ERR(pcie->pinctrl))
		return dev_err_probe(dev, PTR_ERR(pcie->pinctrl),
				     "failed to select pinctrl state\n");

	ret = apple_h9p_pcie_get_gpios(pcie);
	if (ret)
		return ret;

	ret = apple_h9p_pcie_request_port_irqs(pcie);
	if (ret)
		return ret;

	if (pcie->hw->setup_common) {
		ret = pcie->hw->setup_common(pcie);
		if (ret)
			return ret;
	}

	ret = apple_h9p_prepare_phy_ports(pcie);
	if (ret)
		return ret;

	if (!pcie->deferred_power_ports && !pcie->hw->setup_ports) {
		ret = pci_pwrctrl_power_on_devices(dev);
		if (ret) {
			return dev_err_probe(dev, ret,
					     "failed to power on PCI devices\n");
		}
		pcie->pwrctrl_powered = true;
	}

	pcie->msi_doorbell = H9P_DEFAULT_MSI_DOORBELL;
	if (!of_property_read_u32(dev->of_node, "apple,msi-doorbell", &doorbell))
		pcie->msi_doorbell = doorbell;

	ret = apple_h9p_pcie_setup_msi(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up MSI\n");
	ret = devm_add_action_or_reset(dev, apple_h9p_pcie_msi_cleanup, pcie);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&pcie->late_work, apple_s8003_late_ports_work);
	INIT_WORK(&pcie->recover_work, apple_h9p_recover_ports_work);
	ret = devm_add_action_or_reset(dev, apple_h9p_pcie_cancel_late_ports,
				       pcie);
	if (ret)
		return ret;

	ret = pci_host_common_init(pdev, bridge, &apple_h9p_pcie_ecam_ops);
	if (ret)
		return ret;

	apple_h9p_configure_aspm(pcie, -1);

	ret = apple_h9p_add_slots(pcie);
	if (ret)
		return ret;

	if (pcie->late_ports)
		schedule_delayed_work(&pcie->late_work,
				      msecs_to_jiffies(S8003_LATE_PORT_RETRY_MS));
	return 0;
}

static const struct apple_h9p_hw apple_h9p_hw_t7000 = {
	.setup_port = apple_t7000_setup_port,
	.port_down = apple_t7000_port_down,
	.resume_port = apple_h9p_resume_port,
	.recover_port = apple_h9p_recover_port,
	/* The only speed validated on T7001; J81's port 1 is Gen1-limited. */
	.default_link_speed = H9P_LINK_SPEED_2_5GT,
	.no_port_irqs = true,
};

static const struct apple_h9p_hw apple_h9p_hw_t8011 = {
	.num_ports = 6,
	.parse = apple_t8011_pcie_parse,
	.setup_common = apple_t8011_setup_common,
	.setup_port = apple_t8011_setup_port,
	.link_settle_ms = 100,
	/* AppleT8011PCIe's AppleNVMeMMU polls the init bit itself, not bit 4. */
	.nvmmu_init_busy = H9P_NVMMU_TCB_CTRL_INIT,
	.has_clocks = true,
	.has_phy = true,
	.has_nvmmu = true,
	.nvmmu_optional = true,
	.l1ss_enable = true,
};

static const struct apple_h9p_hw apple_h9p_hw_t8010 = {
	.setup_common = apple_t8010_setup_common,
	.setup_port = apple_t8010_setup_port,
	.port_down = apple_t8010_port_down,
	.resume_port = apple_h9p_resume_port,
	.recover_port = apple_h9p_recover_port,
	.nvmmu_init_busy = T8010_NVMMU_TCB_CTRL_INIT_BUSY,
	.has_clocks = true,
	.has_phy = true,
	.has_phy_ip = true,
	.has_nvmmu = true,
	.port3_link_events = true,
	.l1ss_enable = true,
};

static const struct apple_h9p_hw apple_h9p_hw_j172 = {
	.setup_common = apple_t8010_setup_common,
	.setup_port = apple_t8010_setup_port,
	.port_down = apple_t8010_port_down,
	.resume_port = apple_h9p_resume_port,
	.recover_port = apple_h9p_recover_port,
	.nvmmu_init_busy = T8010_NVMMU_TCB_CTRL_INIT_BUSY,
	.has_clocks = true,
	.has_phy = true,
	.has_phy_ip = true,
	.has_nvmmu = true,
	.port3_link_events = true,
	.j172_bridge_quirk = true,
	.l1ss_enable = true,
};

/*
 * The T8015 has no storage port, so the controller has no NVMMU for this
 * driver to program, and the per-port interrupts are left to the generic
 * path.
 */
static const struct apple_h9p_hw apple_h9p_hw_t8015 = {
	.setup_common = apple_t8015_setup_common,
	.setup_port = apple_t8015_setup_port,
	.port_down = apple_t8015_port_down,
	.resume_port = apple_h9p_resume_port,
	.recover_port = apple_h9p_recover_port,
	.link_settle_ms = 100,
	.default_link_speed = H9P_LINK_SPEED_2_5GT,
	.has_clocks = true,
	.has_phy = true,
	.has_phy_ip = true,
	.l1ss_enable = true,
	/* The ADT's pci-max-latency and pci-l1pm-control, modem and Wi-Fi alike */
	.ltr_max_latency = 0x1008,	/* 8 x 1048576 ns */
	.ltr_l1_2_threshold =
		FIELD_PREP_CONST(PCI_L1SS_CTL1_LTR_L12_TH_SCALE, 2) |
		FIELD_PREP_CONST(PCI_L1SS_CTL1_LTR_L12_TH_VALUE, 85), /* x 1024 ns */
	.phy_tunables = H9P_TUNABLES(t8015_phy_tunables),
	.common_tunables = H9P_TUNABLES(t8015_rc_common_tunables),
	.config_tunables = H9P_TUNABLES(t8015_config_tunables),
	.port_tunables = H9P_TUNABLES(t8015_port_tunables),
};

static const struct apple_s800x_regs apple_s8003_regs = {
	.stat = S8003_RC_STAT,
	.common_done = S8003_RC_COMMON_DONE,
	.nvme_mode0_val = 1,
	.nvme_mode1_reg = S8003_RC_NVME_MODE1,
	.port_pwr_base = 0x0114,
	.port_refclk_base = 0x0124,
	.port_ready_base = 0x012c,
	/* lane configuration 1: x2 x1 x1 x1; 3: x2 x1 x2, port 3 unusable */
	.lane_start = { 0, 2, 3, 4 },
};

static const struct apple_s800x_regs apple_s8001_regs = {
	.stat = S8001_RC_STAT,
	.common_done = S8001_RC_COMMON_DONE,
	.pre_ready_set = S8001_RC_PRE_READY,
	.nvme_mode0_val = S8001_RC_NVME_MODE0_VAL,
	.nvme_mode1_reg = S8001_RC_NVME_MODE1,
	.port_pwr_base = S8001_RC_PORT_PWR_BASE,
	.port_refclk_base = S8001_RC_PORT_REFCLK_BASE,
	.port_ready_base = S8001_RC_PORT_READY_BASE,
	/* lane configuration 1: x2, (port 1 unused), x1, x1, x1, x1 */
	.lane_start = { 0, 1, 2, 3, 4, 5 },
};

static const struct apple_h9p_hw apple_h9p_hw_s8003 = {
	.s800x = &apple_s8003_regs,
	.parse = apple_s8003_parse,
	.setup_common = apple_s8003_setup_common,
	.setup_ports = apple_s8003_setup_ports,
	.port_down = apple_s8003_port_down,
	.resume_port = apple_s8003_resume_port,
	.recover_port = apple_s8003_setup_endpoint_port,
	.nvme_mode_ports = BIT(0),
	.link_settle_ms = 100,
	.has_phy = true,
	.has_phy_ip = true,
	.has_nvmmu = true,
	.phy_tunables = H9P_TUNABLES(s8003_phy_tunables),
	.common_tunables = H9P_TUNABLES(s8003_rc_common_tunables),
	.config_tunables = H9P_TUNABLES(s8003_config_tunables),
	.port_tunables = H9P_TUNABLES(s8003_port_tunables),
	/* AppleNVMeMMU on S8003 polls the init bit itself */
	.nvmmu_init_busy = H9P_NVMMU_TCB_CTRL_INIT,
	.nvmmu_inv_fifo = true,
	.nvmmu_optional = true,
	.no_port_irqs = true,
};

static const struct apple_h9p_hw apple_h9p_hw_s8001 = {
	.num_ports = 6,
	.s800x = &apple_s8001_regs,
	.parse = apple_s8001_parse,
	.setup_common = apple_s8003_setup_common,
	.setup_ports = apple_s8003_setup_ports,
	.port_down = apple_s8003_port_down,
	.resume_port = apple_s8003_resume_port,
	.recover_port = apple_s8003_setup_endpoint_port,
	.nvme_mode_ports = BIT(0),
	.link_settle_ms = 100,
	.has_phy = true,
	.has_phy_ip = true,
	.has_nvmmu = true,
	.phy_tunables = H9P_TUNABLES(s8001_phy_tunables),
	.common_tunables = H9P_TUNABLES(s8001_rc_common_tunables),
	.config_tunables = H9P_TUNABLES(s8001_config_tunables),
	.port_tunables = H9P_TUNABLES(s8001_port_tunables),
	/* AppleNVMeMMU on S8001 polls the init bit and drains the FIFO */
	.nvmmu_init_busy = H9P_NVMMU_TCB_CTRL_INIT,
	.nvmmu_inv_fifo = true,
	.nvmmu_optional = true,
	.no_port_irqs = true,
};

/*
 * The S8000 runs AppleS8003PCIe's sequence without the phy-ip lane init (iOS
 * AppleS8000PCIe overrides nothing else but the rc+0x114 write of the common
 * init, which this driver does at port power-up for both).
 */
static const struct apple_h9p_hw apple_h9p_hw_s8000 = {
	.s800x = &apple_s8003_regs,
	.parse = apple_s8003_parse,
	.setup_common = apple_s8003_setup_common,
	.setup_ports = apple_s8003_setup_ports,
	.port_down = apple_s8003_port_down,
	.resume_port = apple_s8003_resume_port,
	.recover_port = apple_s8003_setup_endpoint_port,
	.nvme_mode_ports = BIT(0),
	.link_settle_ms = 100,
	.has_phy = true,
	.has_nvmmu = true,
	.phy_tunables = H9P_TUNABLES(s8000_phy_tunables),
	.common_tunables = H9P_TUNABLES(s8003_rc_common_tunables),
	.config_tunables = H9P_TUNABLES(s8000_config_tunables),
	.port_tunables = H9P_TUNABLES(s8003_port_tunables),
	.nvmmu_init_busy = H9P_NVMMU_TCB_CTRL_INIT,
	.nvmmu_inv_fifo = true,
	.nvmmu_optional = true,
	.no_port_irqs = true,
};

static const struct of_device_id apple_h9p_pcie_of_match[] = {
	{ .compatible = "apple,s8000-pcie", .data = &apple_h9p_hw_s8000 },
	{ .compatible = "apple,s8001-pcie", .data = &apple_h9p_hw_s8001 },
	{ .compatible = "apple,s8003-pcie", .data = &apple_h9p_hw_s8003 },
	{ .compatible = "apple,t8011-pcie", .data = &apple_h9p_hw_t8011 },
	{ .compatible = "apple,j172-pcie", .data = &apple_h9p_hw_j172 },
	{ .compatible = "apple,t8015-pcie", .data = &apple_h9p_hw_t8015 },
	{ .compatible = "apple,t8010-pcie", .data = &apple_h9p_hw_t8010 },
	{ .compatible = "apple,t7000-pcie", .data = &apple_h9p_hw_t7000 },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_h9p_pcie_of_match);

static bool apple_t7000_port_is_on(struct apple_h9p_pcie *pcie,
				   unsigned int port)
{
	return readl(pcie->base_rc + T7000_RC_PORT_LINK_EN(port)) &
	       T7000_RC_PORT_LINK_EN_BIT;
}

/*
 * kexec on S8000/S8001/S8003 and T7000/T7001: hand the next kernel the
 * controller as close to a cold boot as possible. Without this the ports stay
 * trained and powered (and endpoints stay running) and the next kernel's probe
 * hangs or fails link training. Every port goes down the way suspend takes it
 * with root routing blocked first, and the endpoints lose power, so the next
 * probe powers them up fresh. There is no storage handover: the warm profile
 * runs without NVMe on S8000/S8003, and T7000/T7001 storage is on ASP.
 */
static void apple_h9p_pcie_shutdown(struct platform_device *pdev)
{
	struct apple_h9p_pcie *pcie = apple_h9p_pcie_lookup(&pdev->dev);
	bool is_s8003, is_t7000;
	unsigned int port;
	u32 ports;

	if (!kexec_in_progress || !pcie)
		return;

	is_s8003 = pcie->hw->setup_ports == apple_s8003_setup_ports;
	is_t7000 = pcie->hw->port_down == apple_t7000_port_down;
	if (!is_s8003 && !is_t7000)
		return;

	flush_work(&pcie->recover_work);
	cancel_delayed_work_sync(&pcie->late_work);
	guard(mutex)(&pcie->slot_lock);
	ports = pcie->enabled_ports;
	WRITE_ONCE(pcie->enabled_ports, 0);
	for (port = 0; port < pcie->num_ports; port++) {
		void __iomem *cfg = pcie->base_config + port * H9P_CFG_PORT_STRIDE;

		if (!(ports & BIT(port)))
			continue;
		if (is_s8003 ? apple_s8003_port_is_on(pcie, port) :
			       apple_t7000_port_is_on(pcie, port)) {
			writew(0, cfg + PCI_COMMAND);
			h9p_rmw(cfg + PCI_PRIMARY_BUS, GENMASK(23, 8), 0);
		}
		pcie->hw->port_down(pcie, port);
	}
	apple_h9p_pcie_pwrctrl_power_off(pcie);
	dev_info(pcie->dev, "kexec: ports down, endpoints off\n");
}

static struct platform_driver apple_h9p_pcie_driver = {
	.probe = apple_h9p_pcie_probe,
	.shutdown = apple_h9p_pcie_shutdown,
	.driver = {
		.name = "pcie-apple-h9p",
		.of_match_table = apple_h9p_pcie_of_match,
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&apple_h9p_pcie_pm_ops),
	},
};
module_platform_driver(apple_h9p_pcie_driver);

MODULE_DESCRIPTION("Apple H8P/H9P (S8000/S8003/T8010) and T7000 PCIe host bridge driver");
MODULE_LICENSE("GPL");
