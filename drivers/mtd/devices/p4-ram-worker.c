/* SPDX-License-Identifier: GPL-2.0-only */
typedef unsigned int u32;
#define BIT(x) (1u << (x))
#define NOR_SECTION __attribute__((noinline, used, section(".text.nor")))
#define FLASH_SPI0 0x5008c000u
#define FLASH_SPI1 0x5008d000u
#define CMD             0x00
#define ADDR            0x04
#define CTRL            0x08
#define CLOCK           0x14
#define USER            0x18
#define USER1           0x1c
#define USER2           0x20
#define MOSI_DLEN       0x24
#define MISO_DLEN       0x28
#define MISC            0x34
#define CACHE_FCTRL     0x3c
#define FIFO            0x58
#define FLASH_SUS_CTRL  0x9c
#define DDR             0xd4
#define TIMING_CALI     0x180
#define P4_L2_CACHE_CTRL 0x3ff10270u
#define ROM_RESET 0x4fc00094u
#define ROM_WB_ALL 0x4fc00414u
#define ROM_SUSPEND_L2 0x4fc00508u
#define ROM_RESUME_L2 0x4fc0050cu
#define CACHE_MAP_L1D BIT(4)
#define CACHE_MAP_L2 BIT(5)
#define PREDICT (BIT(4) | BIT(5) | BIT(12))

struct p4_nor_ram_call {
	volatile u32 state, release, exited;
	u32 opcode, offset, length;
	u32 data[16];
};

static inline __attribute__((always_inline)) void barrier(void)
{
	__asm__ volatile("fence iorw, iorw" ::: "memory");
}
static inline __attribute__((always_inline)) u32 cycle(void)
{
	u32 t;
	__asm__ volatile("csrr %0, cycle" : "=r"(t));
	return t;
}
static inline __attribute__((always_inline)) volatile u32 *spi(u32 reg)
{
	return (volatile u32 *)(FLASH_SPI1 + reg);
}
static inline __attribute__((always_inline)) u32 disable_predict(void)
{
	u32 saved;
	__asm__ volatile("csrrc %0, 0x7c1, %1\nfence.i" : "=r"(saved) : "r"(PREDICT) : "memory");
	return saved & PREDICT;
}
static inline __attribute__((always_inline)) void restore_predict(u32 saved)
{
	__asm__ volatile("fence.i\ncsrs 0x7c1, %0" :: "r"(saved) : "memory");
}

static NOR_SECTION __attribute__((noreturn)) void fatal_reset(void)
{
	((void (*)(void))ROM_RESET)();
	for (;;)
		__asm__ volatile("wfi" ::: "memory");
}

static NOR_SECTION void wait_cmd(void)
{
	u32 start = cycle();
	while (*spi(CMD))
		if ((u32)(cycle() - start) > 4000000u)
			fatal_reset();
}

static NOR_SECTION void spi_command(u32 opcode, u32 address, u32 length, u32 mode, u32 address_bits)
{
	*spi(CACHE_FCTRL) = (*spi(CACHE_FCTRL) & ~BIT(1)) |
			    (address_bits == 32 ? BIT(1) : 0);
	*spi(USER) = BIT(31) | (address_bits ? BIT(30) : 0) | mode;
	*spi(USER1) = address_bits ? (address_bits - 1) << 26 : 0;
	*spi(USER2) = (7u << 28) | opcode;
	*spi(ADDR) = address;
	*spi(MISO_DLEN) = mode == BIT(28) ? length * 8 - 1 : 0;
	*spi(MOSI_DLEN) = mode == BIT(27) ? length * 8 - 1 : 0;
	barrier();
	*spi(CMD) = BIT(18);
	wait_cmd();
	barrier();
}

static NOR_SECTION u32 flash_ready(void)
{
	u32 status, start = cycle();

	do {
		spi_command(0x05, 0, 1, BIT(28), 0);
		status = *spi(FIFO) & 0xff;
		/* >= 1.2 seconds even at 360 MHz. Never reopen XIP to a busy chip. */
		if ((u32)(cycle() - start) > 450000000u)
			fatal_reset();
	} while (status & BIT(0));
	return status;
}

NOR_SECTION int p4_nor_worker(struct p4_nor_ram_call *call)
{
	u32 cs, ctrl, clock, fctrl, addr, user, user1, user2, mosi, miso, sus;
	u32 cali, qpi, qpi_rp;
	u32 predictor, autoload, words, addr_bits, i;
	int ret = -5;

	/* Noncoherent DMA accesses PSRAM independently. If DMA has been
	 * routed through this L2 instead, do not change its state.
	 */
	if (!(*(volatile u32 *)P4_L2_CACHE_CTRL & BIT(4)) || (*spi(DDR) & BIT(0)))
		return -95;
	predictor = disable_predict();
	/* Official ESP-IDF ext-memory cache guard first drains dirty L1D. */
	if (((int (*)(u32))ROM_WB_ALL)(CACHE_MAP_L1D | CACHE_MAP_L2))
		goto prediction;
	autoload = ((u32 (*)(void))ROM_SUSPEND_L2)();
	wait_cmd();
	cs = *spi(MISC); ctrl = *spi(CTRL); clock = *spi(CLOCK);
	fctrl = *spi(CACHE_FCTRL); addr = *spi(ADDR); user = *spi(USER);
	user1 = *spi(USER1); user2 = *spi(USER2); mosi = *spi(MOSI_DLEN);
	miso = *spi(MISO_DLEN); sus = *spi(FLASH_SUS_CTRL);
	cali = *spi(TIMING_CALI);
	qpi = (*(volatile u32 *)(FLASH_SPI0 + CTRL) & BIT(8)) != 0;
	qpi_rp = ((*(volatile u32 *)(FLASH_SPI0 + USER1) & 0x3fu) >= 7u) ? 0x20u :
		 ((*(volatile u32 *)(FLASH_SPI0 + USER1) & 0x3fu) >= 5u) ? 0x10u : 0x00u;
	*spi(MISC) = (cs | BIT(1)) & ~(BIT(0) | BIT(10));
	*spi(CLOCK) = (15u << 16) | (7u << 8) | 15u;
	*spi(TIMING_CALI) = cali & ~(BIT(1) | (7u << 2));
	*(volatile u32 *)(FLASH_SPI0 + TIMING_CALI) |= BIT(6);
	*spi(FLASH_SUS_CTRL) = sus & ~(BIT(4) | BIT(5));
	if (qpi) {
		/* Exit QPI (FFh in 4-bit cmd mode) before 1-1-1 SPI1 commands. */
		*spi(CTRL) = BIT(8) | BIT(21);
		spi_command(0xff, 0, 0, 0, 0);
	}
	/* IDF bootloader_flash_execute_command_common(): hold WP high on 1-1-1 cmd. */
	*spi(CTRL) = BIT(21);
	*spi(CACHE_FCTRL) = fctrl & ~(BIT(1) | BIT(6) | BIT(7) | BIT(8));
	addr_bits = call->offset >= 0x1000000u ? 32 : 24;
	words = (call->length + 3) / 4;
	if (call->opcode == 0x9f) {
		flash_ready();
		spi_command(0x9f, 0, 3, BIT(28), 0);
		call->data[0] = *spi(FIFO);
		ret = 0;
		goto restore;
	}
	if (call->opcode == 0x13) {
		flash_ready();
		spi_command(0x13, call->offset, call->length, BIT(28), 32);
		for (i = 0; i < words; i++)
			call->data[i] = *spi(FIFO + 4*i);
		ret = 0;
		goto restore;
	}
	flash_ready();
	spi_command(0x06, 0, 0, 0, 0);
	spi_command(0x05, 0, 1, BIT(28), 0);
	if (!(*spi(FIFO) & BIT(1)))
		goto restore;
	if (call->opcode == 0x12 || call->opcode == 0x02) {
		for (i = 0; i < words; i++)
			*spi(FIFO + 4*i) = call->data[i];
		spi_command(call->opcode, call->offset, call->length, BIT(27), addr_bits);
	} else {
		spi_command(call->opcode, call->offset, 0, 0, addr_bits);
	}
	if (flash_ready() & BIT(1))
		spi_command(0x04, 0, 0, 0, 0);
	else
		ret = 0;
restore:
	if (qpi) {
		/* Re-enter QPI (38h in 1-1-1) and restore dummy clocks (C0h in 4-4-4). */
		*spi(CTRL) = BIT(21);
		*spi(CACHE_FCTRL) = fctrl & ~(BIT(1) | BIT(6) | BIT(7) | BIT(8));
		spi_command(0x38, 0, 0, 0, 0);
		*spi(CTRL) = BIT(8) | BIT(21);
		*spi(CACHE_FCTRL) = (fctrl & ~BIT(1)) | BIT(7);
		*spi(FIFO) = qpi_rp;
		spi_command(0xc0, 0, 1, BIT(27), 0);
	}
	*spi(TIMING_CALI) = cali;
	*(volatile u32 *)(FLASH_SPI0 + TIMING_CALI) |= BIT(6);
	*spi(MISC) = cs; *spi(CTRL) = ctrl; *spi(CLOCK) = clock;
	*spi(CACHE_FCTRL) = fctrl; *spi(ADDR) = addr; *spi(USER) = user;
	*spi(USER1) = user1; *spi(USER2) = user2; *spi(MOSI_DLEN) = mosi;
	*spi(MISO_DLEN) = miso; *spi(FLASH_SUS_CTRL) = sus;
	barrier();
	((void (*)(u32))ROM_RESUME_L2)(autoload);
	barrier();
prediction:
	restore_predict(predictor);
	return ret;
}

NOR_SECTION void p4_nor_peer(struct p4_nor_ram_call *call)
{
	u32 predictor = disable_predict();

	call->state = 1;
	barrier();
	while (!call->release)
		__asm__ volatile("nop" ::: "memory");
	restore_predict(predictor);
	call->exited = 1;
	barrier();
}
