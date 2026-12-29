// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif pinctrl, GPIO matrix, IO_MUX, and GPIO IRQ driver
 * (ESP32-P4 and ESP32-S31).
 *
 * IO_MUX bit definitions and GPIO_OUT* registers are identical across both
 * SoCs; GPIO bank offsets differ and are parameterized via
 * struct espressif_pinctrl_layout (verified against ESP-IDF a602e67b).
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/machine.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#ifdef CONFIG_PINCTRL_ESPRESSIF
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <dt-bindings/pinctrl/esp32s31-pinmux.h>
#include "core.h"
#include "pinconf.h"
#include "pinmux.h"
#endif

#include "pinctrl-utils.h"

#define ESP_MAX_GPIO_NR			64

/* GPIO_OUT* offsets are identical on ESP32-P4 and ESP32-S31. */
#define GPIO_OUT_W1TS			0x008
#define GPIO_OUT_W1TC			0x00c
#define GPIO_OUT1_W1TS			0x014
#define GPIO_OUT1_W1TC			0x018
#define GPIO_CLOCK_GATE_EN		BIT(0)

#define GPIO_PIN_PAD_DRIVER		BIT(2)
#define GPIO_PIN_INT_TYPE		GENMASK(9, 7)
#define GPIO_PIN_WAKEUP_ENABLE		BIT(10)
#define GPIO_PIN_INT_ENA		GENMASK(17, 13)
#define GPIO_PIN_INT0_ENA		BIT(13)

#define GPIO_FUNC_IN_SEL		GENMASK(7, 0)
#define GPIO_FUNC_IN_INV		BIT(8)

#define GPIO_FUNC_OUT_SEL		GENMASK(8, 0)
#define GPIO_FUNC_OUT_INV		BIT(9)
#define GPIO_FUNC_OUT_OEN_SEL		BIT(10)
#define GPIO_FUNC_OUT_OEN_INV		BIT(11)

/* IO_MUX per-pad bitfield layout is identical on ESP32-P4 and ESP32-S31. */
#define IOMUX_SLP_OE			BIT(0)
#define IOMUX_SLP_SEL			BIT(1)
#define IOMUX_SLP_PD			BIT(2)
#define IOMUX_SLP_PU			BIT(3)
#define IOMUX_SLP_IE			BIT(4)
#define IOMUX_SLP_DRV			GENMASK(6, 5)
#define IOMUX_FUN_PD			BIT(7)
#define IOMUX_FUN_PU			BIT(8)
#define IOMUX_FUN_IE			BIT(9)
#define IOMUX_FUN_DRV			GENMASK(11, 10)
#define IOMUX_MCU_SEL			GENMASK(14, 12)
#define IOMUX_FILTER_EN			BIT(15)
#define IOMUX_HYS_EN			BIT(16)
#define IOMUX_HYS_SEL			BIT(17)
#define IOMUX_GPIO_FUNC			1

enum esp_gpio_irq_type {
	ESP_GPIO_INTR_DISABLE = 0,
	ESP_GPIO_INTR_POSEDGE = 1,
	ESP_GPIO_INTR_NEGEDGE = 2,
	ESP_GPIO_INTR_ANYEDGE = 3,
	ESP_GPIO_INTR_LOW_LEVEL = 4,
	ESP_GPIO_INTR_HIGH_LEVEL = 5,
};

struct espressif_pinctrl_layout {
	unsigned int ngpio;
	u64 valid_mask;
	u16 enable;
	u16 enable_set;
	u16 enable_clr;
	u16 enable1;
	u16 enable1_set;
	u16 enable1_clr;
	u16 in;
	u16 in1;
	u16 status_w1tc;
	u16 status1_w1tc;
	u16 int0;
	u16 int0_1;
	u16 pin_base;
	u16 func_in_base;
	u16 func_out_base;
	u16 clock_gate;
	u16 iomux_base_off;
	u32 func_in_matrix_bit;
	bool has_lp_iomux;
	bool has_cnnt_pad_ctrl;
	bool force_input_on_irq_type;
	const struct irq_chip *irq_chip;
};

struct esp_pinctrl {
	struct device *dev;
	const struct espressif_pinctrl_layout *layout;
	void __iomem *gpio;
	void __iomem *iomux;
	void __iomem *lp_iomux;
	void __iomem *cnnt_pad_base;
	raw_spinlock_t lock;
	struct mutex groups_lock;

	struct pinctrl_dev *pctldev;
	struct pinctrl_desc pdesc;
	struct pinctrl_pin_desc *pins;

	struct gpio_chip gc;
	DECLARE_BITMAP(armed_outputs, ESP_MAX_GPIO_NR);
	u8 irq_types[ESP_MAX_GPIO_NR];
	u8 mux_function[ESP_MAX_GPIO_NR];
	u8 gmac_dedicated_users;
	u8 sdio_dedicated_users;
};

static u64 esp_bitmap_to_u64(const unsigned long *bitmap)
{
#if BITS_PER_LONG == 64
	return bitmap[0];
#else
	return bitmap[0] | (u64)bitmap[1] << 32;
#endif
}

static bool esp_valid_pin(const struct esp_pinctrl *pc, unsigned int pin)
{
	return pin < pc->layout->ngpio &&
	       (pc->layout->valid_mask & BIT_ULL(pin));
}

static void __iomem *esp_pin_reg(const struct esp_pinctrl *pc, unsigned int pin)
{
	return pc->gpio + pc->layout->pin_base + pin * sizeof(u32);
}

static void __iomem *esp_iomux_reg(const struct esp_pinctrl *pc, unsigned int pin)
{
	return pc->iomux + pc->layout->iomux_base_off + pin * sizeof(u32);
}

static void __iomem *esp_in_sel_reg(const struct esp_pinctrl *pc,
				    unsigned int signal)
{
	return pc->gpio + pc->layout->func_in_base + signal * sizeof(u32);
}

static void __iomem *esp_out_sel_reg(const struct esp_pinctrl *pc,
				     unsigned int pin)
{
	return pc->gpio + pc->layout->func_out_base + pin * sizeof(u32);
}

static void esp_update_bits(struct esp_pinctrl *pc, void __iomem *reg,
			    u32 mask, u32 value)
{
	unsigned long flags;
	u32 tmp;

	raw_spin_lock_irqsave(&pc->lock, flags);
	tmp = readl(reg);
	tmp = (tmp & ~mask) | (value & mask);
	writel(tmp, reg);
	raw_spin_unlock_irqrestore(&pc->lock, flags);
}

static int esp_gpio_init_valid_mask(struct gpio_chip *gc,
				    unsigned long *valid_mask,
				    unsigned int ngpios)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned long hw_valid[BITS_TO_LONGS(ESP_MAX_GPIO_NR)];

	/* Preserve gpio-reserved-ranges already applied by gpiolib. */
	bitmap_from_u64(hw_valid, pc->layout->valid_mask);
	bitmap_and(valid_mask, valid_mask, hw_valid, ngpios);
	return 0;
}

static void esp_gpio_irq_init_valid_mask(struct gpio_chip *gc,
					 unsigned long *valid_mask,
					 unsigned int ngpios)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);

	bitmap_from_u64(valid_mask, pc->layout->valid_mask);
}

static int esp_gpio_get(struct gpio_chip *gc, unsigned int pin)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u16 reg = pin >= 32 ? pc->layout->in1 : pc->layout->in;

	return !!(readl(pc->gpio + reg) & BIT(pin % 32));
}

static int esp_gpio_set(struct gpio_chip *gc, unsigned int pin, int value)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u16 reg;

	if (pin >= 32)
		reg = value ? GPIO_OUT1_W1TS : GPIO_OUT1_W1TC;
	else
		reg = value ? GPIO_OUT_W1TS : GPIO_OUT_W1TC;
	writel(BIT(pin % 32), pc->gpio + reg);
	return 0;
}

static int esp_gpio_get_direction(struct gpio_chip *gc, unsigned int pin)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u16 reg = pin >= 32 ? pc->layout->enable1 : pc->layout->enable;

	return readl(pc->gpio + reg) & BIT(pin % 32) ?
		GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int esp_gpio_direction_input(struct gpio_chip *gc, unsigned int pin)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u16 reg = pin >= 32 ? pc->layout->enable1_clr : pc->layout->enable_clr;

	writel(BIT(pin % 32), pc->gpio + reg);
	esp_update_bits(pc, esp_iomux_reg(pc, pin), IOMUX_FUN_IE, IOMUX_FUN_IE);
	return 0;
}

static int esp_gpio_direction_output(struct gpio_chip *gc, unsigned int pin,
				     int value)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u16 reg = pin >= 32 ? pc->layout->enable1_set : pc->layout->enable_set;

	/*
	 * Open-source is emulated by gpiolib by switching between input and
	 * push-pull high. Clear PAD_DRIVER in case a prior open-drain user
	 * left it set.
	 */
	if (gpiochip_line_is_open_source(gc, pin))
		esp_update_bits(pc, esp_pin_reg(pc, pin),
				GPIO_PIN_PAD_DRIVER, 0);

	esp_gpio_set(gc, pin, value);
	writel(BIT(pin % 32), pc->gpio + reg);
	return 0;
}

static int esp_gpio_get_multiple(struct gpio_chip *gc,
				 unsigned long *mask, unsigned long *bits)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u64 values = readl(pc->gpio + pc->layout->in);

	values |= (u64)readl(pc->gpio + pc->layout->in1) << 32;
	bitmap_from_u64(bits, values & esp_bitmap_to_u64(mask));
	return 0;
}

static int esp_gpio_set_multiple(struct gpio_chip *gc,
				 unsigned long *mask, unsigned long *bits)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	u64 m = esp_bitmap_to_u64(mask);
	u64 b = esp_bitmap_to_u64(bits);

	writel((u32)(m & b), pc->gpio + GPIO_OUT_W1TS);
	writel((u32)(m & ~b), pc->gpio + GPIO_OUT_W1TC);
	writel((u32)((m & b) >> 32), pc->gpio + GPIO_OUT1_W1TS);
	writel((u32)((m & ~b) >> 32), pc->gpio + GPIO_OUT1_W1TC);
	return 0;
}

static void esp_gpio_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);
	u16 reg = pin >= 32 ? pc->layout->status1_w1tc :
			      pc->layout->status_w1tc;

	writel(BIT(pin % 32), pc->gpio + reg);
}

static void esp_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);

	esp_update_bits(pc, esp_pin_reg(pc, pin), GPIO_PIN_INT_ENA, 0);
	gpiochip_disable_irq(gc, pin);
}

static void esp_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, pin);
	esp_update_bits(pc, esp_iomux_reg(pc, pin), IOMUX_FUN_IE, IOMUX_FUN_IE);
	esp_update_bits(pc, esp_pin_reg(pc, pin),
			GPIO_PIN_INT_ENA, GPIO_PIN_INT0_ENA);
}

static int esp_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);
	u32 hw;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_RISING:
		hw = ESP_GPIO_INTR_POSEDGE;
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_EDGE_FALLING:
		hw = ESP_GPIO_INTR_NEGEDGE;
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_EDGE_BOTH:
		hw = ESP_GPIO_INTR_ANYEDGE;
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_LEVEL_LOW:
		hw = ESP_GPIO_INTR_LOW_LEVEL;
		irq_set_handler_locked(d, handle_level_irq);
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		hw = ESP_GPIO_INTR_HIGH_LEVEL;
		irq_set_handler_locked(d, handle_level_irq);
		break;
	default:
		return -EINVAL;
	}

	if (pc->layout->force_input_on_irq_type) {
		u16 clr = pin >= 32 ? pc->layout->enable1_clr :
				      pc->layout->enable_clr;

		/* The pad must be a GPIO-matrix input for the IRQ to see it. */
		writel(BIT(pin % 32), pc->gpio + clr);
		esp_update_bits(pc, esp_iomux_reg(pc, pin),
				IOMUX_MCU_SEL | IOMUX_SLP_SEL | IOMUX_FUN_IE,
				FIELD_PREP(IOMUX_MCU_SEL, IOMUX_GPIO_FUNC) |
				IOMUX_FUN_IE);
	}

	pc->irq_types[pin] = hw;
	esp_update_bits(pc, esp_pin_reg(pc, pin),
			GPIO_PIN_INT_TYPE, FIELD_PREP(GPIO_PIN_INT_TYPE, hw));
	esp_gpio_irq_ack(d);
	return 0;
}

static void esp_gpio_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long pending_bm[BITS_TO_LONGS(ESP_MAX_GPIO_NR)];
	unsigned int pin;
	u64 pending;

	chained_irq_enter(chip, desc);
	pending = readl(pc->gpio + pc->layout->int0);
	pending |= (u64)readl(pc->gpio + pc->layout->int0_1) << 32;
	pending &= pc->layout->valid_mask;
	bitmap_from_u64(pending_bm, pending);
	for_each_set_bit(pin, pending_bm, pc->layout->ngpio)
		generic_handle_domain_irq(gc->irq.domain, pin);
	chained_irq_exit(chip, desc);
}

#ifdef CONFIG_PINCTRL_ESP32P4_PERIPHERAL

/* TRM ch.11 LP IOMUX PADn - release LP mux when HP takes pads 7/8. */
#define LP_PAD(n)			(8 + 4 * (n))
#define LP_PAD_MUX			BIT(4)

#define P4_GPIO_NR			57
#define P4_GPIO_OUT_SW_EN		BIT(10)
#define P4_GPIO_OUT_SW			256
#define P4_GPIO_INPUT_LOW		0x3e
#define P4_GPIO_INPUT_HIGH		0x3f
#define P4_USB_FS_IDDIG			110
#define P4_USB_FS_AVALID		111
#define P4_USB_FS_BVALID		112
#define P4_USB_FS_VBUSVALID		113
#define P4_SIGNAL_NONE			(-1)

struct p4_route {
	int in, out;
	bool open_drain, pull_up;
	bool input;
	unsigned int in_alt; /* Second input signal, or zero if unused. */
};

struct p4_group {
	const char *name;
	const unsigned int *pins;
	const struct p4_route *routes;
	unsigned int npins;
	bool iomux;
	u8 iomux_func;
	bool usbfs_device;
	bool arm_output;
};

static const unsigned int display_i2c_pins[] = { 7, 8 };
static const struct p4_route i2c0_routes[] = {
	{ 69, 69, true, true },
	{ 68, 68, true, true },
};
static const struct p4_route i2c1_routes[] = {
	{ 71, 71, true, true },
	{ 70, 70, true, true },
};

static const unsigned int i3c_header_pins[] = { 4, 5 };
static const struct p4_route i3c_mst_routes[] = {
	{ 135, 135, false, true },
	{ 134, 134, false, true },
};
static const struct p4_route i3c_legacy_routes[] = {
	{ 135, 135, true, true },
	{ 134, 134, true, true },
};

static const unsigned int gpspi_pins[] = { 20, 21, 22, 23 };
static const struct p4_route gpspi2_routes[] = {
	{ P4_SIGNAL_NONE, 53 },
	{ P4_SIGNAL_NONE, 55 },
	{ 54, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, 62, false, true },
};
static const struct p4_route gpspi3_routes[] = {
	{ P4_SIGNAL_NONE, 47 },
	{ P4_SIGNAL_NONE, 49 },
	{ 48, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, 52, false, true },
};

static const unsigned int gpspi_loop_pins[] = { 20, 21, 23 };
static const struct p4_route gpspi2_loop_routes[] = {
	{ P4_SIGNAL_NONE, 53 },
	{ 54, 55 },
	{ P4_SIGNAL_NONE, 62, false, true },
};
static const struct p4_route gpspi3_loop_routes[] = {
	{ P4_SIGNAL_NONE, 47 },
	{ 48, 49 },
	{ P4_SIGNAL_NONE, 52, false, true },
};

static const unsigned int uart_pins[] = { 4, 5 };
static const unsigned int uart_loop_pin[] = { 3 };
static const struct p4_route uart1_routes[] = {
	{ P4_SIGNAL_NONE, 13 }, { 13, P4_SIGNAL_NONE },
};
static const struct p4_route uart1_loop[] = { { 13, 13 } };
static const struct p4_route uart2_routes[] = {
	{ P4_SIGNAL_NONE, 16 }, { 16, P4_SIGNAL_NONE },
};
static const struct p4_route uart2_loop[] = { { 16, 16 } };
static const struct p4_route uart3_routes[] = {
	{ P4_SIGNAL_NONE, 19 }, { 19, P4_SIGNAL_NONE },
};
static const struct p4_route uart3_loop[] = { { 19, 19 } };
static const struct p4_route uart4_routes[] = {
	{ P4_SIGNAL_NONE, 22 }, { 22, P4_SIGNAL_NONE },
};
static const struct p4_route uart4_loop[] = { { 22, 22 } };

static const unsigned int sdmmc0_pins[] = { 43, 44, 39, 40, 41, 42 };
static const struct p4_route sdmmc0_routes[] = {
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, false, true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, false, true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, false, true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, false, true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, false, true },
};

static const unsigned int sdmmc1_pins[] = { 18, 19, 14, 15, 16, 17 };
static const struct p4_route sdmmc1_routes[] = {
	{ P4_SIGNAL_NONE, 0 },
	{ 1, 1, false, true },
	{ 2, 2, false, true },
	{ 3, 3, false, true },
	{ 4, 4, false, true },
	{ 5, 5, false, true },
};

static const unsigned int emac_rmii_pins[] = { 50, 28, 29, 30, 49, 34, 35 };
static const struct p4_route emac_rmii_routes[] = {
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, .input = true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, .input = true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, .input = true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE, .input = true },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
};

static const unsigned int emac_mdio_pins[] = { 31, 52 };
static const struct p4_route emac_mdio_routes[] = {
	{ P4_SIGNAL_NONE, 108 },
	{ 107, 109 },
};

static const unsigned int i2s_codec_pins[] = { 13, 12, 10, 11, 9 };
static const struct p4_route i2s0_routes[] = {
	{ P4_SIGNAL_NONE, 26 },
	{ 25, P4_SIGNAL_NONE, .in_alt = 29 },
	{ 27, P4_SIGNAL_NONE, .in_alt = 30 },
	{ 28, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, 28 },
};
static const struct p4_route i2s1_routes[] = {
	{ P4_SIGNAL_NONE, 32 },
	{ 31, P4_SIGNAL_NONE, .in_alt = 35 },
	{ 33, P4_SIGNAL_NONE, .in_alt = 36 },
	{ 34, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, 34 },
};
static const struct p4_route i2s2_routes[] = {
	{ P4_SIGNAL_NONE, 38 },
	{ 37, P4_SIGNAL_NONE, .in_alt = 41 },
	{ 39, P4_SIGNAL_NONE, .in_alt = 42 },
	{ 40, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, 40 },
};

static const unsigned int pcnt0_pins[] = { 2 };
static const struct p4_route pcnt0_routes[] = { { 141, P4_SIGNAL_NONE } };

static const unsigned int ledc0_pins[] = { 3 };
static const struct p4_route ledc0_routes[] = { { P4_SIGNAL_NONE, 126 } };

static const unsigned int mcpwm_pins[] = { 3 };
static const struct p4_route mcpwm0_routes[] = { { P4_SIGNAL_NONE, 89 } };
static const struct p4_route mcpwm1_routes[] = { { P4_SIGNAL_NONE, 95 } };

static const unsigned int rmt_pins[] = { 3 };
static const struct p4_route rmt_routes[] = { { 246, 246 } };

static const unsigned int twai_pins[] = { 3 };
static const struct p4_route twai0_routes[] = { { 80, 80 } };
static const struct p4_route twai1_routes[] = { { 83, 83 } };
static const struct p4_route twai2_routes[] = { { 86, 86 } };

static const unsigned int adc1_header_pins[] = { 20, 21, 22, 23 };
static const struct p4_route adc1_header_routes[] = {
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
	{ P4_SIGNAL_NONE, P4_SIGNAL_NONE },
};

static const unsigned int parlio_loop_pins[] = { 4, 3, 5, 20, 21 };
static const struct p4_route parlio_loop_routes[] = {
	{ 186, 187 },
	{ 188, 188 }, { 189, 189 }, { 190, 190 }, { 191, 191 },
};

static const struct p4_group p4_groups[] = {
	{ .name = "usbfs-device", .usbfs_device = true },
	{ "adc1-header", adc1_header_pins, adc1_header_routes,
	  ARRAY_SIZE(adc1_header_pins) },
	{ "parlio-loopback", parlio_loop_pins, parlio_loop_routes,
	  ARRAY_SIZE(parlio_loop_pins) },
	{ "i3c-master", i3c_header_pins, i3c_mst_routes, ARRAY_SIZE(i3c_header_pins) },
	{ "i3c-legacy", display_i2c_pins, i3c_legacy_routes, ARRAY_SIZE(display_i2c_pins) },
	{ "i2c1", display_i2c_pins, i2c1_routes, ARRAY_SIZE(display_i2c_pins) },
	{ "i2c0", display_i2c_pins, i2c0_routes, ARRAY_SIZE(display_i2c_pins) },
	{ "uart1", uart_pins, uart1_routes, ARRAY_SIZE(uart_pins) },
	{ "uart1-loopback", uart_loop_pin, uart1_loop, ARRAY_SIZE(uart_loop_pin) },
	{ "uart2", uart_pins, uart2_routes, ARRAY_SIZE(uart_pins) },
	{ "uart2-loopback", uart_loop_pin, uart2_loop, ARRAY_SIZE(uart_loop_pin) },
	{ "uart3", uart_pins, uart3_routes, ARRAY_SIZE(uart_pins) },
	{ "uart3-loopback", uart_loop_pin, uart3_loop, ARRAY_SIZE(uart_loop_pin) },
	{ "uart4", uart_pins, uart4_routes, ARRAY_SIZE(uart_pins) },
	{ "uart4-loopback", uart_loop_pin, uart4_loop, ARRAY_SIZE(uart_loop_pin) },
	{ "gpspi2", gpspi_pins, gpspi2_routes, ARRAY_SIZE(gpspi_pins) },
	{ "gpspi3", gpspi_pins, gpspi3_routes, ARRAY_SIZE(gpspi_pins) },
	{ "gpspi2-loopback", gpspi_loop_pins, gpspi2_loop_routes, ARRAY_SIZE(gpspi_loop_pins) },
	{ "gpspi3-loopback", gpspi_loop_pins, gpspi3_loop_routes, ARRAY_SIZE(gpspi_loop_pins) },
	{ "sdmmc0", sdmmc0_pins, sdmmc0_routes, ARRAY_SIZE(sdmmc0_pins), true },
	{ "sdmmc1", sdmmc1_pins, sdmmc1_routes, ARRAY_SIZE(sdmmc1_pins) },
	{ "emac-rmii", emac_rmii_pins, emac_rmii_routes,
	  ARRAY_SIZE(emac_rmii_pins), true, 3 },
	{ "emac-mdio", emac_mdio_pins, emac_mdio_routes,
	  ARRAY_SIZE(emac_mdio_pins) },
	{ "i2s0", i2s_codec_pins, i2s0_routes, ARRAY_SIZE(i2s_codec_pins) },
	{ "i2s1", i2s_codec_pins, i2s1_routes, ARRAY_SIZE(i2s_codec_pins) },
	{ "i2s2", i2s_codec_pins, i2s2_routes, ARRAY_SIZE(i2s_codec_pins) },
	{ "pcnt0", pcnt0_pins, pcnt0_routes, ARRAY_SIZE(pcnt0_pins) },
	{ "ledc0", ledc0_pins, ledc0_routes, ARRAY_SIZE(ledc0_pins),
	  .arm_output = true },
	{ "mcpwm0", mcpwm_pins, mcpwm0_routes, ARRAY_SIZE(mcpwm_pins),
	  .arm_output = true },
	{ "mcpwm1", mcpwm_pins, mcpwm1_routes, ARRAY_SIZE(mcpwm_pins),
	  .arm_output = true },
	{ "rmt-loopback", rmt_pins, rmt_routes, ARRAY_SIZE(rmt_pins) },
	{ "twai0-loopback", twai_pins, twai0_routes, ARRAY_SIZE(twai_pins),
	  .arm_output = true },
	{ "twai1-loopback", twai_pins, twai1_routes, ARRAY_SIZE(twai_pins),
	  .arm_output = true },
	{ "twai2-loopback", twai_pins, twai2_routes, ARRAY_SIZE(twai_pins),
	  .arm_output = true },
};

#define P4_PIN(n) PINCTRL_PIN(n, "GPIO" #n)
static const struct pinctrl_pin_desc p4_pins[] = {
	P4_PIN(0), P4_PIN(1), P4_PIN(2), P4_PIN(3), P4_PIN(4),
	P4_PIN(5), P4_PIN(6), P4_PIN(7), P4_PIN(8), P4_PIN(9),
	P4_PIN(10), P4_PIN(11), P4_PIN(12), P4_PIN(13), P4_PIN(14),
	P4_PIN(15), P4_PIN(16), P4_PIN(17), P4_PIN(18), P4_PIN(19),
	P4_PIN(20), P4_PIN(21), P4_PIN(22), P4_PIN(23), P4_PIN(24),
	P4_PIN(25), P4_PIN(26), P4_PIN(27), P4_PIN(28), P4_PIN(29),
	P4_PIN(30), P4_PIN(31), P4_PIN(32), P4_PIN(33), P4_PIN(34),
	P4_PIN(35), P4_PIN(36), P4_PIN(37), P4_PIN(38), P4_PIN(39),
	P4_PIN(40), P4_PIN(41), P4_PIN(42), P4_PIN(43), P4_PIN(44),
	P4_PIN(45), P4_PIN(46), P4_PIN(47), P4_PIN(48), P4_PIN(49),
	P4_PIN(50), P4_PIN(51), P4_PIN(52), P4_PIN(53), P4_PIN(54),
	P4_PIN(55), P4_PIN(56),
};

static int p4_group_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(p4_groups);
}

static const char *p4_group_name(struct pinctrl_dev *pctldev,
				 unsigned int selector)
{
	return p4_groups[selector].name;
}

static int p4_group_pins(struct pinctrl_dev *pctldev, unsigned int selector,
			 const unsigned int **pins, unsigned int *npins)
{
	*pins = p4_groups[selector].pins;
	*npins = p4_groups[selector].npins;
	return 0;
}

static int p4_function_groups(struct pinctrl_dev *pctldev, unsigned int selector,
			      const char * const **groups, unsigned int *ngroups)
{
	*groups = &p4_groups[selector].name;
	*ngroups = 1;
	return 0;
}

static int p4_dt_node_to_map(struct pinctrl_dev *pctldev, struct device_node *np,
			     struct pinctrl_map **map, unsigned int *nmaps)
{
	const char *name;
	unsigned int reserved = 0;
	int i, ret;

	*map = NULL;
	*nmaps = 0;
	ret = of_property_read_string(np, "function", &name);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(p4_groups); i++)
		if (!strcmp(name, p4_groups[i].name)) {
			ret = pinctrl_utils_reserve_map(pctldev, map, &reserved,
							nmaps, 1);
			if (ret)
				return ret;
			return pinctrl_utils_add_map_mux(pctldev, map, &reserved,
							 nmaps, name, name);
		}
	return -EINVAL;
}

static int p4_set_mux(struct pinctrl_dev *pctldev, unsigned int function,
		      unsigned int group)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	const struct espressif_pinctrl_layout *l = pc->layout;
	const struct p4_group *pg = &p4_groups[group];
	u32 val;
	int i;

	if (function != group)
		return -EINVAL;

	esp_update_bits(pc, pc->gpio + l->clock_gate,
			GPIO_CLOCK_GATE_EN, GPIO_CLOCK_GATE_EN);
	if (pg->usbfs_device) {
		writel(l->func_in_matrix_bit | P4_GPIO_INPUT_HIGH,
		       esp_in_sel_reg(pc, P4_USB_FS_IDDIG));
		writel(l->func_in_matrix_bit | P4_GPIO_INPUT_LOW,
		       esp_in_sel_reg(pc, P4_USB_FS_AVALID));
		writel(l->func_in_matrix_bit | P4_GPIO_INPUT_HIGH,
		       esp_in_sel_reg(pc, P4_USB_FS_BVALID));
		writel(l->func_in_matrix_bit | P4_GPIO_INPUT_HIGH,
		       esp_in_sel_reg(pc, P4_USB_FS_VBUSVALID));
		return 0;
	}

	for (i = 0; i < pg->npins; i++) {
		const struct p4_route *route = &pg->routes[i];
		unsigned int pin = pg->pins[i];
		void __iomem *mux = esp_iomux_reg(pc, pin);
		void __iomem *pad = esp_pin_reg(pc, pin);
		u16 clr = pin >= 32 ? l->enable1_clr : l->enable_clr;
		u16 set = pin >= 32 ? l->enable1_set : l->enable_set;

		clear_bit(pin, pc->armed_outputs);
		writel(BIT(pin % 32), pc->gpio + clr);
		writel(P4_GPIO_OUT_SW_EN | P4_GPIO_OUT_SW,
		       esp_out_sel_reg(pc, pin));
		if (pc->lp_iomux && (pin == 7 || pin == 8)) {
			void __iomem *lp_pad = pc->lp_iomux + LP_PAD(pin);

			writel(readl(lp_pad) & ~LP_PAD_MUX, lp_pad);
		}
		val = readl(pad) & ~GPIO_PIN_PAD_DRIVER;
		writel(val | (route->open_drain ? GPIO_PIN_PAD_DRIVER : 0), pad);

		val = readl(mux) & ~(IOMUX_MCU_SEL | IOMUX_FUN_IE |
				     IOMUX_FUN_PU | IOMUX_FUN_PD |
				     IOMUX_SLP_SEL);
		if (pg->iomux) {
			val |= FIELD_PREP(IOMUX_MCU_SEL, pg->iomux_func);
			if (route->input || route->pull_up)
				val |= IOMUX_FUN_IE;
		} else {
			val |= FIELD_PREP(IOMUX_MCU_SEL, IOMUX_GPIO_FUNC);
		}
		if (route->in != P4_SIGNAL_NONE) {
			val |= IOMUX_FUN_IE;
			writel(l->func_in_matrix_bit | pin,
			       esp_in_sel_reg(pc, route->in));
		}
		if (route->in_alt)
			writel(l->func_in_matrix_bit | pin,
			       esp_in_sel_reg(pc, route->in_alt));
		if (route->pull_up)
			val |= IOMUX_FUN_PU;
		writel(val, mux);

		if (route->out != P4_SIGNAL_NONE) {
			writel(route->out, esp_out_sel_reg(pc, pin));
			if (pg->arm_output) {
				set_bit(pin, pc->armed_outputs);
				writel(BIT(pin % 32), pc->gpio + set);
			}
		}
	}
	return 0;
}

static int p4_free_mux(struct pinctrl_dev *pctldev, unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	u16 clr = pin >= 32 ? pc->layout->enable1_clr : pc->layout->enable_clr;

	if (test_and_clear_bit(pin, pc->armed_outputs))
		writel(BIT(pin % 32), pc->gpio + clr);
	return 0;
}

static int p4_gpio_request_enable(struct pinctrl_dev *pctldev,
				  struct pinctrl_gpio_range *range,
				  unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	u16 clr = pin >= 32 ? pc->layout->enable1_clr : pc->layout->enable_clr;

	writel(BIT(pin % 32), pc->gpio + clr);
	writel(P4_GPIO_OUT_SW_EN | P4_GPIO_OUT_SW, esp_out_sel_reg(pc, pin));
	esp_update_bits(pc, esp_pin_reg(pc, pin), GPIO_PIN_PAD_DRIVER, 0);
	esp_update_bits(pc, esp_iomux_reg(pc, pin),
			IOMUX_MCU_SEL | IOMUX_SLP_SEL | IOMUX_FUN_IE,
			FIELD_PREP(IOMUX_MCU_SEL, IOMUX_GPIO_FUNC) |
			IOMUX_FUN_IE);
	return 0;
}

static const struct irq_chip p4_gpio_irq_chip = {
	.name = "ESP32-P4-GPIO",
	.irq_ack = esp_gpio_irq_ack,
	.irq_mask = esp_gpio_irq_mask,
	.irq_unmask = esp_gpio_irq_unmask,
	.irq_set_type = esp_gpio_irq_set_type,
	.flags = IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static const struct pinctrl_ops p4_pctl_ops = {
	.get_groups_count = p4_group_count,
	.get_group_name = p4_group_name,
	.get_group_pins = p4_group_pins,
	.dt_node_to_map = p4_dt_node_to_map,
	.dt_free_map = pinctrl_utils_free_map,
};

static const struct pinmux_ops p4_pmx_ops = {
	.free = p4_free_mux,
	.get_functions_count = p4_group_count,
	.get_function_name = p4_group_name,
	.get_function_groups = p4_function_groups,
	.set_mux = p4_set_mux,
	.gpio_request_enable = p4_gpio_request_enable,
	.strict = true,
};

static const struct espressif_pinctrl_layout esp32p4_pinctrl_layout = {
	.ngpio = P4_GPIO_NR,
	.valid_mask = GENMASK_ULL(P4_GPIO_NR - 1, 0),
	.enable = 0x020,
	.enable_set = 0x024,
	.enable_clr = 0x028,
	.enable1 = 0x02c,
	.enable1_set = 0x030,
	.enable1_clr = 0x034,
	.in = 0x03c,
	.in1 = 0x040,
	.status_w1tc = 0x04c,
	.status1_w1tc = 0x058,
	.int0 = 0x05c,
	.int0_1 = 0x060,
	.pin_base = 0x074,
	.func_in_base = 0x158,
	.func_out_base = 0x558,
	.clock_gate = 0x64c,
	.iomux_base_off = 4,
	.func_in_matrix_bit = BIT(7),
	.has_lp_iomux = true,
	.force_input_on_irq_type = true,
	.irq_chip = &p4_gpio_irq_chip,
};

#endif /* CONFIG_PINCTRL_ESP32P4_PERIPHERAL */

#ifdef CONFIG_PINCTRL_ESPRESSIF

#define S31_GPIO_NR			62
#define S31_GPIO_VALID_MASK		(GENMASK_ULL(61, 0) & ~BIT_ULL(29) & \
					 ~BIT_ULL(41))

/* Dedicated control selection for the connectivity-domain pads. */
#define CNNT_PAD_CTRL			0x3f4
#define CNNT_PAD_CLOCK_GATE		0x3f8
#define CNNT_PAD_SDIO_DEDICATED		BIT(0)
#define CNNT_PAD_GMAC_DEDICATED		BIT(1)
#define CNNT_PAD_CLOCK_GATE_EN		BIT(0)

struct esp32s31_pinmux_entry {
	u8 pin;
	u8 type;
	u8 function;
	u16 value;
	bool invert;
	bool oen_invert;
	bool gpio_oen;
};

struct esp32s31_pin_group {
	struct esp32s31_pinmux_entry *entries;
	unsigned int nentries;
};

static int esp32s31_find_group_selector(struct pinctrl_dev *pctldev,
					const char *name)
{
	unsigned int selector, count = pinctrl_generic_get_group_count(pctldev);

	for (selector = 0; selector < count; selector++) {
		const char *candidate =
			pinctrl_generic_get_group_name(pctldev, selector);

		if (candidate && !strcmp(candidate, name))
			return selector;
	}
	return -EINVAL;
}

static void esp32s31_pinctrl_pin_dbg_show(struct pinctrl_dev *pctldev,
					  struct seq_file *s, unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);

	seq_printf(s, " iomux=%08x out_sel=%08x pin=%08x",
		   readl(esp_iomux_reg(pc, pin)),
		   readl(esp_out_sel_reg(pc, pin)),
		   readl(esp_pin_reg(pc, pin)));
}

static int esp32s31_decode_pinmux(struct esp_pinctrl *pc, u32 cell,
				  struct esp32s31_pinmux_entry *entry)
{
	u32 type = (cell >> ESP32S31_PINMUX_TYPE_SHIFT) & 0x3;
	u32 value = (cell >> 8) & 0x1ff;
	u32 pin = cell & 0xff;

	if (!esp_valid_pin(pc, pin) &&
	    !(type == ESP32S31_PINMUX_TYPE_MATRIX_IN &&
	      (pin == ESP32S31_MATRIX_CONST_ONE ||
	       pin == ESP32S31_MATRIX_CONST_ZERO))) {
		dev_err(pc->dev, "invalid GPIO%u in pinmux cell %#x\n", pin, cell);
		return -EINVAL;
	}

	if (type > ESP32S31_PINMUX_TYPE_IOMUX_IN ||
	    (type == ESP32S31_PINMUX_TYPE_IOMUX && value > 7) ||
	    (type == ESP32S31_PINMUX_TYPE_IOMUX_IN && value > 255) ||
	    (type == ESP32S31_PINMUX_TYPE_MATRIX_IN && value > 255) ||
	    (type == ESP32S31_PINMUX_TYPE_MATRIX_OUT && value > 256)) {
		dev_err(pc->dev, "invalid pinmux cell %#x\n", cell);
		return -EINVAL;
	}

	entry->pin = pin;
	entry->type = type;
	entry->value = value;
	entry->function = type == ESP32S31_PINMUX_TYPE_IOMUX_IN ?
			  (cell >> 20) & 0x7 : 0;
	entry->invert = !!(cell & ESP32S31_PINMUX_INVERT);
	entry->oen_invert = !!(cell & ESP32S31_PINMUX_OEN_INVERT);
	entry->gpio_oen = !!(cell & ESP32S31_PINMUX_GPIO_OEN);

	if (type == ESP32S31_PINMUX_TYPE_IOMUX &&
	    cell & (ESP32S31_PINMUX_INVERT | ESP32S31_PINMUX_OEN_INVERT |
		    ESP32S31_PINMUX_GPIO_OEN))
		return -EINVAL;

	return 0;
}

static int esp32s31_pinctrl_dt_node_to_map(struct pinctrl_dev *pctldev,
					   struct device_node *np,
					   struct pinctrl_map **maps,
					   unsigned int *num_maps)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	struct device_node *child;
	struct pinctrl_map *map;
	const char **group_names;
	unsigned int ngroups = 0, nmaps = 0;
	int ret = 0;

	for_each_available_child_of_node(np, child)
		ngroups++;
	if (!ngroups)
		return -EINVAL;

	group_names = devm_kcalloc(pc->dev, ngroups, sizeof(*group_names),
				   GFP_KERNEL);
	if (!group_names)
		return -ENOMEM;

	map = kcalloc(ngroups * 2, sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	ngroups = 0;
	mutex_lock(&pc->groups_lock);
	for_each_available_child_of_node(np, child) {
		struct esp32s31_pin_group *group;
		unsigned int *pins;
		unsigned long seen[BITS_TO_LONGS(ESP_MAX_GPIO_NR)] = {};
		const char *name;
		int nentries, npins = 0, i;

		nentries = of_property_count_u32_elems(child, "pinmux");
		if (nentries <= 0) {
			dev_err(pc->dev, "%pOF: pinmux is required\n", child);
			ret = -EINVAL;
			goto err_put_child;
		}

		name = devm_kasprintf(pc->dev, GFP_KERNEL, "%pOFn.%pOFn",
				      np, child);
		group = devm_kzalloc(pc->dev, sizeof(*group), GFP_KERNEL);
		pins = devm_kcalloc(pc->dev, nentries, sizeof(*pins), GFP_KERNEL);
		if (!name || !group || !pins) {
			ret = -ENOMEM;
			goto err_put_child;
		}

		group->entries = devm_kcalloc(pc->dev, nentries,
					      sizeof(*group->entries), GFP_KERNEL);
		if (!group->entries) {
			ret = -ENOMEM;
			goto err_put_child;
		}
		group->nentries = nentries;

		for (i = 0; i < nentries; i++) {
			u32 cell;

			ret = of_property_read_u32_index(child, "pinmux", i, &cell);
			if (ret)
				goto err_put_child;
			ret = esp32s31_decode_pinmux(pc, cell, &group->entries[i]);
			if (ret)
				goto err_put_child;
			if (esp_valid_pin(pc, group->entries[i].pin) &&
			    !test_and_set_bit(group->entries[i].pin, seen))
				pins[npins++] = group->entries[i].pin;
		}

		ret = esp32s31_find_group_selector(pctldev, name);
		if (ret >= 0) {
			struct group_desc *old = pinctrl_generic_get_group(pctldev, ret);

			/* A same-name overlay is being reloaded with new routes. */
			old->grp.pins = pins;
			old->grp.npins = npins;
			old->data = group;
		} else {
			ret = pinctrl_generic_add_group(pctldev, name, pins, npins,
							group);
			if (ret < 0)
				goto err_put_child;
		}

		group_names[ngroups++] = name;
		map[nmaps].type = PIN_MAP_TYPE_MUX_GROUP;
		map[nmaps].data.mux.function = np->name;
		map[nmaps].data.mux.group = name;
		nmaps++;

		ret = pinconf_generic_parse_dt_config(child, pctldev,
				&map[nmaps].data.configs.configs,
				&map[nmaps].data.configs.num_configs);
		if (ret)
			goto err_put_child;
		if (map[nmaps].data.configs.num_configs) {
			map[nmaps].type = PIN_MAP_TYPE_CONFIGS_GROUP;
			map[nmaps].data.configs.group_or_pin = name;
			nmaps++;
		}
	}

	ret = pinmux_generic_add_function(pctldev, np->name, group_names,
					  ngroups, NULL);
	if (ret < 0)
		goto err_free;
	{
		const struct function_desc *function =
			pinmux_generic_get_function(pctldev, ret);
		struct pinfunction *pinfunc = (struct pinfunction *)function->func;

		pinfunc->groups = group_names;
		pinfunc->ngroups = ngroups;
	}

	*maps = map;
	*num_maps = nmaps;
	mutex_unlock(&pc->groups_lock);
	return 0;

err_put_child:
	of_node_put(child);
err_free:
	pinctrl_utils_free_map(pctldev, map, nmaps);
	mutex_unlock(&pc->groups_lock);
	return ret;
}

static const struct pinctrl_ops esp32s31_pinctrl_ops = {
	.get_groups_count = pinctrl_generic_get_group_count,
	.get_group_name = pinctrl_generic_get_group_name,
	.get_group_pins = pinctrl_generic_get_group_pins,
	.pin_dbg_show = esp32s31_pinctrl_pin_dbg_show,
	.dt_node_to_map = esp32s31_pinctrl_dt_node_to_map,
	.dt_free_map = pinctrl_utils_free_map,
};

static void esp32s31_set_iomux(struct esp_pinctrl *pc,
			       unsigned int pin, unsigned int function)
{
	unsigned long flags;
	u32 val;
	u8 old_function;

	raw_spin_lock_irqsave(&pc->lock, flags);
	old_function = pc->mux_function[pin];
	if (pin >= 8 && pin <= 19) {
		if (old_function == 2 && function != 2)
			pc->gmac_dedicated_users--;
		else if (old_function != 2 && function == 2)
			pc->gmac_dedicated_users++;
	}
	if (pin >= 20 && pin <= 25) {
		if (old_function == 4 && function != 4)
			pc->sdio_dedicated_users--;
		else if (old_function != 4 && function == 4)
			pc->sdio_dedicated_users++;
	}
	pc->mux_function[pin] = function;

	val = readl(pc->cnnt_pad_base + CNNT_PAD_CTRL);
	if (pc->gmac_dedicated_users)
		val |= CNNT_PAD_GMAC_DEDICATED;
	else
		val &= ~CNNT_PAD_GMAC_DEDICATED;
	if (pc->sdio_dedicated_users)
		val |= CNNT_PAD_SDIO_DEDICATED;
	else
		val &= ~CNNT_PAD_SDIO_DEDICATED;
	writel(val, pc->cnnt_pad_base + CNNT_PAD_CTRL);

	val = readl(esp_iomux_reg(pc, pin));
	val &= ~IOMUX_MCU_SEL;
	val |= FIELD_PREP(IOMUX_MCU_SEL, function);
	writel(val, esp_iomux_reg(pc, pin));
	raw_spin_unlock_irqrestore(&pc->lock, flags);
}

static void esp32s31_pinmux_make_safe(struct esp_pinctrl *pc, unsigned int pin)
{
	const struct espressif_pinctrl_layout *l = pc->layout;
	u16 reg = pin < 32 ? l->enable_clr : l->enable1_clr;
	u16 clr = pin < 32 ? l->status_w1tc : l->status1_w1tc;
	unsigned int signal;
	u32 val;

	writel(BIT(pin % 32), pc->gpio + reg);
	for (signal = 0; signal < 256; signal++) {
		void __iomem *input = esp_in_sel_reg(pc, signal);

		val = readl(input);
		if ((val & l->func_in_matrix_bit) &&
		    FIELD_GET(GPIO_FUNC_IN_SEL, val) == pin)
			esp_update_bits(pc, input,
					GPIO_FUNC_IN_SEL | GPIO_FUNC_IN_INV |
					l->func_in_matrix_bit,
					FIELD_PREP(GPIO_FUNC_IN_SEL,
						   ESP32S31_MATRIX_CONST_ZERO) |
					l->func_in_matrix_bit);
	}

	esp_update_bits(pc, esp_out_sel_reg(pc, pin),
			GPIO_FUNC_OUT_SEL | GPIO_FUNC_OUT_INV |
			GPIO_FUNC_OUT_OEN_SEL | GPIO_FUNC_OUT_OEN_INV,
			FIELD_PREP(GPIO_FUNC_OUT_SEL, ESP32S31_MATRIX_GPIO_OUT) |
			GPIO_FUNC_OUT_OEN_SEL);
	esp_update_bits(pc, esp_pin_reg(pc, pin),
			GPIO_PIN_INT_ENA | GPIO_PIN_PAD_DRIVER, 0);
	esp32s31_set_iomux(pc, pin, IOMUX_GPIO_FUNC);
	esp_update_bits(pc, esp_iomux_reg(pc, pin),
			IOMUX_FUN_IE | IOMUX_FUN_PU | IOMUX_FUN_PD, 0);
	writel(BIT(pin % 32), pc->gpio + clr);
}

static int esp32s31_pinmux_free(struct pinctrl_dev *pctldev, unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);

	if (!esp_valid_pin(pc, pin))
		return -EINVAL;
	esp32s31_pinmux_make_safe(pc, pin);
	return 0;
}

static void esp32s31_pinmux_gpio_disable_free(struct pinctrl_dev *pctldev,
					       struct pinctrl_gpio_range *range,
					       unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);

	if (esp_valid_pin(pc, pin))
		esp32s31_pinmux_make_safe(pc, pin);
}

static void esp32s31_set_matrix_output(struct esp_pinctrl *pc,
				       const struct esp32s31_pinmux_entry *entry)
{
	const struct espressif_pinctrl_layout *l = pc->layout;
	u16 set = entry->pin < 32 ? l->enable_set : l->enable1_set;
	u32 mask = GPIO_FUNC_OUT_SEL | GPIO_FUNC_OUT_INV |
		   GPIO_FUNC_OUT_OEN_SEL | GPIO_FUNC_OUT_OEN_INV;
	u32 val = FIELD_PREP(GPIO_FUNC_OUT_SEL, entry->value);

	if (entry->invert)
		val |= GPIO_FUNC_OUT_INV;
	if (entry->gpio_oen)
		val |= GPIO_FUNC_OUT_OEN_SEL;
	if (entry->oen_invert)
		val |= GPIO_FUNC_OUT_OEN_INV;

	esp32s31_set_iomux(pc, entry->pin, IOMUX_GPIO_FUNC);
	esp_update_bits(pc, esp_out_sel_reg(pc, entry->pin), mask, val);
	writel(BIT(entry->pin % 32), pc->gpio + set);
}

static void esp32s31_set_matrix_input(struct esp_pinctrl *pc,
				      const struct esp32s31_pinmux_entry *entry)
{
	const struct espressif_pinctrl_layout *l = pc->layout;
	u32 val = FIELD_PREP(GPIO_FUNC_IN_SEL, entry->pin) |
		  l->func_in_matrix_bit;

	if (entry->invert)
		val |= GPIO_FUNC_IN_INV;
	esp_update_bits(pc, esp_in_sel_reg(pc, entry->value),
			GPIO_FUNC_IN_SEL | GPIO_FUNC_IN_INV |
			l->func_in_matrix_bit, val);
	if (esp_valid_pin(pc, entry->pin))
		esp_update_bits(pc, esp_iomux_reg(pc, entry->pin),
				IOMUX_FUN_IE, IOMUX_FUN_IE);
}

static void esp32s31_set_iomux_input(struct esp_pinctrl *pc,
				     const struct esp32s31_pinmux_entry *entry)
{
	esp_update_bits(pc, esp_in_sel_reg(pc, entry->value),
			pc->layout->func_in_matrix_bit, 0);
	esp32s31_set_iomux(pc, entry->pin, entry->function);
	esp_update_bits(pc, esp_iomux_reg(pc, entry->pin),
			IOMUX_FUN_IE, IOMUX_FUN_IE);
}

static int esp32s31_pinmux_set_mux(struct pinctrl_dev *pctldev,
				   unsigned int function,
				   unsigned int group_selector)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	const struct group_desc *desc;
	struct esp32s31_pin_group *group;
	unsigned int i;

	desc = pinctrl_generic_get_group(pctldev, group_selector);
	if (!desc)
		return -EINVAL;
	group = desc->data;

	for (i = 0; i < group->nentries; i++) {
		struct esp32s31_pinmux_entry *entry = &group->entries[i];

		switch (entry->type) {
		case ESP32S31_PINMUX_TYPE_IOMUX:
			esp32s31_set_iomux(pc, entry->pin, entry->value);
			break;
		case ESP32S31_PINMUX_TYPE_MATRIX_OUT:
			esp32s31_set_matrix_output(pc, entry);
			break;
		case ESP32S31_PINMUX_TYPE_MATRIX_IN:
			esp32s31_set_matrix_input(pc, entry);
			break;
		case ESP32S31_PINMUX_TYPE_IOMUX_IN:
			esp32s31_set_iomux_input(pc, entry);
			break;
		default:
			return -EINVAL;
		}
	}
	return 0;
}

static int esp32s31_pinmux_gpio_request(struct pinctrl_dev *pctldev,
					struct pinctrl_gpio_range *range,
					unsigned int pin)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	struct esp32s31_pinmux_entry entry = {
		.pin = pin,
		.type = ESP32S31_PINMUX_TYPE_MATRIX_OUT,
		.value = ESP32S31_MATRIX_GPIO_OUT,
		.gpio_oen = true,
	};

	if (!esp_valid_pin(pc, pin))
		return -EINVAL;
	esp32s31_set_matrix_output(pc, &entry);
	return 0;
}

static const struct pinmux_ops esp32s31_pinmux_ops = {
	.free = esp32s31_pinmux_free,
	.get_functions_count = pinmux_generic_get_function_count,
	.get_function_name = pinmux_generic_get_function_name,
	.get_function_groups = pinmux_generic_get_function_groups,
	.set_mux = esp32s31_pinmux_set_mux,
	.gpio_request_enable = esp32s31_pinmux_gpio_request,
	.gpio_disable_free = esp32s31_pinmux_gpio_disable_free,
	.strict = true,
};

static int esp32s31_pinconf_get(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *config)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	enum pin_config_param param = pinconf_to_config_param(*config);
	u32 iomux, pinreg, arg;

	if (!esp_valid_pin(pc, pin))
		return -EINVAL;

	iomux = readl(esp_iomux_reg(pc, pin));
	pinreg = readl(esp_pin_reg(pc, pin));
	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		if (iomux & (IOMUX_FUN_PU | IOMUX_FUN_PD))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		if (!(iomux & IOMUX_FUN_PU))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		if (!(iomux & IOMUX_FUN_PD))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_INPUT_ENABLE:
		if (!(iomux & IOMUX_FUN_IE))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
		if ((iomux & (IOMUX_HYS_SEL | IOMUX_HYS_EN)) !=
		    (IOMUX_HYS_SEL | IOMUX_HYS_EN))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		if (!(pinreg & GPIO_PIN_PAD_DRIVER))
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_DRIVE_PUSH_PULL:
		if (pinreg & GPIO_PIN_PAD_DRIVER)
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_DRIVE_STRENGTH:
		switch (FIELD_GET(IOMUX_FUN_DRV, iomux)) {
		case 0:
			arg = 5;
			break;
		case 1:
			arg = 10;
			break;
		case 2:
			arg = 20;
			break;
		default:
			arg = 40;
			break;
		}
		break;
	default:
		return -ENOTSUPP;
	}

	*config = pinconf_to_config_packed(param, arg);
	return 0;
}

static int esp32s31_pinconf_set(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *configs, unsigned int nconfigs)
{
	struct esp_pinctrl *pc = pinctrl_dev_get_drvdata(pctldev);
	const struct espressif_pinctrl_layout *l = pc->layout;
	unsigned int i;

	if (!esp_valid_pin(pc, pin))
		return -EINVAL;

	for (i = 0; i < nconfigs; i++) {
		enum pin_config_param param = pinconf_to_config_param(configs[i]);
		u32 arg = pinconf_to_config_argument(configs[i]);
		u32 mask, val;
		void __iomem *reg = esp_iomux_reg(pc, pin);

		switch (param) {
		case PIN_CONFIG_BIAS_DISABLE:
			mask = IOMUX_FUN_PU | IOMUX_FUN_PD;
			val = 0;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			mask = IOMUX_FUN_PU | IOMUX_FUN_PD;
			val = arg ? IOMUX_FUN_PU : 0;
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			mask = IOMUX_FUN_PU | IOMUX_FUN_PD;
			val = arg ? IOMUX_FUN_PD : 0;
			break;
		case PIN_CONFIG_INPUT_ENABLE:
			mask = IOMUX_FUN_IE;
			val = arg ? IOMUX_FUN_IE : 0;
			break;
		case PIN_CONFIG_OUTPUT_ENABLE:
			reg = pc->gpio + (pin < 32 ?
				(arg ? l->enable_set : l->enable_clr) :
				(arg ? l->enable1_set : l->enable1_clr));
			writel(BIT(pin % 32), reg);
			continue;
		case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
			mask = IOMUX_HYS_SEL | IOMUX_HYS_EN;
			val = IOMUX_HYS_SEL | (arg ? IOMUX_HYS_EN : 0);
			break;
		case PIN_CONFIG_INPUT_DEBOUNCE:
			mask = IOMUX_FILTER_EN;
			val = arg ? IOMUX_FILTER_EN : 0;
			break;
		case PIN_CONFIG_DRIVE_STRENGTH:
			switch (arg) {
			case 5:
				val = 0;
				break;
			case 10:
				val = 1;
				break;
			case 20:
				val = 2;
				break;
			case 40:
				val = 3;
				break;
			default:
				return -EINVAL;
			}
			mask = IOMUX_FUN_DRV;
			val = FIELD_PREP(IOMUX_FUN_DRV, val);
			break;
		case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		case PIN_CONFIG_DRIVE_PUSH_PULL:
			reg = esp_pin_reg(pc, pin);
			mask = GPIO_PIN_PAD_DRIVER;
			val = param == PIN_CONFIG_DRIVE_OPEN_DRAIN ? mask : 0;
			break;
		case PIN_CONFIG_LEVEL:
			pc->gc.direction_output(&pc->gc, pin, arg);
			continue;
		default:
			return -ENOTSUPP;
		}
		esp_update_bits(pc, reg, mask, val);
	}
	return 0;
}

static int esp32s31_pinconf_group_get(struct pinctrl_dev *pctldev,
				      unsigned int selector,
				      unsigned long *config)
{
	const struct group_desc *group = pinctrl_generic_get_group(pctldev, selector);

	if (!group || !group->grp.npins)
		return -EINVAL;
	return esp32s31_pinconf_get(pctldev, group->grp.pins[0], config);
}

static int esp32s31_pinconf_group_set(struct pinctrl_dev *pctldev,
				      unsigned int selector,
				      unsigned long *configs,
				      unsigned int nconfigs)
{
	const struct group_desc *group = pinctrl_generic_get_group(pctldev, selector);
	unsigned int i;
	int ret;

	if (!group)
		return -EINVAL;
	for (i = 0; i < group->grp.npins; i++) {
		ret = esp32s31_pinconf_set(pctldev, group->grp.pins[i],
					   configs, nconfigs);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct pinconf_ops esp32s31_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = esp32s31_pinconf_get,
	.pin_config_set = esp32s31_pinconf_set,
	.pin_config_group_get = esp32s31_pinconf_group_get,
	.pin_config_group_set = esp32s31_pinconf_group_set,
};

static int esp32s31_gpio_set_config(struct gpio_chip *gc, unsigned int offset,
				    unsigned long config)
{
	struct esp_pinctrl *pc = gpiochip_get_data(gc);

	return esp32s31_pinconf_set(pc->pctldev, offset, &config, 1);
}

static int esp32s31_gpio_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct esp_pinctrl *pc = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);
	u8 type = pc->irq_types[pin];

	if (on && type != ESP_GPIO_INTR_LOW_LEVEL &&
	    type != ESP_GPIO_INTR_HIGH_LEVEL)
		return -EINVAL;
	esp_update_bits(pc, esp_pin_reg(pc, pin), GPIO_PIN_WAKEUP_ENABLE,
			on ? GPIO_PIN_WAKEUP_ENABLE : 0);
	return 0;
}

static const struct irq_chip esp32s31_gpio_irq_chip = {
	.name = "ESP32-S31-GPIO",
	.irq_ack = esp_gpio_irq_ack,
	.irq_mask = esp_gpio_irq_mask,
	.irq_unmask = esp_gpio_irq_unmask,
	.irq_set_type = esp_gpio_irq_set_type,
	.irq_set_wake = esp32s31_gpio_irq_set_wake,
	.flags = IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static const struct espressif_pinctrl_layout esp32s31_pinctrl_layout = {
	.ngpio = S31_GPIO_NR,
	.valid_mask = S31_GPIO_VALID_MASK,
	.enable = 0x034,
	.enable_set = 0x038,
	.enable_clr = 0x03c,
	.enable1 = 0x040,
	.enable1_set = 0x044,
	.enable1_clr = 0x048,
	.in = 0x064,
	.in1 = 0x068,
	.status_w1tc = 0x07c,
	.status1_w1tc = 0x088,
	.int0 = 0x0a4,
	.int0_1 = 0x0b4,
	.pin_base = 0x0f4,
	.func_in_base = 0x2f4,
	.func_out_base = 0xaf4,
	.clock_gate = 0xdf8,
	.iomux_base_off = 0,
	.func_in_matrix_bit = BIT(9),
	.has_cnnt_pad_ctrl = true,
	.irq_chip = &esp32s31_gpio_irq_chip,
};

#endif /* CONFIG_PINCTRL_ESPRESSIF */

static int esp_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct espressif_pinctrl_layout *l;
	struct esp_pinctrl *pc;
	struct gpio_irq_chip *girq;
	unsigned int i;
	int irq, ret;

	l = device_get_match_data(dev);
	if (!l)
		return -EINVAL;

	pc = devm_kzalloc(dev, sizeof(*pc), GFP_KERNEL);
	if (!pc)
		return -ENOMEM;
	pc->dev = dev;
	pc->layout = l;
	raw_spin_lock_init(&pc->lock);
	mutex_init(&pc->groups_lock);

	if (l->has_cnnt_pad_ctrl) {
		pc->gpio = devm_platform_ioremap_resource_byname(pdev, "gpio");
		if (IS_ERR(pc->gpio))
			return PTR_ERR(pc->gpio);
		pc->iomux = devm_platform_ioremap_resource_byname(pdev, "iomux");
		if (IS_ERR(pc->iomux))
			return PTR_ERR(pc->iomux);
		pc->cnnt_pad_base = devm_platform_ioremap_resource_byname(pdev,
								"cnnt-pad-ctrl");
		if (IS_ERR(pc->cnnt_pad_base))
			return PTR_ERR(pc->cnnt_pad_base);
		esp_update_bits(pc, pc->gpio + l->clock_gate,
				GPIO_CLOCK_GATE_EN, GPIO_CLOCK_GATE_EN);
#ifdef CONFIG_PINCTRL_ESPRESSIF
		esp_update_bits(pc, pc->cnnt_pad_base + CNNT_PAD_CLOCK_GATE,
				CNNT_PAD_CLOCK_GATE_EN, CNNT_PAD_CLOCK_GATE_EN);
		esp_update_bits(pc, pc->cnnt_pad_base + CNNT_PAD_CTRL,
				CNNT_PAD_GMAC_DEDICATED | CNNT_PAD_SDIO_DEDICATED,
				0);
#endif
	} else {
		struct clk *clk;

		pc->gpio = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(pc->gpio))
			return PTR_ERR(pc->gpio);
		pc->iomux = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(pc->iomux))
			return PTR_ERR(pc->iomux);
		if (l->has_lp_iomux && platform_get_resource(pdev, IORESOURCE_MEM, 3)) {
			pc->lp_iomux = devm_platform_ioremap_resource(pdev, 3);
			if (IS_ERR(pc->lp_iomux))
				return PTR_ERR(pc->lp_iomux);
		}
		clk = devm_clk_get_enabled(dev, NULL);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk),
					     "IOMUX clock unavailable\n");
	}

	pc->pdesc.owner = THIS_MODULE;
#ifdef CONFIG_PINCTRL_ESPRESSIF
	if (l->has_cnnt_pad_ctrl) {
		pc->pins = devm_kcalloc(dev, l->ngpio, sizeof(*pc->pins),
					GFP_KERNEL);
		if (!pc->pins)
			return -ENOMEM;
		for (i = 0; i < l->ngpio; i++) {
			pc->pins[i].number = i;
			pc->pins[i].name = devm_kasprintf(dev, GFP_KERNEL,
							  "gpio%u", i);
			if (!pc->pins[i].name)
				return -ENOMEM;
		}
		pc->pdesc.name = dev_name(dev);
		pc->pdesc.pins = pc->pins;
		pc->pdesc.npins = l->ngpio;
		pc->pdesc.pctlops = &esp32s31_pinctrl_ops;
		pc->pdesc.pmxops = &esp32s31_pinmux_ops;
		pc->pdesc.confops = &esp32s31_pinconf_ops;
	}
#endif
#ifdef CONFIG_PINCTRL_ESP32P4_PERIPHERAL
	if (!l->has_cnnt_pad_ctrl) {
		pc->pdesc.name = "esp32p4-waveshare-peripheral";
		pc->pdesc.pins = p4_pins;
		pc->pdesc.npins = ARRAY_SIZE(p4_pins);
		pc->pdesc.pctlops = &p4_pctl_ops;
		pc->pdesc.pmxops = &p4_pmx_ops;
	}
#endif

	ret = devm_pinctrl_register_and_init(dev, &pc->pdesc, pc, &pc->pctldev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register pinctrl\n");
	ret = pinctrl_enable(pc->pctldev);
	if (ret || !of_property_read_bool(dev->of_node, "gpio-controller"))
		return ret;

	esp_update_bits(pc, pc->gpio + l->clock_gate,
			GPIO_CLOCK_GATE_EN, GPIO_CLOCK_GATE_EN);

	pc->gc = (struct gpio_chip) {
		.label = dev_name(dev),
		.parent = dev,
		.owner = THIS_MODULE,
		.request = gpiochip_generic_request,
		.free = gpiochip_generic_free,
		.get = esp_gpio_get,
		.set = esp_gpio_set,
		.get_direction = esp_gpio_get_direction,
		.direction_input = esp_gpio_direction_input,
		.direction_output = esp_gpio_direction_output,
		.get_multiple = esp_gpio_get_multiple,
		.set_multiple = esp_gpio_set_multiple,
		.init_valid_mask = esp_gpio_init_valid_mask,
		.base = -1,
		.ngpio = l->ngpio,
		.can_sleep = false,
	};
#ifdef CONFIG_PINCTRL_ESPRESSIF
	if (l->has_cnnt_pad_ctrl)
		pc->gc.set_config = esp32s31_gpio_set_config;
#endif

	irq = l->has_cnnt_pad_ctrl ? platform_get_irq(pdev, 0) :
				     platform_get_irq_optional(pdev, 0);
	if (irq < 0 && (l->has_cnnt_pad_ctrl || irq != -ENXIO))
		return irq;
	if (irq > 0) {
		girq = &pc->gc.irq;
		for (i = 0; i < l->ngpio; i++)
			if (esp_valid_pin(pc, i))
				esp_update_bits(pc, esp_pin_reg(pc, i),
						GPIO_PIN_INT_ENA, 0);
		writel(~0U, pc->gpio + l->status_w1tc);
		writel(~0U, pc->gpio + l->status1_w1tc);

		gpio_irq_chip_set_chip(girq, l->irq_chip);
		girq->parent_handler = esp_gpio_irq_handler;
		girq->num_parents = 1;
		girq->parents = devm_kcalloc(dev, 1, sizeof(*girq->parents),
					     GFP_KERNEL);
		if (!girq->parents)
			return -ENOMEM;
		girq->parents[0] = irq;
		girq->default_type = IRQ_TYPE_NONE;
		girq->handler = handle_bad_irq;
		girq->init_valid_mask = esp_gpio_irq_init_valid_mask;
	}

	ret = devm_gpiochip_add_data(dev, &pc->gc, pc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register gpiochip\n");

	if (l->has_cnnt_pad_ctrl) {
		ret = gpiochip_add_pin_range(&pc->gc, dev_name(dev), 0, 0,
					     l->ngpio);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to add GPIO pin range\n");
		dev_info(dev, "registered 60 GPIOs with pinmux, matrix and IRQ support\n");
	}

	platform_set_drvdata(pdev, pc);
	return 0;
}

static const struct of_device_id esp_pinctrl_of_match[] = {
#ifdef CONFIG_PINCTRL_ESP32P4_PERIPHERAL
	{
		.compatible = "waveshare,esp32p4-wifi6-dev-kit-peripheral-pinctrl",
		.data = &esp32p4_pinctrl_layout,
	},
#endif
#ifdef CONFIG_PINCTRL_ESPRESSIF
	{
		.compatible = "espressif,esp32s31-pinctrl",
		.data = &esp32s31_pinctrl_layout,
	},
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, esp_pinctrl_of_match);

static struct platform_driver esp_pinctrl_driver = {
	.probe = esp_pinctrl_probe,
	.driver = {
		.name = "espressif-pinctrl",
		.of_match_table = esp_pinctrl_of_match,
	},
};
module_platform_driver(esp_pinctrl_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4/ESP32-S31 pinctrl and GPIO driver");
MODULE_LICENSE("GPL");
