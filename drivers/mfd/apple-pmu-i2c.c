/*
 * Driver for I2C-based PMUs found on mobile devices with S5L8940X (Apple A5) SoCs.
 *
 * Copyright (C) 2020 Corellium LLC
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <linux/reboot.h>
#include <linux/delay.h>
#include <linux/gpio/driver.h>
#include <linux/apple-pmu-i2c.h>

struct apple_pmu_off_info {
    u8 pre_zero_reg;        /* written 0 first (WLED/boost disable) */
    u8 events_reg;          /* read nevents bytes to clear pending events */
    u8 masks_reg;           /* write nevents off_masks bytes */
    u8 nevents;
    const u8 *off_masks;
    u8 alarm_ctrl_reg;      /* written 0x01 (no RTC wake alarm) */
    u8 zero_reg1;           /* written 0 */
    u8 zero_reg2;           /* optional second register written 0 */
    u8 boot_flags_reg;      /* cleared with mask 0xd0 for iBoot */
    u8 standby_reg;         /* ORed with 0x01 in atomic power-off */
};

struct apple_pmu_i2c_info {
    unsigned reg_bits, val_bits;
    unsigned gpio_cfg;      /* GPIO n's configuration register: gpio_cfg + n */
    unsigned ngpio;
    const struct apple_pmu_off_info *off;
    /* Registers the bring-up dump must not read: on the D1946 family the
     * event registers clear when read. 0, 0: read all. */
    unsigned dump_skip_first, dump_skip_last;
};

#define APPLE_PMU_GPIO_WAKE     0x02

/*
 * D1946 power-off, the way AppleD1946PMU::_shutdownGated does it (kernelcache
 * 12H321, 0x80ecec80; vtable slot 0x3a4).  In order:
 *
 *   0xd2 = 0                  the backlight's strings off
 *   read 0x01..0x09           the event registers, which clears them, so
 *                             a stale event does not wake it at once
 *   0x12..0x1a = mask table   the events allowed to wake it: iOS's table
 *   0x5b = 0x01               no RTC wake alarm (0x41 with one)
 *   0xa1 = 0
 *   0xaf &= ~0xd0             flags for iBoot; a restart sets 0x90 instead
 *   0x61..0x72: bit 1 off     wake off on every PMU GPIO configured as an
 *                             input (config >= 0x60) -- "cannot turn off GPIO
 *                             wakes" is iOS's message when this fails
 *   0x1b |= 1                 "pmu go stdby": the PMU drops every rail
 *
 * Read on the iPad mini under Linux before any of it: the masks all 0x00,
 * 0x5b 0x03, 0xaf 0x40, 0x1b 0x00.  iOS's other branch, an external shutdown
 * function, needs function-external_shutdown in the ADT, which P105's PMU
 * does not have.  Hold starts the iPad again, into iOS.
 */
static const u8 d1946_off_masks[9] = {
    0x88, 0xff, 0xff, 0xff, 0xff, 0xff, 0xae, 0xff, 0xff,
};

static const struct apple_pmu_off_info d1946_off_info = {
    .pre_zero_reg   = 0xd2,
    .events_reg     = 0x01,
    .masks_reg      = 0x12,
    .nevents        = ARRAY_SIZE(d1946_off_masks),
    .off_masks      = d1946_off_masks,
    .alarm_ctrl_reg = 0x5b,
    .zero_reg1      = 0xa1,
    .boot_flags_reg = 0xaf,
    .standby_reg    = 0x1b,
};

/*
 * D1972 (iPhone 5, S5L8950X, ADT "pmu,d1972"): 8-bit register addressing,
 * 12 GPIOs at 0x68 + n (AppleD1972PMU vtable +0x3c4, 14G61 0x810e7678), and
 * the same shutdown sequence as D1946 with shifted registers
 * (AppleD1972PMU::_shutdownGated, 14G61 0x810e7a80):
 *
 *   0x7d = 0                  pre-shutdown disable
 *   read 0x01..0x09           clear pending events
 *   0x12..0x1a = mask table   wake masks (0xae is at byte 5, not byte 6)
 *   0x62 = 0x01               no RTC wake alarm (RTC counter is 0x64..0x67)
 *   0xa2 = 0, 0xa4 = 0
 *   0xb0 &= ~0xd0             boot flags for iBoot
 *   0x68..0x73: bit 1 off     clear wake bit on all 12 input GPIOs (>= 0x60)
 *   0x1b |= 1                 PMU standby
 */
static const u8 d1972_off_masks[9] = {
    0x88, 0xff, 0xff, 0xff, 0xff, 0xae, 0xff, 0xff, 0xff,
};

static const struct apple_pmu_off_info d1972_off_info = {
    .pre_zero_reg   = 0x7d,
    .events_reg     = 0x01,
    .masks_reg      = 0x12,
    .nevents        = ARRAY_SIZE(d1972_off_masks),
    .off_masks      = d1972_off_masks,
    .alarm_ctrl_reg = 0x62,
    .zero_reg1      = 0xa2,
    .zero_reg2      = 0xa4,
    .boot_flags_reg = 0xb0,
    .standby_reg    = 0x1b,
};

static const struct apple_pmu_i2c_info apple_pmu_i2c_d2333_info = { .reg_bits = 16, .val_bits = 8 };
static const struct apple_pmu_i2c_info apple_pmu_i2c_chestnut_info = { .reg_bits = 8, .val_bits = 8 };
/*
 * The PMU on this board is a D1946 -- the ADT node is "pmu,d1946" and the only
 * PMU driver in the 12H321 cache is AppleD1946PMU -- and it takes an 8-bit
 * register address, not 16.  iBoot settles it: its PMU register write (iBEC
 * 2261.30.37, 0xbe6c) builds a two-byte buffer of [reg, value] and calls
 * i2c_write with txlen 2 to address 0x78, and the read beside it uses txlen 1.
 *
 * We had this node on the d2333 profile, so every access sent two address
 * bytes.  Asking for "register 0x020c" put 0x02 on the bus as the register
 * number and 0x0c as data -- which is why every register in 0x00..0xff read
 * back the same byte and why none of the rail writes ever stuck.
 *
 * It also explains the kernelcache offsets, which are all single-byte:
 * _setGPIOFunction uses gpio + 0x61, _setLDO uses ldo + 0x2f with a shared
 * enable at 0x7c.  And it means the ADT's 0x020c and 0x0213 are not addresses
 * at all but flags 0x02 plus an index -- LDO 12 and LDO 19, both inside
 * _setLDO's bounds check of 0x16.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1946_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x61, .ngpio = 18,
    .off = &d1946_off_info,
};
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1972_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x68, .ngpio = 12,
    .off = &d1972_off_info,
};
/*
 * The iPad 3's D1974 (ADT "pmu,d1974") takes the same 8-bit addressing and
 * the same GPIO configuration bits, but its GPIO n is at 0x64 + n: the
 * Wi-Fi's REG_ON (GPIO 3) is 0x67, the Bluetooth reset (GPIO 2) 0x66, the
 * touch clock (GPIO 0) 0x64.  Only the GPIOs are taken from here; the
 * D1946's power-off is not checked against this chip.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1974_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x64, .ngpio = 18,
};
/*
 * The iPhone 4S's D1881 (ADT "pmu,d1881", i2c0 0x74) takes one-byte register
 * numbers and has eleven GPIOs (the ADT's gpio-pin-config) at 0x61 + n, as
 * the D1946 does: the digitizer's 32 kHz clock, GPIO 0, is 0x61, and the
 * Wi-Fi's REG_ON, GPIO 10, is 0x6b. AppleD1881PMU's LDO table puts the
 * digitizer's LDO 15 and LDO 19 at 0x22 and 0x23 bit 0x02 and 0x40. Only
 * the GPIOs and the child switches are taken from here; the D1946's
 * power-off is not checked against this chip. The dump skips 0x01..0x09,
 * the D1946's read-to-clear event registers, so that probing clears no
 * pending event.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1881_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x61, .ngpio = 11,
    .dump_skip_first = 0x01, .dump_skip_last = 0x09,
};
/*
 * The iPad 4's D2018 (ADT "pmu,d2018", i2c0 0x3c) takes one-byte register
 * numbers too (its ADT names dwi-buck-control 0xd3).  Read on a P103 under
 * Linux: with GPIO n at 0x68 + n and the D1946's encoding, every GPIO the
 * ADT names as an event source (6 battery, 7 bluetooth, 8 wlan, 9
 * baseband, 10 codec, 12 dock, 15 halleffect) is an input (0x7b..0xea),
 * and GPIO 2 and 3, Bluetooth's reset and Wi-Fi's REG_ON on the D1946 and
 * D1974, read 0x09, output low, iBoot's state on the D1946.  At 0x64 + n,
 * GPIO 6 would be an output.  Sixteen GPIOs (0x68..0x77).  Only the GPIOs
 * are taken from here; the power-off is not checked against this chip.
 *
 * The dump skips 0x01..0x0a, the D2018's read-to-clear event registers
 * (iOS reads its status block from 0x0b), so that probing clears no
 * pending event.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d2018_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x68, .ngpio = 16,
    .dump_skip_first = 0x01, .dump_skip_last = 0x0a,
};

/*
 * Power-off, the way AppleD1946PMU::_shutdownGated (12H321, 0x80ecec80) and
 * AppleD1972PMU::_shutdownGated (14G61, 0x810e7a80) do it.  All of it but the
 * last write runs in the power-off prepare stage, where regmap may still sleep;
 * the last one runs with interrupts off, straight through the I2C adapter's
 * atomic transfer.
 */
static int apple_pmu_power_off_prepare(struct sys_off_data *data)
{
    struct apple_pmu_i2c *pmu = data->cb_data;
    const struct apple_pmu_i2c_info *info = pmu->info;
    const struct apple_pmu_off_info *off = info->off;
    struct regmap *map = pmu->regmap;
    unsigned int i, v;

    mutex_lock(&pmu->adc_lock);
    pmu->powering_off = true;
    mutex_unlock(&pmu->adc_lock);

    if (off->pre_zero_reg)
        regmap_write(map, off->pre_zero_reg, 0);
    for (i = 0; i < off->nevents; i++)
        regmap_read(map, off->events_reg + i, &v);
    for (i = 0; i < off->nevents; i++)
        regmap_write(map, off->masks_reg + i, off->off_masks[i]);
    regmap_write(map, off->alarm_ctrl_reg, 0x01);
    if (off->zero_reg1)
        regmap_write(map, off->zero_reg1, 0);
    if (off->zero_reg2)
        regmap_write(map, off->zero_reg2, 0);
    regmap_update_bits(map, off->boot_flags_reg, 0xd0, 0);
    for (i = 0; i < info->ngpio; i++)
        if (!regmap_read(map, info->gpio_cfg + i, &v) && v >= 0x60 && (v & APPLE_PMU_GPIO_WAKE))
            regmap_write(map, info->gpio_cfg + i, v & ~APPLE_PMU_GPIO_WAKE);
    return NOTIFY_DONE;
}

static int apple_pmu_power_off(struct sys_off_data *data)
{
    struct apple_pmu_i2c *pmu = data->cb_data;
    const struct apple_pmu_off_info *off = pmu->info->off;
    struct i2c_client *client = to_i2c_client(pmu->dev);
    int v = i2c_smbus_read_byte_data(client, off->standby_reg);

    if (v >= 0)
        i2c_smbus_write_byte_data(client, off->standby_reg, v | 0x01);
    mdelay(1000);
    pr_emerg("apple-pmu-i2c: the PMU did not power off (standby %d)\n", v);
    return NOTIFY_DONE;
}

/*
 * The PMU's GPIOs, as far as Linux needs them: outputs, their level in bit 1
 * of each pin's configuration register, 0x61 + n.  The ADT names them by
 * that n -- the Wi-Fi chip's REG_ON is GPIO 3 (0x64), the Bluetooth chip's
 * GPIO 2 (0x63) -- and iBoot leaves both configured as outputs, low (0x09).
 * A pin configured as an input (0x60 and up) stays one, unless the device
 * tree lists it in apple,gpio-output-config (pairs of pin and output
 * configuration with the level bit clear): iOS 8.4.1 leaves the iPad 2
 * codec's reset, GPIO 13, as an input (0xc8) and drives it as 0x0a.
 */
#define D1946_GPIO_IS_INPUT(cfg)    ((cfg) >= 0x60)
#define D1946_GPIO_LEVEL            0x02

struct apple_pmu_gpio {
    struct gpio_chip gc;
    struct apple_pmu_i2c *pmu;
    unsigned int cfg_base;
};

static int apple_pmu_gpio_cfg(struct gpio_chip *gc, unsigned int n, unsigned int *cfg)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);

    return regmap_read(g->pmu->regmap, g->cfg_base + n, cfg);
}

static int apple_pmu_gpio_get_direction(struct gpio_chip *gc, unsigned int n)
{
    unsigned int cfg;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    if (ret)
        return ret;
    return D1946_GPIO_IS_INPUT(cfg) ? GPIO_LINE_DIRECTION_IN : GPIO_LINE_DIRECTION_OUT;
}

static int apple_pmu_gpio_get(struct gpio_chip *gc, unsigned int n)
{
    unsigned int cfg;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    return ret ? ret : !!(cfg & D1946_GPIO_LEVEL);
}

static int apple_pmu_gpio_set(struct gpio_chip *gc, unsigned int n, int val)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);

    return regmap_update_bits(g->pmu->regmap, g->cfg_base + n, D1946_GPIO_LEVEL,
                              val ? D1946_GPIO_LEVEL : 0);
}

/* The output configuration the device tree gives pin n, or 0 for none. */
static unsigned int apple_pmu_gpio_output_cfg(struct gpio_chip *gc, unsigned int n)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);
    struct device_node *np = g->pmu->dev->of_node;
    int i, cnt = of_property_count_u32_elems(np, "apple,gpio-output-config");
    u32 pin, cfg;

    for (i = 0; i + 1 < cnt; i += 2) {
        if (of_property_read_u32_index(np, "apple,gpio-output-config", i, &pin) ||
            of_property_read_u32_index(np, "apple,gpio-output-config", i + 1, &cfg))
            break;
        if (pin == n && !D1946_GPIO_IS_INPUT(cfg))
            return cfg & ~D1946_GPIO_LEVEL;
    }
    return 0;
}

static int apple_pmu_gpio_direction_output(struct gpio_chip *gc, unsigned int n, int val)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);
    unsigned int cfg, out;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    if (ret)
        return ret;
    if (D1946_GPIO_IS_INPUT(cfg)) {
        out = apple_pmu_gpio_output_cfg(gc, n);
        if (!out)
            return -EPERM;
        return regmap_write(g->pmu->regmap, g->cfg_base + n,
                            out | (val ? D1946_GPIO_LEVEL : 0));
    }
    return apple_pmu_gpio_set(gc, n, val);
}

static int apple_pmu_gpio_direction_input(struct gpio_chip *gc, unsigned int n)
{
    return apple_pmu_gpio_get_direction(gc, n) == GPIO_LINE_DIRECTION_IN ? 0 : -EPERM;
}

static int apple_pmu_gpio_register(struct apple_pmu_i2c *pmu, unsigned int cfg_base,
                                   unsigned int ngpio)
{
    struct apple_pmu_gpio *g = devm_kzalloc(pmu->dev, sizeof(*g), GFP_KERNEL);
    struct gpio_chip *gc;

    if (!g)
        return -ENOMEM;
    g->pmu = pmu;
    g->cfg_base = cfg_base;
    gc = &g->gc;
    gc->label = "apple-pmu-gpio";
    gc->parent = pmu->dev;
    gc->owner = THIS_MODULE;
    gc->base = -1;
    gc->ngpio = ngpio;
    gc->can_sleep = true;
    gc->get_direction = apple_pmu_gpio_get_direction;
    gc->direction_input = apple_pmu_gpio_direction_input;
    gc->direction_output = apple_pmu_gpio_direction_output;
    gc->get = apple_pmu_gpio_get;
    gc->set = apple_pmu_gpio_set;
    return devm_gpiochip_add_data(pmu->dev, gc, g);
}

static const struct of_device_id apple_pmu_i2c_of_match[] = {
    { .compatible = "apple,pmu-d2018", .data = &apple_pmu_i2c_d2018_info },
    { .compatible = "apple,pmu-d1974", .data = &apple_pmu_i2c_d1974_info },
    { .compatible = "apple,pmu-d1972", .data = &apple_pmu_i2c_d1972_info },
    { .compatible = "apple,pmu-d1946", .data = &apple_pmu_i2c_d1946_info },
    { .compatible = "apple,pmu-d1881", .data = &apple_pmu_i2c_d1881_info },
    { .compatible = "apple,pmu-d2333", .data = &apple_pmu_i2c_d2333_info },
    { .compatible = "apple,pmu-chestnut", .data = &apple_pmu_i2c_chestnut_info },
    { },
};

/* D1972 event bytes acknowledge all their pending bits on a read. */
static bool d1972_precious_reg(struct device *dev, unsigned int reg)
{
    return reg >= 0x01 && reg <= 0x09;
}

static int apple_pmu_i2c_probe(struct i2c_client *i2c)
{
    struct device_node *node = i2c->dev.of_node, *child;
    const struct of_device_id *of_id;
    const struct apple_pmu_i2c_info *info;
    struct apple_pmu_i2c *pmu;
    int ret;

    pmu = devm_kzalloc(&i2c->dev, sizeof(*pmu), GFP_KERNEL);
    if(!pmu)
        return -ENOMEM;

    of_id = of_match_device(apple_pmu_i2c_of_match, &i2c->dev);
    if(!of_id) {
        dev_err(&i2c->dev, "failed to match device.\n");
        return -ENODEV;
    }
    info = of_id->data;

    pmu->dev = &i2c->dev;
    pmu->info = info;
    mutex_init(&pmu->adc_lock);
    if (info == &apple_pmu_i2c_d1972_info)
        pmu->config.precious_reg = d1972_precious_reg;
    i2c_set_clientdata(i2c, pmu);

    pmu->config.reg_bits = info->reg_bits;
    pmu->config.val_bits = info->val_bits;
    pmu->config.max_register = (1u << pmu->config.reg_bits) - 1u;

    pmu->regmap = devm_regmap_init_i2c(i2c, &pmu->config);
    if(IS_ERR(pmu->regmap)) {
        ret = PTR_ERR(pmu->regmap);
        dev_err(&i2c->dev, "failed to create regmap: %d.\n", ret);
        return ret;
    }

    /* Bring-up: with the bus finally working, dump the chip once.  This is
     * cheap now -- it only cost eighteen seconds of boot back when every
     * transfer ran into the 100 ms timeout.
     *
     * What we are looking for: the ADT calls power_ana and power_ldo with
     * 0x020c and 0x0213, which this tree reads as register addresses.  Both
     * read 0x00 and stay 0x00 after a write, which is how a register that
     * does not exist behaves.  AppleD1946PMU::_setLDO takes an LDO *index*
     * (bounds-checked at 0x16) whose voltage register is index + 0x2f, with
     * a shared enable bit at 0x7c for a few of them; read as index + flags,
     * 0x20c and 0x213 are LDO 12 and LDO 19, both in range -- so the real
     * registers would be 0x3b and 0x42.  The dump settles it. */
    {
        static const struct { unsigned first, last; } banks[] = {
            { 0x00, 0xff },
        };
        unsigned b, r, c;
        char line[80];

        for (b = 0; info != &apple_pmu_i2c_d1972_info && b < ARRAY_SIZE(banks); b++)
            for (r = banks[b].first; r <= banks[b].last; r += 16) {
                int n = 0;
                for (c = 0; c < 16 && r + c <= banks[b].last; c++) {
                    unsigned int v = 0;

                    if (info->dump_skip_last && r + c >= info->dump_skip_first &&
                        r + c <= info->dump_skip_last) {
                        n += scnprintf(line + n, sizeof(line) - n, "%s--", c ? " " : "");
                        continue;
                    }
                    n += scnprintf(line + n, sizeof(line) - n, "%s%02x",
                                   c ? " " : "",
                                   regmap_read(pmu->regmap, r + c, &v) ? 0xff : (v & 0xff));
                }
                dev_info(&i2c->dev, "PMU %03x: %s\n", r, line);
            }
    }

    if (info->off && of_device_is_system_power_controller(node)) {
        ret = devm_register_sys_off_handler(&i2c->dev, SYS_OFF_MODE_POWER_OFF_PREPARE,
                                            SYS_OFF_PRIO_DEFAULT,
                                            apple_pmu_power_off_prepare, pmu);
        if (!ret)
            ret = devm_register_sys_off_handler(&i2c->dev, SYS_OFF_MODE_POWER_OFF,
                                                SYS_OFF_PRIO_DEFAULT,
                                                apple_pmu_power_off, pmu);
        if (ret)
            dev_warn(&i2c->dev, "no power-off: %d\n", ret);
    }

    if (info->gpio_cfg && info->ngpio && of_property_read_bool(node, "gpio-controller")) {
        ret = apple_pmu_gpio_register(pmu, info->gpio_cfg, info->ngpio);
        if (ret)
            dev_warn(&i2c->dev, "no GPIOs: %d\n", ret);
    }

    if (info == &apple_pmu_i2c_d1972_info)
        return devm_of_platform_populate(&i2c->dev);

    for_each_child_of_node(node, child)
        of_platform_device_create(child, NULL, &i2c->dev);

    return 0;
}

static struct i2c_driver apple_pmu_i2c_driver = {
    .driver = {
        .name = "apple-pmu-i2c",
        .of_match_table = of_match_ptr(apple_pmu_i2c_of_match),
    },
    .probe = apple_pmu_i2c_probe,
};

static int __init apple_pmu_i2c_init(void)
{
    return i2c_add_driver(&apple_pmu_i2c_driver);
}

subsys_initcall(apple_pmu_i2c_init);
