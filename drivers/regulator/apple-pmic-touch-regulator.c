// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple PMIC touchscreen supply regulators
 *
 * Copyright (C) 2026 Paul Praschl
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

static const struct regulator_ops apple_pmic_touch_regulator_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

/*
 * D2089 (Anya, A7 iPad Air): the touchscreen analog supply is LDO 15 at
 * register 0x84 bit 2. LDOs 13 to 15 share the analog bias in bits 0 and 1
 * of that register, which must be set with any of them; like on the D2207
 * the bias stays set when the touchscreen supply turns off, as other users
 * may need it. The touchscreen core supply is register 0x85 bit 1.
 */
#define APPLE_D2089_LDO_BIAS_SHARED	0x03

static int apple_d2089_touch_analog_enable(struct regulator_dev *rdev)
{
	return regmap_update_bits(rdev_get_regmap(rdev), rdev->desc->enable_reg,
				  rdev->desc->enable_mask | APPLE_D2089_LDO_BIAS_SHARED,
				  rdev->desc->enable_val | APPLE_D2089_LDO_BIAS_SHARED);
}

static const struct regulator_ops apple_d2089_touch_analog_ops = {
	.enable = apple_d2089_touch_analog_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc apple_d2089_touch_analog = {
	.name = "d2089-touch-analog",
	.ops = &apple_d2089_touch_analog_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x84,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2089_touch_core = {
	.name = "d2089-touch-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x02,
	.enable_val = 0x02,
	.disable_val = 0,
};

/*
 * D2089 supplies of the M7 motion coprocessor on the A7 iPads (Apple's
 * /arm-io/uart4/oscar): oscar_power1 pmuL(0x212), LDO index 18, and
 * oscar_power2 pmuL(0x214), LDO index 20, are enable-only switches at
 * register 0x85 bits 2 and 5; sensor_power pmuL(0x202), LDO index 2 (LDO3),
 * is register 0x82 bit 3. iOS 12.5.8's D2089 LDO table (_setLDO at
 * 0xfffffff008689bb8, 12-byte entries at 0xfffffff00715b848) gives these;
 * the same table gives the two touchscreen supplies above. iOS never sets
 * the LDO3 voltage (enable only), so neither does this driver.
 */
static const struct regulator_desc apple_d2089_oscar_core = {
	.name = "d2089-oscar-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2089_oscar_io = {
	.name = "d2089-oscar-io",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x20,
	.enable_val = 0x20,
	.disable_val = 0,
};

/*
 * The 32 kHz clock output the M7 runs from on the iPad mini 3: Apple's device
 * tree gives that board (not the mini 2) function-oscar1_clock = <pmu 'GPIc'
 * 0 0x79fb 0x49fb>. iOS 12.5.8's 'GPIc' function applies (mask 0xfb, value
 * 0x49 on or 0x79 off) to a PMIC register that its index 0 selects. That
 * index-to-register mapping was not found in iOS; register 0x400 (0x79 at
 * boot, next to 0x401 at 0x49) was inferred from a register dump and
 * confirmed on an iPad mini 3: with it at 0x49 the M7 boots, without it the
 * firmware halts with "PMU 32kclk is not working". A clock provider would be
 * the usual form for a PMIC clock output; this follows the other M7 switches.
 */
static const struct regulator_desc apple_d2089_oscar_clk32 = {
	.name = "d2089-oscar-clk32",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x400,
	.enable_mask = 0xfb,
	.enable_val = 0x49,
	.disable_val = 0x79,
};

static const struct regulator_desc apple_d2089_oscar_sensors = {
	.name = "d2089-oscar-sensors",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x82,
	.enable_mask = 0x08,
	.enable_val = 0x08,
	.disable_val = 0,
};

/*
 * August (D2400, J120) pmuL(0x30c) encodes LDO index 12 and options 3,
 * not a register address. In iPadOS 17.7.11 (21H461), _setLDO at
 * 0xfffffff0064bd8b0 indexes 12-byte entries at 0xfffffff005551a54.
 * Entry 12 selects control register 0x312 and enable mask 0x01; the
 * native read/modify/write at 0xfffffff0064bdaac preserves the other bits.
 */
static const struct regulator_desc apple_august_touch_analog = {
	.name = "august-touch-analog",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x312,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
};

/*
 * Amber (D2045, A7 iPhone 5s) pmuL(0x20e): LDO index 14. In iOS 12.5.8
 * (16H88), AppleD2045PMU::_setLDO at 0xfffffff008441950 indexes 12-byte
 * entries at 0xfffffff0070aa494; entry 14 enables with register 0x85 bit 1
 * (read/modify/write), an enable-only switch with no voltage field.
 */
static const struct regulator_desc apple_amber_touch_core = {
	.name = "amber-touch-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x02,
	.enable_val = 0x02,
	.disable_val = 0,
};

/*
 * D2045 supplies of the iPhone 5s's M7 (Apple's /arm-io/uart2/oscar), from
 * the same iOS 12.5.8 AppleD2045PMU LDO table: oscar_power1 pmuL(0x20f),
 * entry 15, is register 0x85 bit 2 and oscar_power2 pmuL(0x211), entry 17,
 * register 0x85 bit 5, enable-only switches as on the D2089; sensor_power
 * pmuL(0x203), entry 3 (LDO4), is register 0x82 bit 4. Only the M7 uses LDO4
 * in the N51 device tree. As on the D2089, only the enable is driven: the
 * LDO keeps the voltage iBoot set.
 */
static const struct regulator_desc apple_amber_oscar_core = {
	.name = "amber-oscar-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

static const struct regulator_desc apple_amber_oscar_io = {
	.name = "amber-oscar-io",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x20,
	.enable_val = 0x20,
	.disable_val = 0,
};

static const struct regulator_desc apple_amber_oscar_sensors = {
	.name = "amber-oscar-sensors",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x82,
	.enable_mask = 0x10,
	.enable_val = 0x10,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2186_touch_core = {
	.name = "d2186-touch-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x02,
	.enable_val = 0x02,
	.disable_val = 0,
};

/* D2186 camera autofocus VCM LDO (pmuL(0x413), idx 19, reg 0x80 bit 6). */
static const struct regulator_desc apple_d2186_cam_focus = {
	.name = "d2186-cam-focus",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x80,
	.enable_mask = 0x40,
	.enable_val = 0x40,
	.disable_val = 0,
};

/*
 * D2186 supplies of the iPhone 6 and 6 Plus's M8 (Apple's /arm-io/uart8/oscar),
 * from the iOS 12.5.8 (16H88) AppleD2186PMU LDO table (12-byte entries at
 * 0xfffffff007055b08): oscar_power1 pmuL(0x20f), entry 15, is register 0x85
 * bit 2 and oscar_power2 pmuL(0x211), entry 17, register 0x85 bit 5, enable-only
 * switches as on the D2089 and D2045; sensor_power pmuL(0x203), entry 3 (LDO4),
 * is register 0x82 bit 4 (voltage at 0x320, left as iBoot set it; no other user
 * in the N56 or N61 device trees).
 */
static const struct regulator_desc apple_d2186_oscar_core = {
	.name = "d2186-oscar-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2186_oscar_io = {
	.name = "d2186-oscar-io",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x20,
	.enable_val = 0x20,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2186_oscar_sensors = {
	.name = "d2186-oscar-sensors",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x82,
	.enable_mask = 0x10,
	.enable_val = 0x10,
	.disable_val = 0,
};

/*
 * Adelyn (iPhone 7): the cameras' rails, enable-only, bit 0 of their LDO or
 * buck registers. LDO19 the sensors' analog supply, buck9 "2V8_UT_AF",
 * LDO8 "2V9_NH_AVDD" and LDO18.
 */
#define APPLE_ADELYN_CAM_RAIL(_id, _name, _reg)				\
static const struct regulator_desc apple_adelyn_##_id = {		\
	.name = _name,							\
	.ops = &apple_pmic_touch_regulator_ops,				\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.enable_reg = _reg,						\
	.enable_mask = 0x01,						\
	.enable_val = 0x01,						\
	.disable_val = 0,						\
}

APPLE_ADELYN_CAM_RAIL(cam_avdd, "adelyn-cam-avdd", 0x31b);
APPLE_ADELYN_CAM_RAIL(cam_avdd2, "adelyn-cam-avdd2", 0x309);
APPLE_ADELYN_CAM_RAIL(cam_avdd3, "adelyn-cam-avdd3", 0x311);
APPLE_ADELYN_CAM_RAIL(cam0, "adelyn-cam0", 0x31a);

static const struct regulator_desc apple_adelyn_touch_core = {
	.name = "adelyn-touch-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x31f,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
	.enable_time = 1000,
	.off_on_delay = 1000,
};

/*
 * Antigua (D2255, iPhone 6s): the cameras' rails, enable-only like the
 * Adelyn's. The 6s's ADT names cam_avdd_ldo pmuL(0x208), LDO index 8, and
 * cam0_ldo pmuL(0x215), LDO index 21; iOS 19H422's LDO table (see below)
 * gives register 0x311 and register 0x306, each with enable mask 0x01.
 */
#define APPLE_ANTIGUA_CAM_RAIL(_id, _name, _reg)			\
static const struct regulator_desc apple_antigua_##_id = {		\
	.name = _name,							\
	.ops = &apple_pmic_touch_regulator_ops,				\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.enable_reg = _reg,						\
	.enable_mask = 0x01,						\
	.enable_val = 0x01,						\
	.disable_val = 0,						\
}

APPLE_ANTIGUA_CAM_RAIL(cam_avdd, "antigua-cam-avdd", 0x311);
APPLE_ANTIGUA_CAM_RAIL(cam0, "antigua-cam0", 0x306);

/*
 * Aria (D2257, A9X iPad Pro): cam1_ldo pmuL(0x208), LDO index 8 (LDO9),
 * enable-only through register 0x313 bit 0 (iPadOS 16.7.16 20H392
 * AppleD2257PMU::_setLDO at 0xfffffff006c53dc4, 12-byte LDO table at
 * 0xfffffff00576a738).
 */
static const struct regulator_desc apple_aria_cam1 = {
	.name = "aria-cam1",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x313,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
};

/*
 * Autumn (D2401, iPad Pro 2 / A10X): the cameras' rails, enable-only, bit 0
 * of their LDO enable registers (iPadOS 17.7.11 21H461 AppleD2401PMU::_setLDO
 * LDO table at 0xfffffff005596094):
 *   cam1_ldo        pmuL(0x208) -> LDO9  -> 0x304
 *   cam_avdd_ldo    pmuL(0x210) -> LDO17 -> 0x307
 *   cam0_ldo        pmuL(0x211) -> LDO18 -> 0x308
 *   sphere_svdd_ldo pmuL(0x212) -> LDO19 -> 0x309
 *   cam_avdd_ldo2   pmuL(0x214) -> LDO21 -> 0x30b
 *   focus_ldo       pmuL(0x21f) -> LDO32 -> 0x302
 */
#define APPLE_AUTUMN_CAM_RAIL(_id, _name, _reg)				\
static const struct regulator_desc apple_autumn_##_id = {		\
	.name = _name,							\
	.ops = &apple_pmic_touch_regulator_ops,				\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.enable_reg = _reg,						\
	.enable_mask = 0x01,						\
	.enable_val = 0x01,						\
	.disable_val = 0,						\
}

APPLE_AUTUMN_CAM_RAIL(cam_avdd, "autumn-cam-avdd", 0x307);
APPLE_AUTUMN_CAM_RAIL(cam_avdd2, "autumn-cam-avdd2", 0x30b);
APPLE_AUTUMN_CAM_RAIL(cam0, "autumn-cam0", 0x308);
APPLE_AUTUMN_CAM_RAIL(cam1, "autumn-cam1", 0x304);
APPLE_AUTUMN_CAM_RAIL(cam_focus, "autumn-cam-focus", 0x302);
APPLE_AUTUMN_CAM_RAIL(cam_sphere, "autumn-cam-sphere", 0x309);

/*
 * Antigua (D2255, iPhone 6s/6s Plus) pmuL(0x219): LDO index 25, enable-only,
 * through register 0x319 bit 0 (iOS 19H422 LDO table 0xfffffff0059cc58e,
 * _setLDO 0xfffffff0069337f4). iOS turns it off when the PMU driver starts
 * and the touch driver turns it on.
 */
static const struct regulator_desc apple_antigua_touch_core = {
	.name = "antigua-touch-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x319,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
	.enable_time = 1000,
	.off_on_delay = 1000,
};

/*
 * Angel (D2365, iPad 5) pmuL(0x21f): LDO index 31, enable-only, through
 * register 0x31c bit 0 (iOS 0xfffffff006bbe488, 0xfffffff006bbe388,
 * 0xfffffff006bbcdd8). The ADT names only the function, so the register
 * and bit are not yet confirmed by a second source.
 */
static const struct regulator_desc apple_angel_touch_analog = {
	.name = "angel-touch-analog",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x31c,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
};

/*
 * Angel (D2365, iPad 7): the cameras' rails, enable-only like the Adelyn's.
 * The J171's ADT names cam_avdd_ldo pmuL(0x20c), LDO index 12, cam0_ldo
 * pmuL(0x208), index 8, and focus_ldo pmuL(0x30a), index 10. iPadOS 17.7's
 * (21H16) D2365 LDO table, 12-byte entries at 0xfffffff0059a04da, gives
 * registers 0x316, 0x313 and 0x315, each with enable mask 0x01; its entry 31
 * is the 0x31c of the touchscreen supply above.
 */
#define APPLE_ANGEL_CAM_RAIL(_id, _name, _reg)				\
static const struct regulator_desc apple_angel_##_id = {		\
	.name = _name,							\
	.ops = &apple_pmic_touch_regulator_ops,				\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.enable_reg = _reg,						\
	.enable_mask = 0x01,						\
	.enable_val = 0x01,						\
	.disable_val = 0,						\
}

APPLE_ANGEL_CAM_RAIL(cam_avdd, "angel-cam-avdd", 0x316);
APPLE_ANGEL_CAM_RAIL(cam0, "angel-cam0", 0x313);
APPLE_ANGEL_CAM_RAIL(cam_focus, "angel-cam-focus", 0x315);

/*
 * D2207 (Arabela, iPad Air 2) pmuL(0x20e): LDO index 14, enable-only, at
 * register 0x84 bit 2 (iOS LDO table 0xfffffff005a98774, setLDO
 * 0xfffffff006cec138). LDOs 14 to 16 share bits 0 and 1 of the register,
 * which iOS sets with any of them; they stay set when the touchscreen
 * supply turns off, as other users may need them.
 */
#define APPLE_D2207_LDO14_SHARED	0x03

static int apple_d2207_touch_analog_enable(struct regulator_dev *rdev)
{
	return regmap_update_bits(rdev_get_regmap(rdev), rdev->desc->enable_reg,
				  rdev->desc->enable_mask | APPLE_D2207_LDO14_SHARED,
				  rdev->desc->enable_val | APPLE_D2207_LDO14_SHARED);
}

static const struct regulator_ops apple_d2207_touch_analog_ops = {
	.enable = apple_d2207_touch_analog_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc apple_d2207_touch_analog = {
	.name = "d2207-touch-analog",
	.ops = &apple_d2207_touch_analog_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x84,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

/*
 * D2207 supplies of the M8 motion coprocessor on the iPad Air 2 (Apple's
 * /arm-io/uart8/oscar): oscar_power1 pmuL(0x213), LDO index 19, and
 * oscar_power2 pmuL(0x215), LDO index 21, are enable-only switches at
 * register 0x85 bits 2 and 5; sensor_power pmuL(0x202), LDO index 2 (LDO3),
 * is register 0x82 bit 3. iOS 15.8.8's D2207 LDO table (the one above,
 * 12-byte entries at 0xfffffff005a98774, read by _setLDO at
 * 0xfffffff006cec138) gives these, and none of the three is one of the
 * LDOs 14 to 16 that share bits 0 and 1 of 0x84. The ADT functions are
 * enable-only, so the LDO3 voltage (register 0x318, 2500 mV and up) stays
 * as iBoot left it. The bits are the D2089's.
 */
static const struct regulator_desc apple_d2207_oscar_core = {
	.name = "d2207-oscar-core",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x04,
	.enable_val = 0x04,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2207_oscar_io = {
	.name = "d2207-oscar-io",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x85,
	.enable_mask = 0x20,
	.enable_val = 0x20,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2207_oscar_sensors = {
	.name = "d2207-oscar-sensors",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x82,
	.enable_mask = 0x08,
	.enable_val = 0x08,
	.disable_val = 0,
};

/*
 * D2207 LDO14 (LDO index 13), the core supply of the iPad mini 4's M8
 * (Apple's /arm-io/uart7/oscar function-oscar_power1, pmuL(0x20d), on the
 * J96 and the J97; the Air 2 has a switch, above). Entry 13 of the same
 * iOS 15.8.8 D2207 LDO table, byte-identical in the ipad5 kernelcache:
 * enable at register 0x83 bit 6, voltage at 0x370 (1200 mV and up); index
 * 13 is not one of the indices 14 to 16 that share 0x84 bits 0 and 1. The
 * ADT function is enable-only, so the voltage stays as iBoot left it.
 */
static const struct regulator_desc apple_d2207_ldo14 = {
	.name = "d2207-ldo14",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x83,
	.enable_mask = 0x40,
	.enable_val = 0x40,
	.disable_val = 0,
};

/*
 * D2207 LDO5 (LDO index 4), the supply of the Touch ID sensor of the iPad
 * mini 4 and iPad Air 2 (Apple's mesa node, function-mesa_pwr = pmuL(0x304)
 * on the J81, J96 and J97). Entry 4 of the iOS 15.8.8 D2207 LDO table:
 * enable at register 0x82 bit 5, voltage at 0x328 (1200 mV and up). Nothing
 * else in those device trees uses it. Linux cannot run the sensor, whose
 * data only the Secure Enclave can read, so it only needs switching off.
 */
static const struct regulator_desc apple_d2207_ldo5 = {
	.name = "d2207-ldo5",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x82,
	.enable_mask = 0x20,
	.enable_val = 0x20,
	.disable_val = 0,
};

/*
 * D2257 (Aria, A9X iPad Pro) LDO8 (LDO index 7) and LDO16 (LDO index 15),
 * the two supplies of the 9.7-inch iPad Pro's Touch ID sensor (Apple's
 * /arm-io/spi2/mesa node: function-mesa_pwr = pmuL(0x307) and
 * function-mesa_pwr1v8 = pmuL(0x30f) on the J128). Entries 7 and 15 of the
 * iPadOS 16.7.16 (20H392) AppleD2257PMU LDO table (12-byte entries at
 * 0xfffffff00576a738, read by _setLDO at 0xfffffff006c53da4): enable at
 * registers 0x312 bit 0 and 0x319 bit 0 respectively, voltage from 1200 mV
 * up. Nothing else in the J128 device tree uses either rail. Linux cannot
 * run the sensor, whose data only the Secure Enclave can read, so both
 * rails only need switching off.
 */
static const struct regulator_desc apple_d2257_ldo8 = {
	.name = "d2257-ldo8",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x312,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
};

static const struct regulator_desc apple_d2257_ldo16 = {
	.name = "d2257-ldo16",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x319,
	.enable_mask = 0x01,
	.enable_val = 0x01,
	.disable_val = 0,
};

static const struct regulator_desc apple_chestnut_touch_hv = {
	.name = "chestnut-touch-hv",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x05,
	.enable_mask = 0x10,
	.enable_val = 0x10,
	.disable_val = 0,
	.enable_time = 1000,
	.off_on_delay = 1000,
};

/*
 * Chestnut's panel rail: the ADT's lcd node has function-lcd_ldo = dpLE(0x201),
 * which iOS's AppleChestnutDisplayPMU::setLDO turns into bit (4 << 1) of
 * register 0x05. iOS waits 10 ms after enabling it before releasing reset.
 */
static const struct regulator_desc apple_chestnut_lcd = {
	.name = "chestnut-lcd",
	.ops = &apple_pmic_touch_regulator_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x05,
	.enable_mask = 0x08,
	.enable_val = 0x08,
	.disable_val = 0,
};

/*
 * Acorn (iPhone X display PMU, I2C 0x2a): the touch controller's supply is
 * register 0x05. The ADT's multi-touch node has function-power_ana = dpLE(0x6)
 * and function-power_pulldown = dpLE(0x40); its power-sequence turns the
 * pulldown off and power_ana on. iOS AppleAcornDisplayPMU writes the ADT
 * init value 0x09 to the same register at start; without bits 0x09 the
 * controller stays silent. They are shared with the display and stay set.
 */
#define APPLE_ACORN_TOUCH_SHARED	0x09

static int apple_acorn_touch_analog_enable(struct regulator_dev *rdev)
{
	struct regmap *regmap = rdev_get_regmap(rdev);
	int ret;

	ret = regmap_update_bits(regmap, rdev->desc->enable_reg,
				 APPLE_ACORN_TOUCH_SHARED, APPLE_ACORN_TOUCH_SHARED);
	if (ret)
		return ret;
	msleep(50);
	return regmap_update_bits(regmap, rdev->desc->enable_reg,
				  rdev->desc->enable_mask, rdev->desc->enable_val);
}

static const struct regulator_ops apple_acorn_touch_analog_ops = {
	.enable = apple_acorn_touch_analog_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc apple_acorn_touch_analog = {
	.name = "acorn-touch-analog",
	.ops = &apple_acorn_touch_analog_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = 0x05,
	.enable_mask = 0x46,
	.enable_val = 0x06,
	.disable_val = 0x40,
	.enable_time = 20000,
	/*
	 * The old 1 s delay had no documented basis. The pulldown discharges
	 * the rail on disable; use 100 ms until that time is measured.
	 */
	.off_on_delay = 100000,
};

static int apple_pmic_touch_regulator_probe(struct platform_device *pdev)
{
	const struct regulator_desc *desc;
	struct regulator_config config = { };
	struct device *dev = &pdev->dev;
	struct regulator_dev *rdev;
	struct regmap *regmap;

	desc = device_get_match_data(dev);
	if (!desc)
		return dev_err_probe(dev, -EINVAL, "missing regulator match data\n");

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV,
				     "parent PMIC has no regmap\n");

	config.dev = dev;
	config.of_node = dev->of_node;
	config.init_data = of_get_regulator_init_data(dev, dev->of_node, desc);
	config.regmap = regmap;

	rdev = devm_regulator_register(dev, desc, &config);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id apple_pmic_touch_regulator_of_match[] = {
	{
		.compatible = "apple,d2089-touch-analog-regulator",
		.data = &apple_d2089_touch_analog,
	},
	{
		.compatible = "apple,d2089-touch-core-regulator",
		.data = &apple_d2089_touch_core,
	},
	{
		.compatible = "apple,d2089-oscar-clk32-regulator",
		.data = &apple_d2089_oscar_clk32,
	},
	{
		.compatible = "apple,d2089-oscar-core-regulator",
		.data = &apple_d2089_oscar_core,
	},
	{
		.compatible = "apple,d2089-oscar-io-regulator",
		.data = &apple_d2089_oscar_io,
	},
	{
		.compatible = "apple,d2089-oscar-sensors-regulator",
		.data = &apple_d2089_oscar_sensors,
	},
	{
		.compatible = "apple,august-touch-analog-regulator",
		.data = &apple_august_touch_analog,
	},
	{
		.compatible = "apple,autumn-cam-avdd-regulator",
		.data = &apple_autumn_cam_avdd,
	},
	{
		.compatible = "apple,autumn-cam-avdd2-regulator",
		.data = &apple_autumn_cam_avdd2,
	},
	{
		.compatible = "apple,autumn-cam0-regulator",
		.data = &apple_autumn_cam0,
	},
	{
		.compatible = "apple,autumn-cam1-regulator",
		.data = &apple_autumn_cam1,
	},
	{
		.compatible = "apple,autumn-cam-focus-regulator",
		.data = &apple_autumn_cam_focus,
	},
	{
		.compatible = "apple,autumn-cam-sphere-regulator",
		.data = &apple_autumn_cam_sphere,
	},
	{
		.compatible = "apple,amber-touch-core-regulator",
		.data = &apple_amber_touch_core,
	},
	{
		.compatible = "apple,amber-oscar-core-regulator",
		.data = &apple_amber_oscar_core,
	},
	{
		.compatible = "apple,amber-oscar-io-regulator",
		.data = &apple_amber_oscar_io,
	},
	{
		.compatible = "apple,amber-oscar-sensors-regulator",
		.data = &apple_amber_oscar_sensors,
	},
	{
		.compatible = "apple,d2186-touch-core-regulator",
		.data = &apple_d2186_touch_core,
	},
	{
		.compatible = "apple,d2186-cam-focus-regulator",
		.data = &apple_d2186_cam_focus,
	},
	{
		.compatible = "apple,d2186-oscar-core-regulator",
		.data = &apple_d2186_oscar_core,
	},
	{
		.compatible = "apple,d2186-oscar-io-regulator",
		.data = &apple_d2186_oscar_io,
	},
	{
		.compatible = "apple,d2186-oscar-sensors-regulator",
		.data = &apple_d2186_oscar_sensors,
	},
	{
		.compatible = "apple,adelyn-cam-avdd-regulator",
		.data = &apple_adelyn_cam_avdd,
	},
	{
		.compatible = "apple,adelyn-cam-avdd2-regulator",
		.data = &apple_adelyn_cam_avdd2,
	},
	{
		.compatible = "apple,adelyn-cam-avdd3-regulator",
		.data = &apple_adelyn_cam_avdd3,
	},
	{
		.compatible = "apple,adelyn-cam0-regulator",
		.data = &apple_adelyn_cam0,
	},
	{
		.compatible = "apple,adelyn-touch-core-regulator",
		.data = &apple_adelyn_touch_core,
	},
	{
		.compatible = "apple,antigua-cam-avdd-regulator",
		.data = &apple_antigua_cam_avdd,
	},
	{
		.compatible = "apple,antigua-cam0-regulator",
		.data = &apple_antigua_cam0,
	},
	{
		.compatible = "apple,antigua-touch-core-regulator",
		.data = &apple_antigua_touch_core,
	},
	{
		.compatible = "apple,aria-cam1-regulator",
		.data = &apple_aria_cam1,
	},
	{
		.compatible = "apple,angel-touch-analog-regulator",
		.data = &apple_angel_touch_analog,
	},
	{
		.compatible = "apple,angel-cam-avdd-regulator",
		.data = &apple_angel_cam_avdd,
	},
	{
		.compatible = "apple,angel-cam0-regulator",
		.data = &apple_angel_cam0,
	},
	{
		.compatible = "apple,angel-cam-focus-regulator",
		.data = &apple_angel_cam_focus,
	},
	{
		.compatible = "apple,d2207-touch-analog-regulator",
		.data = &apple_d2207_touch_analog,
	},
	{
		.compatible = "apple,d2207-ldo14-regulator",
		.data = &apple_d2207_ldo14,
	},
	{
		.compatible = "apple,d2207-ldo5-regulator",
		.data = &apple_d2207_ldo5,
	},
	{
		.compatible = "apple,d2207-oscar-core-regulator",
		.data = &apple_d2207_oscar_core,
	},
	{
		.compatible = "apple,d2207-oscar-io-regulator",
		.data = &apple_d2207_oscar_io,
	},
	{
		.compatible = "apple,d2207-oscar-sensors-regulator",
		.data = &apple_d2207_oscar_sensors,
	},
	{
		.compatible = "apple,d2257-ldo8-regulator",
		.data = &apple_d2257_ldo8,
	},
	{
		.compatible = "apple,d2257-ldo16-regulator",
		.data = &apple_d2257_ldo16,
	},
	{
		.compatible = "apple,acorn-touch-analog-regulator",
		.data = &apple_acorn_touch_analog,
	},
	{
		.compatible = "apple,chestnut-touch-hv-regulator",
		.data = &apple_chestnut_touch_hv,
	},
	{
		.compatible = "apple,chestnut-lcd-regulator",
		.data = &apple_chestnut_lcd,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, apple_pmic_touch_regulator_of_match);

static struct platform_driver apple_pmic_touch_regulator_driver = {
	.probe = apple_pmic_touch_regulator_probe,
	.driver = {
		.name = "apple-pmic-touch-regulator",
		.of_match_table = apple_pmic_touch_regulator_of_match,
	},
};
module_platform_driver(apple_pmic_touch_regulator_driver);

MODULE_AUTHOR("Paul Praschl <praschlpaul@g-p.at>");
MODULE_DESCRIPTION("Apple PMIC touchscreen supply regulators");
MODULE_LICENSE("GPL");
