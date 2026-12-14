// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lightning charging for Apple devices with a Tristar (CBTL1610) port
 * controller and a D2365-family PMIC (D2365, the iPad Air 2's D2207 or the
 * A7 iPads' D2089).
 *
 * iBoot leaves the PMIC input-current limit at 100 mA. On every attachment
 * this driver identifies the source and grants what it advertises, up to the
 * board maximum:
 *   USB-C cable: CC level on the orientation-selected lane (1.5 A / 3 A)
 *   USB-A cable: Apple D+/D- divider (BrickID) on both Tristar mux banks
 *   BC1.2 charging port (CDP or DCP) on the oriented USB pair: 1.5 A
 *   USB host: what the USB device controller reports through vbus_draw
 *             above 500 mA (an Apple host's current grant)
 * Anything unidentified gets the fallback, the 500 mA of a USB 2.0 port.
 *
 * The mux shares the USB data lines, and mux changes have stalled USB data.
 * The USB device controller cannot see VBUS, so this driver is the port's
 * attach detector and owns its data role: USB data stays off from attach
 * until the source is identified, at most TRISTAR_HOLD_MS. A host's
 * advertisement (CDP, USB-C current) is therefore measured before its
 * session begins, and the mux is never sampled while USB data is on. A source event during a session re-reads only
 * the capability frame: the same cable in the same orientation keeps its
 * identification.
 *
 * Once the source is identified, the PMU events that can mean a source change
 * neither lower the input limit nor identify the source again, as in iOS 16:
 * they pause the ramp, and the status is read again 50 ms after the last one.
 * Only a lost input ends the grant. Before identification, such an event
 * restarts it. A grant ramps the way iOS does: 100 mA held for 100 ms, then
 * 100 mA steps 10 ms apart. ADC completion is an event of its own.
 *
 * Copyright The Orchard Linux contributors
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/iio/adc/apple-pmic.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#include "apple_tristar_accessory.h"
#include "apple_tristar_idbus.h"

/* PMIC connection state: bit 0 is "connected" on every PMIC */
#define TRISTAR_CHG_CONNECTED_NOW	BIT(0)
#define TRISTAR_CHG_ADC_START		BIT(7)	/* D2207 ADC control */
#define TRISTAR_CHG_ADC_LATCH		GENMASK(7, 3)	/* D2207 ADC control + 1 */
#define D2365_CHARGE_CURRENT		0xa08
#define D2365_CHARGE_CURRENT_CAP	0xa0c
#define D2365_CHARGE_CURRENT_STEP_MA	50
/*
 * The battery charge-current limit of the other PMICs, from the setter iOS
 * calls with AppleARMPMUCharger's charge limit (power-source vtable slot
 * 0x100 on iOS 16 and 17, 0xf8 on iOS 12). Each writes only this register,
 * with code 0 for 0 mA, and caps the code by the register after it:
 *   D2207 (iPadOS 15.8.8), D2089 and D2045 (iOS 12.5.8): 0x4c6, one byte,
 *   50 mA (D2045: 30 mA) per code; the input limit is 0x4c0.
 *   D2355 (iPadOS 16.7.16 and 17.7.11): 0x456-0x457, 10 mA per code, high
 *   byte first.
 *   D2231 (iPadOS 16.7.16): 0x1f4-0x1f5, as on the D2355.
 */
#define D2207_CHARGE_CURRENT		0x4c6
#define D2355_CHARGE_CURRENT		0x456
#define D2231_CHARGE_CURRENT		0x1f4

/* Raw little-endian apple,charge-currents records from the ADT. */
struct tristar_charge_band {
	__le16 lo, hi;	/* signed hundredths of a degree Celsius, inclusive */
	__le32 count;
	struct {
		__le16 vmax_mv, ma;
	} tiers[];
} __packed;

struct tristar_charger;
struct tristar_pack;

/* How the source holds up under the present grant, as a chip can tell. */
enum tristar_sag {
	TRISTAR_SAG_NONE,	/* the input holds */
	TRISTAR_SAG_UNSURE,	/* no usable sample this time: hold the step */
	TRISTAR_SAG_DROOP,	/* the source sags: back off a step */
	TRISTAR_SAG_FAULT,	/* outside the safe range: fall back */
};

static enum tristar_sag tristar_vbus_sag(struct tristar_charger *chg,
					 unsigned int *at_ma);

/* Keep shared charging policy independent of the PMIC input-limit registers. */
struct tristar_chip_info {
	/*
	 * Optional: tell input sag while a grant is above the fallback or
	 * aims above 1 A. A board with a VBUS ADC reads it; one without
	 * could report the PMIC's input-collapse state instead. @at_ma starts
	 * as the current grant and may be overridden when the chip caught the
	 * collapse before withdrawal.
	 */
	enum tristar_sag (*input_sag)(struct tristar_charger *chg,
				      unsigned int *at_ma);
	/* Optional: clear chip-private sag state on disconnect or new attachment. */
	void (*reset_sag)(struct tristar_charger *chg);
	int (*prepare)(struct tristar_charger *chg);
	bool (*pack_allows)(struct tristar_charger *chg, const struct tristar_pack *pack);
	unsigned int status_size, control_size;
	u8 adc_error_mask;
	bool strict_limit_errors;
	bool require_pack_telemetry;
	bool invalidate_on_line;
	int (*read_limit)(struct tristar_charger *chg, unsigned int *code);
	int (*write_limit)(struct tristar_charger *chg, unsigned int code);
	unsigned int (*code_ma)(struct tristar_charger *chg, unsigned int code);
	unsigned int (*ma_code)(struct tristar_charger *chg, unsigned int ma);
	int (*read_status)(struct tristar_charger *chg, unsigned int *status);
	unsigned int handoff_code;
	unsigned int attach_code;
	unsigned int online_status;
	unsigned int ramp_step_ms;
	unsigned int fallback_code;
};

/*
 * Where a PMIC keeps the charger registers, relative to the banks the
 * device tree gives, and how its ADC is driven. The functions are the same
 * on both PMICs; the addresses are not.
 */
static const struct tristar_chip_info tristar_d2365_chip;
static const struct tristar_chip_info tristar_d2355_chip;
static const struct tristar_chip_info tristar_d2231_chip;
static const struct tristar_chip_info tristar_d2045_chip;

#define TRISTAR_PLUG_EVENTS_MAX		2

struct tristar_pmic {
	const struct tristar_chip_info *chip;
	u8 connected;		/* status bank: connection state */
	u8 connected_new;	/* the bit that also marks a new connection */
	u8 status;		/* status bank: battery charger state */
	u8 input_limit;		/* control bank: input-current limit */
	u8 adc_start;		/* written to the ADC bank to start a conversion */
	u8 adc_result;		/* ADC bank: two result bytes */
	bool adc_rearm;		/* clear the start bit and latch after a read */
	u8 adc_latch;		/* ADC control + 1 bits cleared on rearm, 0: bits 7:3 */
	/* Events that latch on plug and unplug; all must be armed for sleep wake. */
	unsigned int plug_events[TRISTAR_PLUG_EVENTS_MAX];
	unsigned int nplug_events;
	/*
	 * The battery charge-current limit, as an absolute PMIC register; 0
	 * when not known. Code 0 stops charging the battery while the input
	 * stays on: what iOS writes for AppleARMPMUCharger's charge limit 0
	 * (the PoSM hold of optimized charging, PredictiveChargingInhibit).
	 */
	u16 charge_current;
	/* Two bytes, high byte first; else one */
	bool charge_current_wide;
};

/*
 * D2365 (iPad 5, iPad 6), from iOS 16 AppleD2365PMUPowerSource. iPadOS
 * 17.7.11 (21H461) AppleD2365PMUPowerSource::setChargeCurrentLimit writes
 * only 0xa08, min(mA, 3150) / 50 under the 0xa0c cap; AppleARMPMUCharger
 * gives it 0 mA while its charge limit holds the charge and leaves the
 * input-current limit as it is.
 */
static const struct tristar_pmic tristar_d2365 = {
	.chip = &tristar_d2365_chip,
	.charge_current = D2365_CHARGE_CURRENT,
	.connected = 0x09,
	.connected_new = BIT(1),
	.status = 0x0a,
	.input_limit = 0x03,
	.adc_start = 0x01,
	.adc_result = 0x01,
	.plug_events = { 72 },
	.nplug_events = 1,
};

/*
 * D2207 (iPad Air 2), from iOS 15.8 AppleD2207PMU: connection state 0x60,
 * charger state 0x62, input limit 0x4c0, ADC control 0x500 with the result
 * at 0x502. A conversion starts with bit 7 and the channel, 6 for the
 * Tristar's BrickID line; iOS clears the start bit and the latch in 0x501
 * after each read. The plug event is event 0.
 */
static const struct tristar_pmic tristar_d2207 = {
	.chip = &tristar_d2365_chip,
	.charge_current = D2207_CHARGE_CURRENT,
	.connected = 0x00,
	.connected_new = BIT(3),
	.status = 0x02,
	.input_limit = 0x00,
	.adc_start = TRISTAR_CHG_ADC_START | 6,
	.adc_result = 0x02,
	.adc_rearm = true,
	.plug_events = { 0 },
	.nplug_events = 1,
};

/*
 * D2089 (A7 iPads), from iOS 12 AppleD2089PMU and AppleD2089PMUPowerSource:
 * the D2207's layout. The power source reads the 13 status bytes at 0x60
 * and takes bit 0 of 0x60 as connected, needing bit 3 as well for a new
 * connection; it writes the input limit to 0x4c0 as (mA - 75) / 12.5. The
 * ADC starts with bit 7 and the channel in 0x500 (6 for the Tristar's
 * BrickID line, the ADT's function-brick_id_voltage), returns 12 bits at
 * 0x502 that iOS scales for channel 6 as this driver does, and is cleared
 * through 0x501 and 0x500 after each read. ADC done is event 89; the plug
 * event is event 0.
 */
static const struct tristar_pmic tristar_d2089 = {
	.chip = &tristar_d2365_chip,
	.charge_current = D2207_CHARGE_CURRENT,
	.connected = 0x00,
	.connected_new = BIT(3),
	.status = 0x02,
	.input_limit = 0x00,
	.adc_start = TRISTAR_CHG_ADC_START | 6,
	.adc_result = 0x02,
	.adc_rearm = true,
	.plug_events = { 0 },
	.nplug_events = 1,
};

/*
 * D2045 (iPhone 5s), from iOS 12 AppleD2045PMUPowerSource, which is the
 * D2089's code with other constants: the same status bank at 0x60
 * (connected 0x60 bit 0, a new connection bit 3, charger state 0x62), the
 * same limit byte at 0x4c0 and ADC at 0x500. The limit encoding differs
 * (tristar_d2045_code_ma) and rearm clears ADC control + 1 bits 7:1
 * (and w8,w8,#1). Lightning detect is ADC channel 6, from the N51 ADT
 * tristar function-brick_id_voltage. ADC done is event 89; the plug event
 * is event 0.
 */
static const struct tristar_pmic tristar_d2045 = {
	.chip = &tristar_d2045_chip,
	.charge_current = D2207_CHARGE_CURRENT,
	.connected = 0x00,
	.connected_new = BIT(3),
	.status = 0x02,
	.input_limit = 0x00,
	.adc_start = TRISTAR_CHG_ADC_START | 6,
	.adc_result = 0x02,
	.adc_rearm = true,
	.adc_latch = GENMASK(7, 1),
	.plug_events = { 0 },
	.nplug_events = 1,
};

/*
 * D2355 reads connection state via its own status callback and a companion ADC.
 * Events 40 and 42 (status byte 0x85 bits 0 and 2) latch on USB plug and unplug.
 */
static const struct tristar_pmic tristar_d2355 = {
	.chip = &tristar_d2355_chip,
	.charge_current = D2355_CHARGE_CURRENT,
	.charge_current_wide = true,
	.adc_start = 1,
	.adc_result = 1,
	.plug_events = { 40, 42 },
	.nplug_events = 2,
};

/*
 * D2231 (J98a, J99a), from iOS 16.7.16 AppleD2231Charger: the D2355's way
 * of setting the input current, its own registers (tristar_d2231_regs), and
 * the Tristar's BrickID line on the Aria's ADC as on the J127. Event 3
 * (0x50 bit 3, beside the attach bit 0x60 bit 3) latches on plug and unplug;
 * it is the event iOS takes as a power-source change.
 */
static const struct tristar_pmic tristar_d2231 = {
	.chip = &tristar_d2231_chip,
	.charge_current = D2231_CHARGE_CURRENT,
	.charge_current_wide = true,
	.adc_start = 1,
	.adc_result = 1,
	.plug_events = { 3 },
	.nplug_events = 1,
};

/* The legacy binding places ADC completion between the line and source events. */
#define TRISTAR_IRQ_LINE		0
#define TRISTAR_IRQ_ADC			1
#define TRISTAR_IRQS_MAX		16

/* Input-current limit encoding: mA = code * 12.5 + 75 */
#define TRISTAR_CHG_HANDOFF_CODE	0x02	/* 100 mA, as iBoot leaves it */
#define TRISTAR_CHG_FALLBACK_CODE	0x22	/* 500 mA */

/* Tristar (CBTL1610) registers */
#define CBTL_MUX_ROUTE			0x01
#define CBTL_MUX_STATE			0x03	/* also the BC1.2 excitation */
#define CBTL_CAP_STATUS			0x0c
#define CBTL_CAP_RESPONSE		0x20
#define CBTL_CAP_LEN			8

#define TRISTAR_POLL_MS			100
#define TRISTAR_IDLE_POLL_MS		2000
/* Identify this long after an attach or a source event. */
#define TRISTAR_LOOK_MS			300
/*
 * USB data waits at most this long for an identification. A half-inserted
 * plug reads as no signature, so until then a missing one is looked for again.
 */
#define TRISTAR_HOLD_MS			1000
/*
 * The input-current ramp of iOS 16 (AppleARMPMUCharger): from nothing it
 * writes 100 mA and holds it for 100 ms, then steps up 100 mA at a time,
 * each step waiting a tenth of a millisecond per mA of the previous one.
 * Steps down go to the new target at once.
 */
#define TRISTAR_RAMP_HOLD_MS		100
#define TRISTAR_RAMP_STEP_MA		100
/* After the last PMU source event, the ramp waits this long, as iOS does. */
#define TRISTAR_EVENT_DEBOUNCE_MS	50
/* More source events than this per second means something is stuck. */
#define TRISTAR_IRQ_STORM		200
/*
 * A source that drops out under a grant above 1 A and is then identified
 * again as the same source is capped this far below that grant until
 * unplug, never below 1 A by this rule (tristar_event_sag()).
 */
#define TRISTAR_EVENT_SAG_STEP_MA	200
#define TRISTAR_EVENT_SAG_MIN_MA	1000
/*
 * Lightning VBUS telemetry bounds (mV) for low-voltage (5 V) charging:
 * overvoltage (> 5.5 V, e.g. high-voltage PD) and severe brownout (< 4.35 V)
 * fault to the fallback; normal cable/adapter droop below 4.5 V caps the
 * input current by backing off a step instead of terminating charging.
 */
#define TRISTAR_VBUS_MAX_MV		5500
#define TRISTAR_VBUS_DROOP_MV		4500
#define TRISTAR_VBUS_FAULT_MV		4350
#define TRISTAR_VBUS_READ_RETRIES	3

/*
 * Charge control from user space, on a PMIC whose battery charge-current
 * limit is known (tristar_pmic.charge_current): charge_behaviour
 * inhibit-charge holds the charge current at 0 while the input keeps
 * powering the system, and the charge limit (charge_control_end_threshold)
 * holds it the same way from the end threshold until the capacity falls
 * below the start threshold, by default TRISTAR_CC_HYST_PCT below the end.
 * Neither discharges the battery. The properties go on the battery's power
 * supply, where UPower and desktop battery settings look for them. Off by
 * default (end 100, auto): the charge current is then never touched by
 * them. Holding needs a capacity no older than TRISTAR_CC_STALE_MS and
 * above TRISTAR_CC_FLOOR_PCT; without one the battery charges as normal.
 */
#define TRISTAR_CC_POLL_MS		5000
#define TRISTAR_CC_STALE_MS		60000
#define TRISTAR_CC_FLOOR_PCT		10
#define TRISTAR_CC_FLOOR_HYST_PCT	5
#define TRISTAR_CC_HYST_PCT		5
#define TRISTAR_CHARGE_BEHAVIOURS \
	(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) | \
	 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE))

enum tristar_phase {
	TRISTAR_EMPTY,
	TRISTAR_SETTLING,
	TRISTAR_RAMPING,
	TRISTAR_CHARGING,
	TRISTAR_FAULT,
};

/* Capability-frame routes, as decoded by the Tristar firmware */
enum cbtl_route {
	CBTL_ROUTE_NONE,
	CBTL_ROUTE_USB0,
	CBTL_ROUTE_UART0,
	CBTL_ROUTE_MBUS,
	CBTL_ROUTE_USBC,
	CBTL_ROUTE_UART2,
};

struct tristar_charger {
	const struct tristar_chip_info *chip;
	void *chip_data;
	bool probe_ready;
	struct device *dev;
	struct regmap *regmap;
	struct regmap *adc_regmap;
	struct i2c_client *tristar;
	struct power_supply *psy;
	struct usb_role_switch *role_sw;
	struct workqueue_struct *wq;	/* frozen across system sleep */
	struct delayed_work poll_work;
	struct completion adc_done;
	int irqs[TRISTAR_IRQS_MAX];
	unsigned int nirqs;
	unsigned int irq_source;
	int plug_irqs[TRISTAR_PLUG_EVENTS_MAX]; /* wake the system */
	unsigned int nplug_irqs;
	unsigned int plug_irqs_wake_armed;
	const struct tristar_pmic *pmic;
	u32 status_base;
	u32 control_base;
	u32 adc_base;
	unsigned int max_ma;
	/* The battery's voltage-max-design-microvolt, 0 when not given */
	int pack_vmax_uv;
	struct iio_channel *vbus;
	struct iio_channel *adc_iio;
	struct notifier_block adc_nb;
	unsigned int sag_limit_ma;	/* input cap found by sag, 0 for none */
	unsigned int vbus_read_errors;
	bool sag_seen;			/* one sag sample, awaiting a second */
	bool input_fault;
	/* The grant a source event withdrew: written lock-free by the handlers */
	unsigned int event_code;
	/* That grant, while the source is identified again; 0 for none */
	unsigned int event_grant_ma;

	/* Serializes policy state and PMIC/Tristar sequences. */
	struct mutex lock;

	/*
	 * Event attribution: a new epoch invalidates an identification in
	 * progress. D2355 line and source handlers can run on separate IRQ
	 * threads and must each invalidate the grant under consideration.
	 */
	atomic_t epoch;
	bool adc_waiting;
	u64 storm_start_ns;
	unsigned int storm_count;
	/* Last source event on the PMU line after identification, 0: none */
	u64 line_ns;

	enum tristar_phase phase;
	bool online;
	bool present;
	bool stopping;
	bool handoff_fallback;	/* handoff fell back to code 0; retry baseline */
	/* Force full source identification if an event arrives after retained sleep. */
	bool reidentify_on_event;
	unsigned int code;	/* last verified input limit */
	unsigned int target_code;
	unsigned int source_ma;
	/* USB data is on for this attachment: the mux must stay untouched. */
	bool usb_on;
	/* What the USB host allows (vbus_draw) */
	unsigned int usb_ma;
	/*
	 * From prepare to complete of a system sleep: the device controller's
	 * reports are its own suspend, not the host's.
	 */
	bool sleeping;
	/* A report held over sleep, applied at complete */
	bool usb_report_held;
	unsigned int usb_report_ma;
	enum power_supply_usb_type usb_type;
	/* The identified cable, to recognize it after a source event. */
	bool cable_known;
	bool usbc;
	unsigned int orientation;
	char source[96];
	u64 attach_ns;		/* next identification at attach_ns + LOOK_MS */
	u64 hold_ns;		/* identification round started */
	u64 step_ns;		/* last ramp step, 0: the ramp has not started */
	u64 step_wait_ns;	/* before the next step up */
	u64 guard_ns;
	const struct tristar_charge_band *bands, *bands_end, *band;
	unsigned int boot_charge_code, charge_cap;
	bool charge_verified;
	/* Charge control (TRISTAR_CC_*): the boot charge current was read */
	bool cc_supported;
	/* Serializes the user settings below; never held around other locks. */
	struct mutex cc_lock;
	enum power_supply_charge_behaviour behaviour;
	unsigned int charge_end;
	int charge_start;		/* < 0: charge_end - TRISTAR_CC_HYST_PCT */
	/* Under lock: */
	struct power_supply *battery;	/* the extension's power supply */
	bool cc_ext;
	bool cc_kick;			/* settings changed: check at once */
	u64 cc_checked_ns;
	int capacity;
	u64 capacity_ns;
	bool capacity_read;
	bool cc_low;			/* below the floor: charge as normal */
	bool charge_held;		/* user space holds the charge */
	bool sleep_held;		/* held over a sleep inside the band */
	bool charge_forced;		/* the charge current is held at 0 */
	unsigned int epoch_seen;
	/* Lightning accessory policy, on boards with a role switch */
	struct tristar_accessory *acc;
	/* ID-bus GetID ran for this attachment (boards without chg->acc) */
	bool id_read;
	/* USB data is on, but the device controller is held off for a USB host role. */
	bool usb_held;
};

static unsigned int tristar_d2365_code_ma(struct tristar_charger *chg, unsigned int code)
{
	return code * 25 / 2 + 75;
}

/* Round down: quantization must never exceed a permitted current. */
static unsigned int tristar_d2365_ma_code(struct tristar_charger *chg, unsigned int ma)
{
	return ma <= 75 ? 0 : (ma - 75) * 2 / 25;
}

static int tristar_d2365_read_limit(struct tristar_charger *chg,
				    unsigned int *code)
{
	return regmap_read(chg->regmap,
			   chg->control_base + chg->pmic->input_limit, code);
}

static int tristar_d2365_write_limit(struct tristar_charger *chg,
				     unsigned int code)
{
	return regmap_write(chg->regmap,
			    chg->control_base + chg->pmic->input_limit, code);
}

static int tristar_d2365_read_status(struct tristar_charger *chg,
				     unsigned int *status)
{
	return regmap_read(chg->regmap,
			   chg->status_base + chg->pmic->status, status);
}

static const struct tristar_chip_info tristar_d2365_chip = {
	.input_sag = tristar_vbus_sag,
	.adc_error_mask = 0x80,
	.read_limit = tristar_d2365_read_limit,
	.write_limit = tristar_d2365_write_limit,
	.code_ma = tristar_d2365_code_ma,
	.ma_code = tristar_d2365_ma_code,
	.read_status = tristar_d2365_read_status,
	.handoff_code = TRISTAR_CHG_HANDOFF_CODE,
	.attach_code = TRISTAR_CHG_HANDOFF_CODE,
	.fallback_code = TRISTAR_CHG_FALLBACK_CODE,
};

/*
 * D2045: mA = code * 10 + 70, 70 to 2620 mA. iOS 12 AppleD2045PMUPowerSource
 * computes the code as (mA * 10 - 700) / 100 and treats 0xff as 2620 mA;
 * iBoot's 100 mA is code 3 (its handler compares the limit with 3).
 */
static unsigned int tristar_d2045_code_ma(struct tristar_charger *chg, unsigned int code)
{
	return code * 10 + 70;
}

/* Round down: quantization must never exceed a permitted current. */
static unsigned int tristar_d2045_ma_code(struct tristar_charger *chg, unsigned int ma)
{
	return ma <= 70 ? 0 : min((ma - 70) / 10, 0xffU);
}

#define TRISTAR_D2045_HANDOFF_CODE	0x03	/* 100 mA */
#define TRISTAR_D2045_FALLBACK_CODE	0x2b	/* 500 mA */

static const struct tristar_chip_info tristar_d2045_chip = {
	.adc_error_mask = 0x80,
	.read_limit = tristar_d2365_read_limit,
	.write_limit = tristar_d2365_write_limit,
	.code_ma = tristar_d2045_code_ma,
	.ma_code = tristar_d2045_ma_code,
	.read_status = tristar_d2365_read_status,
	.handoff_code = TRISTAR_D2045_HANDOFF_CODE,
	.attach_code = TRISTAR_D2045_HANDOFF_CODE,
	.fallback_code = TRISTAR_D2045_FALLBACK_CODE,
};

static unsigned int tristar_code_ma(struct tristar_charger *chg, unsigned int code)
{
	return chg->chip->code_ma(chg, code);
}

static unsigned int tristar_ma_code(struct tristar_charger *chg, unsigned int ma)
{
	return chg->chip->ma_code(chg, ma);
}

static int tristar_set_code(struct tristar_charger *chg, unsigned int code)
{
	unsigned int readback;
	int ret;

	ret = chg->chip->write_limit(chg, code);
	if (!ret)
		ret = chg->chip->read_limit(chg, &readback);
	if (!ret && readback != code)
		ret = -EIO;
	if (!ret)
		WRITE_ONCE(chg->code, code);
	return ret;
}

static void tristar_reset_sag(struct tristar_charger *chg)
{
	if (chg->chip->reset_sag)
		chg->chip->reset_sag(chg);
}

static int tristar_set_handoff(struct tristar_charger *chg)
{
	int ret = tristar_set_code(chg, chg->chip->handoff_code);

	chg->handoff_fallback = false;
	if (ret && chg->chip->handoff_code && chg->chip->strict_limit_errors) {
		ret = tristar_set_code(chg, 0);
		if (!ret)
			chg->handoff_fallback = true;
	}
	return ret;
}

static void tristar_withdraw(struct tristar_charger *chg, unsigned int code)
{
	if (READ_ONCE(chg->code) > code && tristar_set_code(chg, code))
		dev_crit(chg->dev, "Withdrawal write failed; input limit unverified\n");
}

/* ---- Battery ---- */

struct tristar_pack {
	int capacity;
	int temp;
	int voltage_uv;
	int current_ua;
	bool full;
};

static const struct tristar_charge_band *tristar_next_band(const struct tristar_charge_band *band)
{
	return (const void *)&band->tiers[le32_to_cpu(band->count)];
}

static bool tristar_valid_bands(const struct tristar_charge_band *band, size_t len)
{
	int prev_hi = S16_MIN;

	while (len >= sizeof(*band)) {
		unsigned int n = le32_to_cpu(band->count), i;
		int lo = (s16)le16_to_cpu(band->lo);
		int hi = (s16)le16_to_cpu(band->hi);
		size_t size = struct_size(band, tiers, n);

		if (!n || n > 5 || size > len || lo < prev_hi || hi < lo)
			return false;
		for (i = 1; i < n; i++)
			if (le16_to_cpu(band->tiers[i].vmax_mv) <=
			    le16_to_cpu(band->tiers[i - 1].vmax_mv))
				return false;
		prev_hi = hi;
		len -= size;
		band = tristar_next_band(band);
	}
	return len == 0;
}

static int tristar_read_charge_code(struct tristar_charger *chg, unsigned int *code)
{
	u8 bytes[2];
	int ret;

	if (!chg->pmic->charge_current_wide)
		return regmap_read(chg->regmap, chg->pmic->charge_current, code);
	ret = regmap_bulk_read(chg->regmap, chg->pmic->charge_current, bytes, 2);
	if (!ret)
		*code = bytes[0] << 8 | bytes[1];
	return ret;
}

static int tristar_write_charge_code(struct tristar_charger *chg, unsigned int code)
{
	u8 bytes[2] = { code >> 8, code };

	if (!chg->pmic->charge_current_wide)
		return regmap_write(chg->regmap, chg->pmic->charge_current, code);
	return regmap_bulk_write(chg->regmap, chg->pmic->charge_current, bytes, 2);
}

static void tristar_init_charge_current(struct tristar_charger *chg)
{
	const struct tristar_charge_band *bands;
	int len, ret;

	if (!chg->pmic->charge_current)
		return;
	ret = tristar_read_charge_code(chg, &chg->boot_charge_code);
	if (ret) {
		dev_warn(chg->dev, "boot charge current unreadable (%d), keeping input temperature guard\n",
			 ret);
		return;
	}
	chg->cc_supported = true;
	if (chg->pmic != &tristar_d2365)
		return;
	bands = of_get_property(chg->dev->of_node, "apple,charge-currents", &len);
	if (!bands || len <= 0 || !tristar_valid_bands(bands, len))
		return;
	if (regmap_read(chg->regmap, D2365_CHARGE_CURRENT_CAP, &chg->charge_cap))
		chg->charge_cap = 0x1f;	/* iOS attachCharger read-error default */
	chg->charge_cap &= GENMASK(5, 0);
	chg->bands = bands;
	chg->bands_end = (const void *)((const u8 *)bands + len);
}

static bool tristar_band_contains(const struct tristar_charge_band *band, s64 temp)
{
	return temp >= (s16)le16_to_cpu(band->lo) && temp <= (s16)le16_to_cpu(band->hi);
}

static unsigned int tristar_charge_ma(struct tristar_charger *chg, int temp, int mv)
{
	const struct tristar_charge_band *band = chg->band;
	s64 centidegrees = (s64)temp * 10;
	unsigned int i;

	/* At a shared endpoint iOS keeps the last matching band. */
	if (!band || !tristar_band_contains(band, centidegrees)) {
		for (band = chg->bands; band != chg->bands_end; band = tristar_next_band(band))
			if (tristar_band_contains(band, centidegrees))
				break;
		chg->band = band == chg->bands_end ? NULL : band;
	}
	if (!chg->band)
		return 0;
	for (i = 0; i < le32_to_cpu(band->count); i++)
		if (mv <= le16_to_cpu(band->tiers[i].vmax_mv))
			return le16_to_cpu(band->tiers[i].ma);
	return 0;
}

static int tristar_set_charge_code(struct tristar_charger *chg, unsigned int code, bool *changed)
{
	unsigned int hw;
	int ret;

	ret = tristar_read_charge_code(chg, &hw);
	if (ret || hw == code)
		return ret;
	ret = tristar_write_charge_code(chg, code);
	if (!ret)
		ret = tristar_read_charge_code(chg, &hw);
	if (!ret && hw != code)
		ret = -EIO;
	if (!ret && changed)
		*changed = true;
	return ret;
}

static int tristar_update_charge_current(struct tristar_charger *chg, const struct tristar_pack *pack)
{
	int mv = pack->voltage_uv / 1000;
	unsigned int ma = tristar_charge_ma(chg, pack->temp, mv);
	unsigned int code = min(ma / D2365_CHARGE_CURRENT_STEP_MA, chg->charge_cap);
	bool held = chg->charge_held || chg->sleep_held;
	bool changed = false;
	int ret;

	/* Charge control holds the charge: no current into the battery. */
	if (held)
		code = 0;
	ret = tristar_set_charge_code(chg, code, &changed);
	if (!ret)
		chg->charge_forced = held;
	if (changed && !held)
		dev_info(chg->dev, "charge current %u mA (temp %d dC, vbat %d mV)\n",
			 code * D2365_CHARGE_CURRENT_STEP_MA, pack->temp, mv);
	return ret;
}

static int tristar_read_pack(struct tristar_charger *chg, struct tristar_pack *pack)
{
	struct power_supply *battery = power_supply_get_by_name("battery");
	union power_supply_propval val;
	int ret;

	if (!battery)
		return -ENODEV;
	ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_PRESENT, &val);
	if (!ret && val.intval != 1)
		ret = -ENODEV;
	if (!ret)
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_CAPACITY, &val);
	if (!ret && (val.intval < 0 || val.intval > 100))
		ret = -ERANGE;
	if (!ret) {
		pack->capacity = val.intval;
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_TEMP, &val);
	}
	if (!ret) {
		pack->temp = val.intval;
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	}
	if (!ret) {
		pack->voltage_uv = val.intval;
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	}
	if (!ret)
		pack->current_ua = val.intval;
	pack->full = false;
	if (!ret && chg->chip->require_pack_telemetry) {
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_CAPACITY_LEVEL, &val);
		if (!ret)
			pack->full = val.intval == POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	}
	power_supply_put(battery);
	return ret;
}

/*
 * The pack's charge-voltage maximum, from the monitored battery (the boot
 * loader fills it from the ADT's gas-gauge vac-levels). The D2355 window
 * ends at it; without it, that window keeps its apple,pack-limits maximum.
 */
static void tristar_read_battery_info(struct tristar_charger *chg)
{
	struct power_supply_battery_info *info;

	if (power_supply_get_battery_info(chg->psy, &info))
		return;
	if (info->voltage_max_design_uv >= 3800000 && info->voltage_max_design_uv <= 4600000)
		chg->pack_vmax_uv = info->voltage_max_design_uv;
	else if (info->voltage_max_design_uv > 0)
		dev_warn(chg->dev, "ignoring battery voltage maximum %d uV\n",
			 info->voltage_max_design_uv);
	power_supply_put_battery_info(chg->psy, info);
}

/* ---- Charge control ---- */

static const enum power_supply_property tristar_cc_props[] = {
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

/* The start threshold in effect: never above the end. Caller holds cc_lock. */
static unsigned int tristar_cc_start(struct tristar_charger *chg)
{
	int start = chg->charge_start;

	if (start < 0)
		start = max_t(int, chg->charge_end - TRISTAR_CC_HYST_PCT, 0);
	return min_t(unsigned int, start, chg->charge_end);
}

static int tristar_cc_get(struct power_supply *psy,
			  const struct power_supply_ext *ext, void *data,
			  enum power_supply_property psp,
			  union power_supply_propval *val)
{
	struct tristar_charger *chg = data;

	mutex_lock(&chg->cc_lock);
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD)
		val->intval = tristar_cc_start(chg);
	else if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD)
		val->intval = chg->charge_end;
	else
		val->intval = chg->behaviour;
	mutex_unlock(&chg->cc_lock);
	return 0;
}

static int tristar_cc_set(struct power_supply *psy,
			  const struct power_supply_ext *ext, void *data,
			  enum power_supply_property psp,
			  const union power_supply_propval *val)
{
	struct tristar_charger *chg = data;
	int value = val->intval;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (value < 0 || value >= BITS_PER_LONG ||
		    !(TRISTAR_CHARGE_BEHAVIOURS & BIT(value)))
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (value < 0 || value > 100)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	/* Either threshold may be written first: the start applies up to the end. */
	mutex_lock(&chg->cc_lock);
	if (psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		chg->behaviour = value;
	else if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD)
		chg->charge_start = value;
	else
		chg->charge_end = value;
	mutex_unlock(&chg->cc_lock);

	/* Read the capacity and apply it at the next poll, now. */
	WRITE_ONCE(chg->cc_kick, true);
	mod_delayed_work(chg->wq, &chg->poll_work, 0);
	power_supply_changed(psy);
	return 0;
}

static int tristar_cc_writeable(struct power_supply *psy,
				const struct power_supply_ext *ext, void *data,
				enum power_supply_property psp)
{
	return 1;
}

static const struct power_supply_ext tristar_cc_ext = {
	.name = "apple-tristar-charge-control",
	.charge_behaviours = TRISTAR_CHARGE_BEHAVIOURS,
	.properties = tristar_cc_props,
	.num_properties = ARRAY_SIZE(tristar_cc_props),
	.get_property = tristar_cc_get,
	.set_property = tristar_cc_set,
	.property_is_writeable = tristar_cc_writeable,
};

static void tristar_cc_unregister(void *data)
{
	struct tristar_charger *chg = data;

	/* The poll still runs: it reads the capacity through chg->battery. */
	mutex_lock(&chg->lock);
	power_supply_unregister_extension(chg->battery, &tristar_cc_ext);
	power_supply_put(chg->battery);
	chg->battery = NULL;
	mutex_unlock(&chg->lock);
}

/*
 * The controls go on the battery once its gauge has registered, the one
 * tristar_read_pack() reads. Caller holds lock.
 */
static void tristar_cc_register(struct tristar_charger *chg)
{
	struct power_supply *battery;
	int ret;

	if (chg->cc_ext)
		return;
	battery = power_supply_get_by_name("battery");
	if (!battery)
		return;
	chg->cc_ext = true;
	ret = power_supply_register_extension(battery, &tristar_cc_ext,
					      chg->dev, chg);
	if (ret) {
		power_supply_put(battery);
		dev_warn(chg->dev, "no charge control on the battery: %pe\n",
			 ERR_PTR(ret));
		return;
	}
	/* Not _or_reset: the action takes the lock held here. */
	ret = devm_add_action(chg->dev, tristar_cc_unregister, chg);
	if (ret) {
		power_supply_unregister_extension(battery, &tristar_cc_ext);
		power_supply_put(battery);
		dev_warn(chg->dev, "no charge control on the battery: %pe\n",
			 ERR_PTR(ret));
		return;
	}
	chg->battery = battery;
}

static bool tristar_cc_capacity_fresh(struct tristar_charger *chg, u64 now)
{
	return chg->capacity_read &&
	       now - chg->capacity_ns < (u64)TRISTAR_CC_STALE_MS * NSEC_PER_MSEC;
}

static void tristar_cc_read_capacity(struct tristar_charger *chg, u64 now)
{
	union power_supply_propval val;

	if (!chg->battery ||
	    power_supply_get_property(chg->battery, POWER_SUPPLY_PROP_CAPACITY, &val) ||
	    val.intval < 0 || val.intval > 100)
		return;
	chg->capacity = val.intval;
	chg->capacity_ns = now;
	chg->capacity_read = true;
}

/*
 * Whether user space holds the charge now: inhibit-charge always, the charge
 * limit from the end threshold until the capacity falls below the start.
 * Only with a fresh capacity above the floor. Caller holds lock.
 */
static bool tristar_cc_hold(struct tristar_charger *chg, u64 now)
{
	enum power_supply_charge_behaviour behaviour;
	unsigned int start, end;

	mutex_lock(&chg->cc_lock);
	behaviour = chg->behaviour;
	end = chg->charge_end;
	start = tristar_cc_start(chg);
	mutex_unlock(&chg->cc_lock);

	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO && end >= 100)
		return false;
	if (!tristar_cc_capacity_fresh(chg, now))
		return false;
	if (chg->capacity <= TRISTAR_CC_FLOOR_PCT)
		chg->cc_low = true;
	else if (chg->capacity > TRISTAR_CC_FLOOR_PCT + TRISTAR_CC_FLOOR_HYST_PCT)
		chg->cc_low = false;
	if (chg->cc_low)
		return false;
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return true;
	if (end >= 100)
		return false;
	if (chg->capacity >= end)
		return true;
	if (chg->capacity < start)
		return false;
	return chg->charge_held;
}

/*
 * Write what charge control wants: 0 while held, the boot charge current
 * once released. With a charge-current table, tristar_guard() writes the
 * table's current within a second instead. Caller holds lock.
 */
static void tristar_cc_apply(struct tristar_charger *chg)
{
	bool held = chg->charge_held || chg->sleep_held;

	if (!held && (!chg->charge_forced || chg->bands))
		return;
	if (tristar_set_charge_code(chg, held ? 0 : chg->boot_charge_code, NULL)) {
		dev_err_ratelimited(chg->dev, "battery charge current %s failed\n",
				    held ? "hold" : "restore");
		return;
	}
	chg->charge_forced = held;
}

/* Every TRISTAR_CC_POLL_MS, and at once after a change. Caller holds lock. */
static void tristar_charge_control(struct tristar_charger *chg, u64 now)
{
	bool held;

	if (!chg->cc_supported)
		return;
	if (!READ_ONCE(chg->cc_kick) && chg->cc_checked_ns &&
	    now - chg->cc_checked_ns < (u64)TRISTAR_CC_POLL_MS * NSEC_PER_MSEC)
		return;
	WRITE_ONCE(chg->cc_kick, false);
	chg->cc_checked_ns = now;

	tristar_cc_register(chg);
	tristar_cc_read_capacity(chg, now);
	held = tristar_cc_hold(chg, now);
	if (held != chg->charge_held)
		dev_info(chg->dev, "battery charging %s at %d%%\n",
			 held ? "held" : "resumed", chg->capacity);
	chg->charge_held = held;
	tristar_cc_apply(chg);
}

/*
 * Asleep, nothing reads the capacity: inside the band of the charge limit,
 * hold the charge until resume, so a night on the charger does not charge
 * through the end threshold. Caller holds lock.
 */
static void tristar_cc_suspend(struct tristar_charger *chg)
{
	unsigned int start, end;

	if (!chg->cc_supported || chg->charge_held)
		return;
	mutex_lock(&chg->cc_lock);
	end = chg->charge_end;
	start = tristar_cc_start(chg);
	mutex_unlock(&chg->cc_lock);
	if (end >= 100 || chg->cc_low ||
	    !tristar_cc_capacity_fresh(chg, ktime_get_ns()) ||
	    chg->capacity < start)
		return;
	chg->sleep_held = true;
	tristar_cc_apply(chg);
}

/* Caller holds lock. */
static void tristar_cc_resume(struct tristar_charger *chg)
{
	if (!chg->sleep_held)
		return;
	chg->sleep_held = false;
	WRITE_ONCE(chg->cc_kick, true);
}

/*
 * Grants above the fallback are allowed only inside these pack limits.
 *
 * Only the charge current is bounded. A discharge current is the system's
 * own load: more input can only make it smaller, never larger. Bounding it
 * locks the charger at the fallback under a heavy load, because the fallback
 * leaves the pack carrying the whole load and so keeps the current out of
 * the window.
 *
 * The pack voltage has no upper bound. The PMIC's charger ends the charge
 * at the pack's charge voltage on its own, and the input limit does not
 * move that voltage. A full pack sits at its charge voltage, so a bound
 * there withdraws the grant at full charge: the pack then carries the
 * system load until it relaxes below the bound, and the grant ramps again.
 */
static bool tristar_pack_allows_grant(struct tristar_charger *chg, const struct tristar_pack *pack)
{
	if (chg->chip->pack_allows)
		return chg->chip->pack_allows(chg, pack);
	return (chg->bands ? chg->charge_verified : pack->temp >= 50 && pack->temp <= 400) &&
	       pack->voltage_uv >= 3200000 && pack->current_ua <= 3000000;
}

/* ---- Tristar ---- */

static int cbtl_read(struct tristar_charger *chg, u8 reg, u8 *buf, u16 len)
{
	struct i2c_client *client = chg->tristar;
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .len = 1, .buf = &reg },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

static int cbtl_write(struct tristar_charger *chg, u8 reg, u8 value)
{
	struct i2c_client *client = chg->tristar;
	u8 bytes[2] = { reg, value };
	struct i2c_msg msg = { .addr = client->addr, .len = 2, .buf = bytes };
	u8 readback;
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	ret = cbtl_read(chg, reg, &readback, 1);
	return ret ?: readback == value ? 0 : -EIO;
}

static int cbtl_route(struct tristar_charger *chg, u8 value)
{
	return cbtl_write(chg, CBTL_MUX_ROUTE, value);
}

/* Forward CRC-8: seed 0xff, reflected polynomial 0x8c. */
static u8 cbtl_crc(const u8 *data, unsigned int len)
{
	unsigned int crc = 0xff, i, bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
	}
	return crc;
}

/*
 * Decode the routes of the accessory's capability response, as the Tristar
 * firmware's legacy branch and its helper do. Extended layouts and
 * unsuccessful multi-function routes are rejected. Returns false when the
 * layout is not understood.
 */
static bool cbtl_decode(u8 h0, u8 h2, u8 h3, unsigned int orientation,
			enum cbtl_route *first, enum cbtl_route *second)
{
	bool usb = h0 & 0x18, uart = h0 & 0x03, mbus = h0 & 0x04;
	bool usbc = h2 & 0x08, uart2 = false;
	enum cbtl_route tags[2] = { CBTL_ROUTE_NONE, CBTL_ROUTE_NONE };
	unsigned int n = 0;

	if ((h0 & 0x20) || (orientation != 1 && orientation != 2))
		return false;
	/* The helper can replace the legacy flags; byte 2 bit 3 alone is not enough. */
	if (mbus) {
		if (usb && (h0 & 0x03) == 0x01 && (h3 & 0x70) == 0x20) {
			uart = mbus = usbc = false;
		} else if (usbc) {
			if (usb && (h0 & 0x03) == 0x02) {
				uart = mbus = usbc = false;
				uart2 = true;
			} else if ((h0 & 0x1b) == 0x1b) {
				usb = uart = usbc = false;
				uart2 = true;
			} else if ((h0 & 0x1b) == 0x0b) {
				usb = mbus = usbc = false;
				uart2 = true;
			}
		}
	}
	if (usb + uart + mbus + usbc + uart2 >= 3)
		return false;
	if (usb)
		tags[n++] = CBTL_ROUTE_USB0;
	if (uart)
		tags[n++] = CBTL_ROUTE_UART0;
	if (mbus)
		tags[n++] = CBTL_ROUTE_MBUS;
	if (usbc)
		tags[n++] = CBTL_ROUTE_USBC;
	if (uart2)
		tags[1] = CBTL_ROUTE_UART2;
	*first = tags[orientation == 2 ? 1 : 0];
	*second = tags[orientation == 2 ? 0 : 1];
	return true;
}

/*
 * Read the capability frame once. The status byte must be stable around the
 * response, and the response must carry the expected opcode and CRC.
 */
static int cbtl_capability(struct tristar_charger *chg, bool *usbc,
			   unsigned int *orientation)
{
	enum cbtl_route first, second;
	u8 packet[CBTL_CAP_LEN], before, after;
	int ret;

	ret = cbtl_read(chg, CBTL_CAP_STATUS, &before, 1);
	if (ret)
		return ret;
	if ((before & 0x84) != 0x80)
		return -EAGAIN;
	ret = cbtl_read(chg, CBTL_CAP_RESPONSE, packet, sizeof(packet));
	if (!ret)
		ret = cbtl_read(chg, CBTL_CAP_STATUS, &after, 1);
	if (ret)
		goto out;
	if (before != after || packet[0] != 0x75) {
		ret = -EAGAIN;
		goto out;
	}
	if (cbtl_crc(packet, 7) != packet[7]) {
		ret = -EBADMSG;
		goto out;
	}
	*orientation = 1 + !!(after & 0x40);
	if (!cbtl_decode(packet[1] & 0x3f, packet[3] & 0x08, packet[4] & 0x70,
			 *orientation, &first, &second)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	*usbc = first == CBTL_ROUTE_USBC || second == CBTL_ROUTE_USBC;
out:
	/* The response can carry accessory identity; do not keep it. */
	memzero_explicit(packet, sizeof(packet));
	return ret;
}

/* ---- ADC ---- */

/* One conversion; completion arrives as a PMU event. Caller holds lock. */
static int tristar_legacy_adc_raw(struct tristar_charger *chg, unsigned int epoch, int *raw)
{
	u8 value[2];
	int ret;

	reinit_completion(&chg->adc_done);
	WRITE_ONCE(chg->adc_waiting, true);
	ret = regmap_write(chg->adc_regmap, chg->adc_base, chg->pmic->adc_start);
	if (ret) {
		WRITE_ONCE(chg->adc_waiting, false);
		return ret;
	}
	if (!wait_for_completion_timeout(&chg->adc_done, msecs_to_jiffies(500))) {
		WRITE_ONCE(chg->adc_waiting, false);
		return -ETIMEDOUT;
	}
	if (atomic_read(&chg->epoch) != epoch)
		return -ESTALE;
	ret = regmap_bulk_read(chg->adc_regmap, chg->adc_base + chg->pmic->adc_result,
			       value, sizeof(value));
	if (!ret && chg->pmic->adc_rearm) {
		ret = regmap_update_bits(chg->adc_regmap, chg->adc_base,
					 TRISTAR_CHG_ADC_START, 0);
		if (!ret)
			ret = regmap_update_bits(chg->adc_regmap, chg->adc_base + 1,
						 chg->pmic->adc_latch ?: TRISTAR_CHG_ADC_LATCH, 0);
	}
	if (ret)
		return ret;
	if (value[0] & chg->chip->adc_error_mask)
		return -EIO;
	*raw = (value[0] & 0x0f) | (value[1] << 4);
	return 0;
}

static int tristar_adc_mv(struct tristar_charger *chg, unsigned int epoch,
			  unsigned int *mv)
{
	int raw, ret;

	if (IS_REACHABLE(CONFIG_IIO) && chg->adc_iio) {
		ret = iio_read_channel_raw(chg->adc_iio, &raw);
		if (atomic_read(&chg->epoch) != epoch)
			return -ESTALE;
		if (ret == -EAGAIN)
			return -EIO;
	} else {
		ret = tristar_legacy_adc_raw(chg, epoch, &raw);
	}
	if (ret < 0)
		return ret;

	*mv = (((u64)raw * 5000 * 16 + 40 * 65536) / 1000) * 1000 / 65536;
	return 0;
}

/*
 * Route the Tristar mux, optionally excite the other line of the pair for
 * BC1.2 detection, convert, and always restore the mux and the excitation.
 */
static int tristar_mux_sample(struct tristar_charger *chg, const u8 *routes,
			      unsigned int count, u8 excite, unsigned int epoch,
			      unsigned int *mv)
{
	unsigned int i;
	int ret = 0, restore = 0;
	u8 state;

	for (i = 0; i < count && !ret; i++)
		ret = cbtl_route(chg, routes[i]);
	if (!ret) {
		usleep_range(5000, 6000);
		if (excite) {
			ret = cbtl_write(chg, CBTL_MUX_STATE, excite);
			if (!ret)
				msleep(40);
		}
		if (!ret)
			ret = tristar_adc_mv(chg, epoch, mv);
	}
	if (excite)
		restore = cbtl_write(chg, CBTL_MUX_STATE, 0);
	if (!restore)
		restore = cbtl_route(chg, 0);
	if (!restore)
		restore = cbtl_read(chg, CBTL_MUX_STATE, &state, 1);
	if (!restore && state)
		restore = -EIO;
	if (restore) {
		dev_crit(chg->dev, "Tristar mux restore unverified (%d)\n", restore);
		return -EUCLEAN;
	}
	return ret;
}

/* Apple USB-A chargers: D+ and D- divider bands select the BrickID. */
static unsigned int tristar_brick_ma(unsigned int dp, unsigned int dm,
				     unsigned int *id)
{
	static const unsigned int brick_ma[9] = {
		500, 1000, 1000, 2100, 2400, 3000, 1000, 1000, 1000,
	};
	unsigned int p, m;

	if (dp < 1500 || dm < 1500)
		return 0;
	p = dp < 2184 ? 0 : dp < 2880 ? 1 : 2;
	m = dm < 2184 ? 0 : dm < 2880 ? 1 : 2;
	*id = 1 + 3 * p + m;
	return brick_ma[*id - 1];
}

/* ---- Identification ---- */

struct tristar_ident {
	unsigned int ma;		/* the source's advertisement, 0: none */
	enum power_supply_usb_type type;
	bool sampled;			/* the mux was used */
	bool usbc;			/* capability frame, valid if sampled */
	unsigned int orientation;
	char what[96];
};

/* Mux routes per bank: D- and D+ through the USB-selected bank. */
static const u8 tristar_dminus[2][2] = { { 0x11, 0x1d }, { 0x10, 0xd0 } };
static const u8 tristar_dplus[2][2] = { { 0x11, 0x1c }, { 0x10, 0xc0 } };

/*
 * BC1.2 primary and secondary detection on the oriented USB pair, as iOS
 * does for an ordinary USB source (5de33e4, 5de35dc): with the measured line
 * routed to the ADC, the Tristar excites the pair for 40 ms (register 0x03:
 * 9 while D- is measured, 10 while D+ is, plus 2 on the high bank; 5ff5a08).
 * A primary D- of 326-899 mV means a charging port; the secondary D+ then
 * tells a CDP (below 326 mV) from a DCP. Both may draw 1.5 A.
 */
static int tristar_identify_bc12(struct tristar_charger *chg, unsigned int bank,
				 unsigned int epoch, struct tristar_ident *id)
{
	unsigned int dm, dp;
	int ret;

	ret = tristar_mux_sample(chg, tristar_dminus[bank], 2, 9 + 2 * bank,
				 epoch, &dm);
	if (ret)
		return ret;
	if (dm < 326 || dm > 899) {
		dev_dbg(chg->dev, "BC1.2 primary detection: D- %u mV, no charging port\n", dm);
		return 0;
	}
	ret = tristar_mux_sample(chg, tristar_dplus[bank], 2, 10 + 2 * bank,
				 epoch, &dp);
	if (ret)
		return ret;
	id->ma = 1500;
	id->type = dp < 326 ? POWER_SUPPLY_USB_TYPE_CDP : POWER_SUPPLY_USB_TYPE_DCP;
	snprintf(id->what, sizeof(id->what),
		 "USB charging port (%s, BC1.2 D- %u mV, D+ %u mV)",
		 id->type == POWER_SUPPLY_USB_TYPE_CDP ? "CDP" : "DCP", dm, dp);
	return 0;
}

static int tristar_identify_usbc(struct tristar_charger *chg, unsigned int orientation,
				 unsigned int epoch, struct tristar_ident *id)
{
	/* Lane 0 is sampled through route 0xc0, lane 1 through 0x0c. */
	static const u8 lanes[2] = { 0xc0, 0x0c };
	unsigned int mv[2], sel = orientation == 2 ? 1 : 0, cc_ma;
	int ret, lane;

	/*
	 * The firmware reads only the orientation-selected lane. The other is
	 * logged as evidence; it is not a CC advertisement.
	 */
	for (lane = 0; lane < 2; lane++) {
		ret = tristar_mux_sample(chg, &lanes[lane], 1, 0, epoch, &mv[lane]);
		if (ret)
			return ret;
	}
	cc_ma = mv[sel] >= 1230 ? 3000 : mv[sel] >= 660 ? 1500 : 0;
	if (cc_ma < 1500) {
		/* Default USB power: a charging port may still allow 1.5 A. */
		ret = tristar_identify_bc12(chg, orientation - 1, epoch, id);
		if (ret)
			return ret;
		if (id->ma > cc_ma)
			return 0;
	}
	id->ma = cc_ma;
	id->type = POWER_SUPPLY_USB_TYPE_C;
	if (cc_ma)
		snprintf(id->what, sizeof(id->what),
			 "USB-C power source advertising %u.%u A (CC %u mV, other lane %u mV)",
			 cc_ma / 1000, cc_ma % 1000 / 100, mv[sel], mv[!sel]);
	else
		snprintf(id->what, sizeof(id->what),
			 "USB-C source with default USB power (CC %u mV, other lane %u mV)",
			 mv[sel], mv[!sel]);
	return 0;
}

static int tristar_identify_usba(struct tristar_charger *chg, unsigned int orientation,
				 unsigned int epoch, struct tristar_ident *id)
{
	unsigned int bank_ma[2], bank_id[2] = { 0, 0 }, dp, dm, brick;
	int ret, bank;

	for (bank = 0; bank < 2; bank++) {
		ret = tristar_mux_sample(chg, tristar_dminus[bank], 2, 0, epoch, &dm);
		if (!ret)
			ret = tristar_mux_sample(chg, tristar_dplus[bank], 2, 0, epoch, &dp);
		if (ret)
			return ret;
		bank_ma[bank] = tristar_brick_ma(dp, dm, &bank_id[bank]);
	}
	if (bank_ma[0] && bank_ma[1] && bank_id[0] != bank_id[1]) {
		/* Disagreeing banks: trust the lower advertisement. */
		id->ma = min(bank_ma[0], bank_ma[1]);
		brick = bank_ma[0] < bank_ma[1] ? bank_id[0] : bank_id[1];
	} else {
		bank = bank_ma[0] ? 0 : 1;
		id->ma = bank_ma[bank];
		brick = bank_id[bank];
	}
	if (id->ma) {
		id->type = POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID;
		snprintf(id->what, sizeof(id->what), "Apple USB-A charger, BrickID %u (%u.%u A)",
			 brick, id->ma / 1000, id->ma % 1000 / 100);
		return 0;
	}
	ret = tristar_identify_bc12(chg, orientation - 1, epoch, id);
	if (!ret && !id->ma)
		snprintf(id->what, sizeof(id->what),
			 "USB-A source without charger signature (computer, hub or generic charger)");
	return ret;
}

/* Caller holds lock. */
static int tristar_identify(struct tristar_charger *chg, struct tristar_ident *id)
{
	unsigned int epoch = atomic_read(&chg->epoch), orientation;
	const char *holder;
	bool usbc;
	u8 route, state;
	int ret;

	id->ma = 0;
	id->type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	id->sampled = false;
	holder = tristar_accessory_holds(chg->acc, &id->ma);
	if (holder) {
		/*
		 * The accessory policy holds the port: the mux is not ours to
		 * sample, and no cable is known to compare after a source event.
		 */
		id->type = POWER_SUPPLY_USB_TYPE_ACA;
		id->usbc = false;
		id->orientation = 0;
		strscpy(id->what, holder, sizeof(id->what));
		return 0;
	}
	ret = cbtl_read(chg, CBTL_MUX_ROUTE, &route, 1);
	if (!ret)
		ret = cbtl_read(chg, CBTL_MUX_STATE, &state, 1);
	if (ret)
		return ret;
	if (route || state) {
		snprintf(id->what, sizeof(id->what), "unknown source (mux busy %02x/%02x)",
			 route, state);
		return 0;
	}
	ret = cbtl_capability(chg, &usbc, &orientation);
	if (ret) {
		snprintf(id->what, sizeof(id->what), "unidentified cable (capability frame %d)",
			 ret);
		return 0;
	}
	id->sampled = true;
	id->usbc = usbc;
	id->orientation = orientation;
	if (usbc)
		return tristar_identify_usbc(chg, orientation, epoch, id);
	return tristar_identify_usba(chg, orientation, epoch, id);
}

/* ---- Policy ---- */

/*
 * What the USB host allows. As in iOS 16 (IOUSBDeviceController), only the
 * USB session changes it: a reset, a disconnect or a suspend reported by the
 * device controller, or the end of the attachment. A PMU source event does
 * not. Caller holds lock.
 */
static unsigned int tristar_usb_ma(struct tristar_charger *chg)
{
	return chg->usb_ma;
}

/*
 * Turn USB data on or hold it off. A failed hold counts as on: the mux is
 * then left alone. While the accessory policy holds the port as a USB host,
 * the device controller stays off even with USB data on; the next poll after
 * the policy lets go turns it on. Stopping always turns it on. Caller holds
 * lock.
 */
static void tristar_set_usb(struct tristar_charger *chg, bool on)
{
	unsigned int ma;
	bool held = on && !chg->stopping && tristar_accessory_holds(chg->acc, &ma);
	int ret = usb_role_switch_set_role(chg->role_sw,
					   on && !held ? USB_ROLE_DEVICE : USB_ROLE_NONE);

	chg->usb_held = held && !ret;
	if (ret)
		dev_err(chg->dev, "cannot turn USB data %s (%d)\n", on ? "on" : "off", ret);
	chg->usb_on = on || ret;
	if (!chg->usb_on) {
		chg->usb_ma = 0;
		chg->usb_report_held = false;
	}
}

/* The highest grant the source allows, up to the board and VBUS maximums. */
static unsigned int tristar_target_code(struct tristar_charger *chg)
{
	unsigned int ma = max(chg->source_ma, tristar_usb_ma(chg));
	unsigned int cap = chg->sag_limit_ma ?
			   min(chg->max_ma, chg->sag_limit_ma) : chg->max_ma;

	if (ma <= tristar_code_ma(chg, chg->chip->fallback_code))
		return chg->chip->fallback_code;
	return tristar_ma_code(chg, min(ma, cap));
}

/* Follow a changed allowance once the source is identified. Caller holds lock. */
static void tristar_update_target(struct tristar_charger *chg)
{
	if (chg->phase != TRISTAR_RAMPING && chg->phase != TRISTAR_CHARGING)
		return;
	chg->target_code = tristar_target_code(chg);
	if (chg->code > chg->target_code) {
		tristar_withdraw(chg, chg->target_code);
		chg->phase = TRISTAR_CHARGING;
	} else if (chg->code < chg->target_code && chg->phase == TRISTAR_CHARGING) {
		chg->phase = TRISTAR_RAMPING;
		chg->step_ns = 0;
	}
}

/* Turn on a device controller held off for a host role the policy gave back. Caller holds lock. */
static void tristar_unhold_usb(struct tristar_charger *chg)
{
	unsigned int ma;

	if (chg->usb_held && !tristar_accessory_holds(chg->acc, &ma))
		tristar_set_usb(chg, true);
}

/* Caller holds lock. */
static void tristar_new_attachment(struct tristar_charger *chg, u64 now)
{
	/* Before anything else: a host must not start a session yet. */
	tristar_set_usb(chg, false);
	chg->present = true;
	chg->reidentify_on_event = false;
	chg->sag_limit_ma = 0;
	WRITE_ONCE(chg->event_code, 0);
	chg->event_grant_ma = 0;
	chg->vbus_read_errors = 0;
	chg->sag_seen = false;
	chg->input_fault = false;
	chg->phase = TRISTAR_SETTLING;
	chg->attach_ns = now;
	chg->hold_ns = now;
	chg->source[0] = '\0';
	chg->source_ma = 0;
	chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	chg->cable_known = false;
	chg->id_read = false;
	chg->epoch_seen = atomic_read(&chg->epoch);
	WRITE_ONCE(chg->line_ns, 0);
	if (tristar_set_code(chg, chg->chip->attach_code))
		dev_crit(chg->dev, "Attach write failed; input limit unverified\n");
	else
		chg->handoff_fallback = false;
	tristar_reset_sag(chg);
	dev_dbg(chg->dev, "power connected, identifying source\n");
}

/* Caller holds lock. */
static void tristar_mux_fault(struct tristar_charger *chg)
{
	chg->phase = TRISTAR_FAULT;
	strscpy(chg->source, "Tristar mux restore failed", sizeof(chg->source));
	tristar_withdraw(chg, chg->chip->fallback_code);
	dev_err(chg->dev, "Tristar mux restore unverified; holding the fallback until reboot\n");
}

/* Start the grant for the identified source: ramp up to it. Caller holds lock. */
static void tristar_grant(struct tristar_charger *chg)
{
	chg->target_code = tristar_target_code(chg);
	if (chg->code > chg->target_code)
		tristar_withdraw(chg, chg->target_code);
	chg->phase = chg->code < chg->target_code ? TRISTAR_RAMPING : TRISTAR_CHARGING;
	chg->step_ns = 0;
	dev_dbg(chg->dev, "%s: up to %u mA\n", chg->source,
		tristar_code_ma(chg, chg->target_code));
}

/*
 * A source event withdrew a grant above 1 A and identification found the
 * same source again: it could not hold that current. A 2.4 A brick under
 * load drops out at about 2.0 to 2.2 A, and a computer's USB-C port at
 * about 2.08 A (D2355 events 40 and 53 on the J128). Without a cap the ramp
 * climbs back to the same level and the source drops out again, a sawtooth
 * between the fallback and 2.1 A every ten seconds or so. Cap the input
 * 200 mA below the withdrawn grant for the rest of the attachment, never
 * below 1 A by this rule; an unplug clears it. It only ever lowers the
 * limit. Caller holds lock.
 */
static void tristar_event_sag(struct tristar_charger *chg, bool same)
{
	unsigned int grant_ma = chg->event_grant_ma, cap_ma;

	chg->event_grant_ma = 0;
	if (!same || grant_ma <= TRISTAR_EVENT_SAG_MIN_MA)
		return;
	cap_ma = max_t(unsigned int, grant_ma - TRISTAR_EVENT_SAG_STEP_MA,
		       TRISTAR_EVENT_SAG_MIN_MA);
	if (chg->sag_limit_ma && chg->sag_limit_ma <= cap_ma)
		return;
	chg->sag_limit_ma = cap_ma;
	dev_info(chg->dev, "source dropped out at %u mA; capping input to %u mA\n",
		 grant_ma, cap_ma);
}

/*
 * Take an identification and turn USB data on. Even a charger signature does
 * not rule out a host: some ports show one until a device draws current. A
 * BC1.2 dedicated charging port does: it shorts D+ to D-, so no host is behind
 * it, and the controller's pull-up on that pair reads as a bus reset and a
 * source event, which would start the identification over every few seconds.
 * USB data stays off on a DCP; a port that changes its mode later is a new
 * source event and is identified again. Caller holds lock.
 */
static void tristar_accept(struct tristar_charger *chg, const struct tristar_ident *id)
{
	tristar_event_sag(chg, chg->source_ma == id->ma && !strcmp(chg->source, id->what));
	strscpy(chg->source, id->what, sizeof(chg->source));
	chg->source_ma = id->ma;
	chg->usb_type = id->type;
	chg->cable_known = id->sampled;
	chg->usbc = id->usbc;
	chg->orientation = id->orientation;
	tristar_set_usb(chg, chg->chip != &tristar_d2365_chip ||
			id->type != POWER_SUPPLY_USB_TYPE_DCP);
	tristar_grant(chg);
}

/*
 * A source event while USB data is on. The mux must stay untouched, but the
 * capability frame can be read: the same cable in the same orientation means
 * the same source, and its identification still applies. A source swapped
 * between two cables of one kind faster than the poll is not told apart, and
 * neither is a USB-C source lowering its Rp without a detach (usb-c.md).
 * Anything else is a new attachment. Caller holds lock.
 */
static void tristar_reconfirm(struct tristar_charger *chg, u64 now, bool expired)
{
	unsigned int orientation;
	bool usbc;
	int ret;

	if (!chg->cable_known) {
		/* Nothing to compare with: keep the session at the fallback. */
		tristar_event_sag(chg, false);
		tristar_grant(chg);
		return;
	}
	ret = cbtl_capability(chg, &usbc, &orientation);
	if (!ret && atomic_read(&chg->epoch) == chg->epoch_seen &&
	    usbc == chg->usbc && orientation == chg->orientation) {
		dev_dbg(chg->dev, "same cable after the source event\n");
		tristar_event_sag(chg, true);
		tristar_grant(chg);
		return;
	}
	chg->epoch_seen = atomic_read(&chg->epoch);
	if (!expired)
		return;		/* look again on the next poll */
	dev_dbg(chg->dev, "cable changed during the USB session (%d)\n", ret);
	tristar_new_attachment(chg, now);
}

static void tristar_run_identification(struct tristar_charger *chg, u64 now)
{
	bool expired = (s64)(now - chg->hold_ns) >= (s64)TRISTAR_HOLD_MS * NSEC_PER_MSEC;
	struct tristar_ident id;
	int ret;

	if (chg->usb_on) {
		tristar_reconfirm(chg, now, expired);
		return;
	}
	/*
	 * iOS reads the cable's digital ID on every attach before touching the
	 * data lines, then samples only the route the ID selects. Boards with
	 * an accessory policy do that through chg->acc; on all other boards,
	 * issue one GetID here so the Tristar's capability window is populated
	 * before tristar_identify() reads it. Session-time re-reads take the
	 * tristar_reconfirm() path above and never touch the ID bus.
	 */
	if (chg->acc) {
		if (!expired && tristar_accessory_identifying(chg->acc))
			return;
	} else if (!chg->id_read) {
		struct tristar_idbus ib = { .client = chg->tristar };
		u8 id[TRISTAR_IDBUS_ID_LEN];
		int id_ret;

		chg->id_read = true;
		id_ret = tristar_idbus_identify(&ib, id);
		memzero_explicit(id, sizeof(id));
		if (id_ret && id_ret != -ENODEV)
			dev_dbg(chg->dev, "ID-bus GetID before identification: %d\n", id_ret);
	}
	ret = tristar_identify(chg, &id);
	if (ret == -EUCLEAN) {
		tristar_mux_fault(chg);
		return;
	}
	if (ret || atomic_read(&chg->epoch) != chg->epoch_seen) {
		/* The source changed while identifying: look again once it settles. */
		chg->epoch_seen = atomic_read(&chg->epoch);
		if (!expired) {
			chg->attach_ns = now;
			return;
		}
		dev_dbg(chg->dev, "source unstable during identification (%d)\n", ret);
		id.ma = 0;
		id.type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		id.sampled = false;
		strscpy(id.what, "unstable source", sizeof(id.what));
	} else if (!id.ma && !expired) {
		return;		/* no signature yet: look again on the next poll */
	}
	tristar_accept(chg, &id);
}

/* A source event less than TRISTAR_EVENT_DEBOUNCE_MS ago holds the ramp. */
static bool tristar_debouncing(struct tristar_charger *chg, u64 now)
{
	u64 line_ns = READ_ONCE(chg->line_ns);

	return line_ns &&
	       (s64)(now - line_ns) < (s64)TRISTAR_EVENT_DEBOUNCE_MS * NSEC_PER_MSEC;
}

/*
 * VBUS at the connector, after the cable's and adapter's IR drop, for boards
 * whose PMIC samples it. A failed read holds the step a few times before it
 * counts as a fault.
 */
static enum tristar_sag tristar_vbus_sag(struct tristar_charger *chg,
					 unsigned int *at_ma)
{
	int mv, ret;

	if (!IS_REACHABLE(CONFIG_IIO) || !chg->vbus)
		return TRISTAR_SAG_NONE;
	ret = iio_read_channel_processed(chg->vbus, &mv);
	if (ret) {
		if (++chg->vbus_read_errors >= TRISTAR_VBUS_READ_RETRIES) {
			dev_warn(chg->dev, "VBUS unreadable (error %d after %u attempts)\n",
				 ret, chg->vbus_read_errors);
			return TRISTAR_SAG_FAULT;
		}
		dev_dbg(chg->dev, "VBUS read error %d (%u/%u), holding step\n",
			ret, chg->vbus_read_errors, TRISTAR_VBUS_READ_RETRIES);
		return TRISTAR_SAG_UNSURE;
	}
	chg->vbus_read_errors = 0;
	if (chg->phase == TRISTAR_RAMPING)
		dev_dbg(chg->dev, "VBUS %d mV at %u mA (target %u mA)\n", mv,
			tristar_code_ma(chg, chg->code),
			tristar_code_ma(chg, chg->target_code));
	if (mv < TRISTAR_VBUS_FAULT_MV || mv > TRISTAR_VBUS_MAX_MV) {
		dev_warn(chg->dev, "VBUS %d mV outside the safe range\n", mv);
		return TRISTAR_SAG_FAULT;
	}
	if (mv < TRISTAR_VBUS_DROOP_MV) {
		dev_dbg(chg->dev, "VBUS droop: %d mV\n", mv);
		return TRISTAR_SAG_DROOP;
	}
	return TRISTAR_SAG_NONE;
}

/*
 * Ask the chip how the source holds up while there is a grant worth
 * watching: a fault falls back, a sag backs off one step and caps the input
 * for this attachment. A sag must show in two samples in a row before the
 * limit is lowered, as the SN2400 driver's foldback debounce does: a single
 * low sample during a load step must not cost the attachment its current.
 * Returns true when the ramp or guard must not go on this time. Caller
 * holds lock.
 */
static bool tristar_check_sag(struct tristar_charger *chg)
{
	unsigned int cur_ma = tristar_code_ma(chg, chg->code);
	unsigned int sag_ma = cur_ma;
	unsigned int fallback_ma = tristar_code_ma(chg, chg->chip->fallback_code);
	enum tristar_sag sag;

	if (!chg->chip->input_sag || chg->input_fault)
		return false;
	if (cur_ma <= fallback_ma && tristar_code_ma(chg, chg->target_code) <= 1000)
		return false;

	sag = chg->chip->input_sag(chg, &sag_ma);
	if (sag == TRISTAR_SAG_DROOP && !chg->sag_seen) {
		chg->sag_seen = true;
		return true;
	}
	chg->sag_seen = false;
	switch (sag) {
	case TRISTAR_SAG_NONE:
		return false;
	case TRISTAR_SAG_UNSURE:
		return true;
	case TRISTAR_SAG_FAULT:
		chg->input_fault = true;
		chg->phase = TRISTAR_FAULT;
		tristar_withdraw(chg, chg->chip->fallback_code);
		dev_warn(chg->dev, "input guard tripped; holding the fallback\n");
		return true;
	case TRISTAR_SAG_DROOP:
		chg->sag_limit_ma = sag_ma > fallback_ma + TRISTAR_RAMP_STEP_MA ?
				    sag_ma - TRISTAR_RAMP_STEP_MA : fallback_ma;
		chg->target_code = tristar_target_code(chg);
		if (chg->code > chg->target_code) {
			tristar_withdraw(chg, chg->target_code);
			chg->phase = TRISTAR_CHARGING;
		} else if (chg->code == chg->target_code) {
			chg->phase = TRISTAR_CHARGING;
		}
		dev_info(chg->dev, "input sags at %u mA; capping input to %u mA\n",
			 sag_ma, tristar_code_ma(chg, chg->target_code));
		return true;
	}
	return false;
}

static void tristar_ramp_step(struct tristar_charger *chg, u64 now)
{
	struct tristar_pack pack;
	unsigned int next, from_ma;
	u64 wait;

	if (tristar_check_sag(chg))
		return;
	from_ma = tristar_code_ma(chg, chg->code);
	if (tristar_debouncing(chg, now) ||
	    (chg->step_ns && now - chg->step_ns < chg->step_wait_ns))
		return;
	if (tristar_read_pack(chg, &pack)) {
		if (chg->chip->require_pack_telemetry)
			tristar_withdraw(chg, chg->chip->fallback_code);
		return;
	}
	if (!tristar_pack_allows_grant(chg, &pack)) {
		chg->phase = TRISTAR_CHARGING;
		tristar_withdraw(chg, chg->chip->fallback_code);
		dev_warn(chg->dev, "battery outside the charging window; holding the fallback\n");
		return;
	}
	if (chg->chip->ramp_step_ms) {
		next = min(chg->target_code, tristar_ma_code(chg, from_ma + TRISTAR_RAMP_STEP_MA));
		wait = chg->chip->ramp_step_ms * NSEC_PER_MSEC;
	} else if (!chg->step_ns && chg->code <= chg->chip->handoff_code) {
		/* From nothing, iOS writes 100 mA and holds it. */
		next = chg->chip->handoff_code;
		wait = TRISTAR_RAMP_HOLD_MS * NSEC_PER_MSEC;
	} else {
		next = min(chg->target_code, tristar_ma_code(chg, from_ma + TRISTAR_RAMP_STEP_MA));
		wait = (u64)(tristar_code_ma(chg, next) - from_ma) * (NSEC_PER_MSEC / 10);
	}
	if (tristar_set_code(chg, next)) {
		chg->phase = TRISTAR_FAULT;
		tristar_withdraw(chg, chg->chip->fallback_code);
		dev_err(chg->dev, "input-limit write failed; holding the fallback\n");
		return;
	}
	chg->step_ns = now;
	chg->step_wait_ns = wait;
	if (next == chg->target_code)
		chg->phase = TRISTAR_CHARGING;
}

/*
 * While ramping, the next step or the end of a debounce is due sooner than the
 * next poll. Caller holds lock. Returns 0 when the usual poll interval applies,
 * which includes a step that could not be taken (an unreadable battery).
 */
static unsigned long tristar_ramp_delay(struct tristar_charger *chg, u64 now)
{
	u64 due = chg->step_ns ? chg->step_ns + chg->step_wait_ns : now;
	u64 line_ns = READ_ONCE(chg->line_ns);

	if (chg->stopping || chg->phase != TRISTAR_RAMPING)
		return 0;
	if (line_ns)
		due = max(due, line_ns + TRISTAR_EVENT_DEBOUNCE_MS * NSEC_PER_MSEC);
	if ((s64)(due - now) <= 0)
		return 0;
	return max(usecs_to_jiffies(div_u64(due - now, NSEC_PER_USEC)), 1UL);
}

/*
 * On the iPad 5 the PMIC returns the input limit to its attach default of
 * 100 mA some 25-400 ms after attach, after the fallback has been written.
 * Put the fallback back; a grant above it was set by a later ramp, so drop
 * to the fallback and ramp again under the usual pack checks. A limit above
 * the one written is put back down at once. Caller holds lock.
 */
static void tristar_check_limit(struct tristar_charger *chg)
{
	unsigned int hw, code = chg->code;

	int ret = chg->chip->read_limit(chg, &hw);

	if (ret) {
		if (chg->chip->strict_limit_errors) {
			tristar_set_code(chg, chg->chip->fallback_code);
			chg->phase = TRISTAR_FAULT;
			dev_err_ratelimited(chg->dev, "input limit unverified (%d); holding fallback\n", ret);
		}
		return;
	}
	if (hw == code)
		return;
	dev_warn_ratelimited(chg->dev, "input limit changed to %u mA by the PMIC; restoring\n",
			     tristar_code_ma(chg, hw));
	if (hw > code) {
		if (tristar_set_code(chg, code))
			dev_crit(chg->dev, "Input-limit write failed; limit unverified\n");
		return;
	}
	if (tristar_set_code(chg, min_t(unsigned int, code, chg->chip->fallback_code))) {
		dev_crit(chg->dev, "Fallback write failed; input limit unverified\n");
		return;
	}
	if (code > chg->chip->fallback_code) {
		chg->phase = TRISTAR_RAMPING;
		chg->step_ns = 0;
	}
}

static void tristar_guard(struct tristar_charger *chg, u64 now)
{
	struct tristar_pack pack;

	if (tristar_check_sag(chg))
		return;
	if (now - chg->guard_ns < NSEC_PER_SEC)
		return;
	chg->guard_ns = now;
	if (chg->phase == TRISTAR_CHARGING)
		tristar_check_limit(chg);
	if (!chg->bands && chg->phase != TRISTAR_CHARGING)
		return;
	if (tristar_read_pack(chg, &pack)) {
		chg->charge_verified = false;
		if (chg->bands || chg->chip->require_pack_telemetry)
			tristar_withdraw(chg, chg->chip->fallback_code);
		return;
	}
	if (chg->bands) {
		chg->charge_verified = !tristar_update_charge_current(chg, &pack);
		if (!chg->charge_verified) {
			tristar_withdraw(chg, chg->chip->fallback_code);
			dev_err_ratelimited(chg->dev, "battery charge-current limit unverified\n");
			return;
		}
	}
	if (chg->phase != TRISTAR_CHARGING)
		return;
	if (chg->code > chg->chip->fallback_code && !tristar_pack_allows_grant(chg, &pack)) {
		tristar_withdraw(chg, chg->chip->fallback_code);
		dev_warn(chg->dev, "battery outside the charging window; holding the fallback\n");
	} else if (chg->code < chg->target_code && tristar_pack_allows_grant(chg, &pack)) {
		/* Back inside the window: no replug needed to charge again. */
		chg->phase = TRISTAR_RAMPING;
		chg->step_ns = 0;
	}
}

/*
 * The hold at probe waits for an attachment, and a bootloader can leave the PMIC
 * reporting none with a cable in. Nothing else would then turn USB data on, and
 * the role set at probe has already ended the controller's own fallback, so give
 * up on the source: USB serial and SSH must not depend on charging. An attachment
 * later holds USB data off again and identifies as usual. Caller holds lock.
 */
static void tristar_no_source(struct tristar_charger *chg, unsigned int status, u64 now)
{
	if (chg->usb_on ||
	    (s64)(now - chg->hold_ns) < (s64)TRISTAR_HOLD_MS * NSEC_PER_MSEC)
		return;
	dev_info(chg->dev, "no source identified (status %#x), turning USB data on\n", status);
	tristar_set_usb(chg, true);
}

/*
 * While the accessory policy holds the port (the camera adapter in USB host
 * mode), the source behind the adapter cannot be identified: take the
 * policy's allowance. Once the policy lets go, identify the source again, or
 * turn on the device controller that tristar_set_usb() held off. Caller
 * holds lock.
 */
static void tristar_follow_accessory(struct tristar_charger *chg, u64 now)
{
	bool charging = chg->phase == TRISTAR_RAMPING || chg->phase == TRISTAR_CHARGING;
	const char *holder;
	unsigned int ma;

	if (!IS_ENABLED(CONFIG_APPLE_TRISTAR_ACCESSORY))
		return;
	holder = tristar_accessory_holds(chg->acc, &ma);
	if (!holder) {
		if (charging && chg->usb_type == POWER_SUPPLY_USB_TYPE_ACA)
			tristar_new_attachment(chg, now);
		else
			tristar_unhold_usb(chg);
		return;
	}
	if (!charging || (chg->usb_type == POWER_SUPPLY_USB_TYPE_ACA && chg->source_ma == ma))
		return;
	strscpy(chg->source, holder, sizeof(chg->source));
	chg->source_ma = ma;
	chg->usb_type = POWER_SUPPLY_USB_TYPE_ACA;
	tristar_update_target(chg);
	dev_dbg(chg->dev, "%s: %u mA\n", holder, ma);
}

/*
 * Input presence is the D2365's connection state 0x189, as iOS 16 decides it
 * (AppleD2365PMUPowerSource): bit 0 is "connected", and a new connection also
 * needs bit 1. The D2207's 0x60 has the same meaning, with bit 3 for a new
 * connection (iOS 15.8 AppleD2207PMU). The charger status 0x18a is not presence. Its bits describe
 * the battery charger: the same method takes bits 1:0 as charging, bit 2 as
 * charge end and bit 4 as charge timeout, for the charging and fully charged
 * state only. It can also read 0 with the input still there: behind the
 * powered camera adapter it alternated between 0x40 and 0 every 100-300 ms
 * during the ramp while 0x189 bit 0 stayed set. iOS's input-current ramp
 * (AppleARMPMUCharger) follows the source's allowance and backs off only when
 * the PMIC reports input limiting, which the D2365 never does, so a charger
 * that finished, timed out or does not charge keeps the grant.
 *
 * The D2207's charger state 0x62 has the same bits. An unreadable connection
 * state says nothing: keep the last decision.
 */
static bool tristar_input_present(struct tristar_charger *chg)
{
	unsigned int connected;

	if (regmap_read(chg->regmap, chg->status_base + chg->pmic->connected, &connected)) {
		dev_err_ratelimited(chg->dev, "PMIC connection state unreadable\n");
		return chg->online;
	}
	if (!(connected & TRISTAR_CHG_CONNECTED_NOW))
		return false;
	return chg->present || (connected & chg->pmic->connected_new);
}

static void tristar_poll(struct work_struct *work)
{
	unsigned long ramp_delay = 0;
	struct tristar_charger *chg = container_of(to_delayed_work(work),
						   struct tristar_charger, poll_work);
	unsigned int status, old_code;
	bool old_online, old_present, old_usb_on;
	u64 now = ktime_get_ns(), line_ns;

	mutex_lock(&chg->lock);
	if (chg->stopping)
		goto out;
	old_code = chg->code;
	old_online = chg->online;
	old_present = chg->present;
	old_usb_on = chg->usb_on;
	if (!chg->present && chg->handoff_fallback) {
		if (!tristar_set_code(chg, chg->chip->handoff_code))
			chg->handoff_fallback = false;
		else if (READ_ONCE(chg->code) && tristar_set_code(chg, 0))
			dev_crit_ratelimited(chg->dev,
					     "Handoff retry failed; input limit unverified\n");
	}
	if (chg->chip->read_status(chg, &status)) {
		tristar_withdraw(chg, chg->chip->fallback_code);
		dev_err_ratelimited(chg->dev, "PMIC status unreadable; holding the fallback\n");
		goto again;
	}
	chg->online = chg->chip->online_status ? status != 0 : tristar_input_present(chg);
	if (!chg->online) {
		/* The hold of the next attachment starts when input returns. */
		chg->hold_ns = now;
		if (chg->present) {
			tristar_set_usb(chg, false);
			chg->present = false;
			chg->reidentify_on_event = false;
			chg->phase = TRISTAR_EMPTY;
			chg->source[0] = '\0';
			chg->source_ma = 0;
			chg->sag_limit_ma = 0;
			WRITE_ONCE(chg->event_code, 0);
			chg->event_grant_ma = 0;
			chg->vbus_read_errors = 0;
			chg->sag_seen = false;
			chg->id_read = false;
			chg->usb_ma = 0;
			chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			if (tristar_set_handoff(chg))
				dev_crit(chg->dev, "Handoff write failed; input limit unverified\n");
			tristar_reset_sag(chg);
			dev_dbg(chg->dev, "disconnected\n");
		}
		tristar_no_source(chg, status, now);
		goto again;
	}
	if (chg->chip->online_status && status != chg->chip->online_status) {
		/* Transitional input state: no grant. */
		tristar_withdraw(chg, chg->chip->fallback_code);
		tristar_no_source(chg, status, now);
		goto again;
	}
	if (!chg->present) {
		tristar_new_attachment(chg, now);
		goto again;
	}
	if (chg->input_fault)
		tristar_withdraw(chg, chg->chip->fallback_code);
	if (chg->phase == TRISTAR_FAULT) {
		/* USB data must not depend on charging working. */
		if (!chg->usb_on)
			tristar_set_usb(chg, true);
		else
			tristar_unhold_usb(chg);
		goto again;
	}
	if (atomic_read(&chg->epoch) != chg->epoch_seen && chg->phase != TRISTAR_SETTLING) {
		/* An event the identification did not see: identify again. */
		unsigned int code = xchg(&chg->event_code, 0);

		if (code)
			chg->event_grant_ma = tristar_code_ma(chg, code);
		if (chg->reidentify_on_event) {
			/*
			 * The cable may have been pulled and plugged in again
			 * while asleep, without a poll seeing the input go
			 * away. Treat it as a new cable: no sag cap or chip
			 * collapse limit from before sleep carries over.
			 */
			chg->reidentify_on_event = false;
			chg->id_read = false;
			chg->sag_limit_ma = 0;
			chg->event_grant_ma = 0;
			chg->sag_seen = false;
			tristar_reset_sag(chg);
			tristar_set_usb(chg, false);
		}
		chg->epoch_seen = atomic_read(&chg->epoch);
		chg->phase = TRISTAR_SETTLING;
		chg->attach_ns = now;
		chg->hold_ns = now;
		dev_dbg(chg->dev, "source event, re-identifying\n");
		goto again;
	}
	chg->reidentify_on_event = false;
	line_ns = READ_ONCE(chg->line_ns);
	if (line_ns && !tristar_debouncing(chg, now)) {
		/* The status was read again after the debounce: the input stayed. */
		cmpxchg(&chg->line_ns, line_ns, 0);
		dev_dbg(chg->dev, "source event debounced, %u mA kept\n",
			tristar_code_ma(chg, chg->code));
	}
	tristar_follow_accessory(chg, now);
	switch (chg->phase) {
	case TRISTAR_SETTLING:
		if ((s64)(now - chg->attach_ns) >= (s64)TRISTAR_LOOK_MS * NSEC_PER_MSEC)
			tristar_run_identification(chg, now);
		break;
	case TRISTAR_RAMPING:
		tristar_ramp_step(chg, now);
		break;
	case TRISTAR_CHARGING:
		tristar_guard(chg, now);
		break;
	default:
		break;
	}
again:
	tristar_charge_control(chg, now);
	if (chg->bands && chg->phase != TRISTAR_CHARGING)
		tristar_guard(chg, now);
	ramp_delay = tristar_ramp_delay(chg, now);
	tristar_accessory_report(chg->acc, chg->usb_ma, chg->phase == TRISTAR_FAULT);
	{
		unsigned int poll_ms = TRISTAR_POLL_MS;

		/*
		 * Settled: the PMU's source events report the next change, so
		 * poll slower. Without them the poll is the only way to see it.
		 */
		if (chg->nirqs > chg->irq_source &&
		    (chg->phase == TRISTAR_EMPTY || chg->phase == TRISTAR_CHARGING) &&
		    !ramp_delay && !chg->sag_seen && !READ_ONCE(chg->line_ns))
			poll_ms = TRISTAR_IDLE_POLL_MS;
		mod_delayed_work(chg->wq, &chg->poll_work,
				 msecs_to_jiffies(poll_ms));
	}
	if (chg->code != old_code || chg->online != old_online ||
	    chg->present != old_present || chg->usb_on != old_usb_on)
		power_supply_changed(chg->psy);
out:
	mutex_unlock(&chg->lock);
	if (ramp_delay)
		mod_delayed_work(chg->wq, &chg->poll_work, ramp_delay);
}

/* ---- PMU events ---- */

/*
 * Drop a grant to the fallback, from an event handler. No policy lock:
 * regmap serializes the write against any sequence in flight, and a grant
 * must never wait for the policy to finish. Returns true if it lowered one.
 */
static bool tristar_event_withdraw(struct tristar_charger *chg)
{
	enum tristar_phase phase = READ_ONCE(chg->phase);
	unsigned int readback, code = READ_ONCE(chg->code);

	if (code <= chg->chip->fallback_code)
		return false;
	/* A grant, not an identification's own setting: tristar_event_sag(). */
	if (phase == TRISTAR_RAMPING || phase == TRISTAR_CHARGING)
		WRITE_ONCE(chg->event_code, code);
	if (!chg->chip->write_limit(chg, chg->chip->fallback_code) &&
	    !chg->chip->read_limit(chg, &readback) &&
	    readback == chg->chip->fallback_code)
		WRITE_ONCE(chg->code, chg->chip->fallback_code);
	else
		dev_crit(chg->dev, "PMU event: withdrawal write failed\n");
	return true;
}

static bool tristar_invalidate_source(struct tristar_charger *chg)
{
	atomic_inc(&chg->epoch);
	/* Publish invalidation before checking for a concurrent current grant. */
	smp_mb__after_atomic();
	return tristar_event_withdraw(chg);
}

/*
 * The PMU line asserted and the event controller has not read the events
 * yet. iOS acts only on the events themselves, so there is nothing to do.
 */
static irqreturn_t tristar_line_irq(int irq, void *data)
{
	struct tristar_charger *chg = data;

	if (!chg->chip->invalidate_on_line)
		return IRQ_HANDLED;

	if (tristar_invalidate_source(chg))
		WRITE_ONCE(chg->line_ns, ktime_get_ns() ?: 1);
	return IRQ_HANDLED;
}

/*
 * iOS 16 subscribes the same D2365 events (AppleD2365PMUPowerSource) and
 * hands each to AppleARMPMUCharger as a power-source change. That neither
 * lowers the input limit nor identifies the source again: it holds the ramp
 * and reads the status again 50 ms after the last event. Do the same once
 * the source is identified. Returns false before then.
 */
static bool tristar_event_debounce(struct tristar_charger *chg)
{
	enum tristar_phase phase = READ_ONCE(chg->phase);

	if (phase != TRISTAR_RAMPING && phase != TRISTAR_CHARGING)
		return false;
	WRITE_ONCE(chg->line_ns, ktime_get_ns() ?: 1);
	/* Never later than a poll already queued: events must not starve it. */
	queue_delayed_work(chg->wq, &chg->poll_work,
			   msecs_to_jiffies(TRISTAR_EVENT_DEBOUNCE_MS));
	return true;
}

/*
 * A PMU event that can mean a source change. Once the source is identified it
 * is debounced. Before that, withdraw any grant, and a new epoch invalidates
 * the identification in progress.
 */
static void tristar_source_event(struct tristar_charger *chg)
{
	unsigned int i;
	u64 now;

	if (!chg->chip->invalidate_on_line && tristar_event_debounce(chg)) {
		now = ktime_get_ns();
		goto count;
	}

	tristar_invalidate_source(chg);
	/* The USB session may continue: ask its controller for a fresh report. */
	power_supply_changed(chg->psy);
	mod_delayed_work(chg->wq, &chg->poll_work, 0);

	now = ktime_get_ns();
count:
	if (now - chg->storm_start_ns > NSEC_PER_SEC) {
		chg->storm_start_ns = now;
		chg->storm_count = 0;
	}
	if (++chg->storm_count > TRISTAR_IRQ_STORM) {
		WRITE_ONCE(chg->phase, TRISTAR_FAULT);
		if (tristar_set_code(chg, chg->chip->fallback_code))
			dev_crit(chg->dev, "PMU source events storming; input limit unverified\n");
		else
			dev_crit(chg->dev, "PMU source events storming; holding the fallback\n");
		for (i = chg->irq_source; i < chg->nirqs; i++)
			disable_irq_nosync(chg->irqs[i]);
	}
}

static int tristar_adc_source_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tristar_charger *chg = container_of(nb, struct tristar_charger, adc_nb);

	tristar_source_event(chg);
	return NOTIFY_OK;
}

static irqreturn_t tristar_source_irq(int irq, void *data)
{
	struct tristar_charger *chg = data;

	dev_dbg(chg->dev, "PMU source event %lu\n",
		irqd_to_hwirq(irq_get_irq_data(irq)));
	tristar_source_event(chg);
	return IRQ_HANDLED;
}

/*
 * The event controller dispatches in ascending event order and ADC
 * completion has the highest number, so a source event latched together
 * with it has already started a new epoch: the waiter then discards its
 * result instead of accepting a conversion that straddled a swap.
 */
static irqreturn_t tristar_adc_irq(int irq, void *data)
{
	struct tristar_charger *chg = data;

	if (READ_ONCE(chg->adc_waiting)) {
		WRITE_ONCE(chg->adc_waiting, false);
		complete(&chg->adc_done);
	} else {
		/* Nobody started that conversion. */
		dev_dbg(chg->dev, "unsolicited ADC completion: source event\n");
		tristar_source_event(chg);
	}
	return IRQ_HANDLED;
}

/* ---- power_supply ---- */

static int tristar_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct tristar_charger *chg = power_supply_get_drvdata(psy);

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->online;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chg->usb_type;
		if (val->intval == POWER_SUPPLY_USB_TYPE_UNKNOWN && chg->usb_on)
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = tristar_code_ma(chg, chg->code) * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* What the identified source or USB host allows; 0 when unknown. */
		val->intval = min(max(chg->source_ma, tristar_usb_ma(chg)),
				  chg->max_ma) * 1000;
		break;
	default:
		mutex_unlock(&chg->lock);
		return -EINVAL;
	}
	mutex_unlock(&chg->lock);
	return 0;
}

/*
 * The USB device controller reports what the host allows the device to draw
 * (vbus_draw) as the input current limit: 0 without a session, 100 mA
 * unconfigured, the configuration's bMaxPower, 2 mA suspended, or more after
 * an Apple host's current grant. Not writable from user space. Only a
 * session this driver turned on counts: without VBUS sensing the controller
 * keeps reporting bus suspend and resume after its host is gone.
 *
 * A system sleep disconnects the device controller from its host: that is
 * not the host lowering its grant, and iOS keeps the granted current across
 * sleep. A report from prepare to complete is held and applied at complete;
 * after the wake the host's enumeration sets the budget as usual. No supply
 * change is reported while the system sleeps: it is a wakeup event, and it
 * would abort the suspend that caused it. A plug or unplug wakes the system
 * and ends the attachment, which drops a held report.
 */
static int tristar_set_property(struct power_supply *psy,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct tristar_charger *chg = power_supply_get_drvdata(psy);
	unsigned int old_code, old_ma, report_ma, accept_ma;

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
		return -EINVAL;

	mutex_lock(&chg->lock);
	old_code = chg->code;
	old_ma = tristar_usb_ma(chg);
	report_ma = max(val->intval, 0) / 1000;
	accept_ma = chg->present && chg->usb_on ? min(report_ma, chg->max_ma) : 0;
	if (chg->sleeping) {
		chg->usb_report_ma = accept_ma;
		chg->usb_report_held = accept_ma != old_ma;
		dev_dbg(chg->dev, "USB budget: reported %u mA, %u mA kept over sleep\n",
			report_ma, old_ma);
		mutex_unlock(&chg->lock);
		return 0;
	}
	chg->usb_report_held = false;
	chg->usb_ma = accept_ma;
	dev_dbg(chg->dev,
		"USB budget: reported %u mA, accepted %u mA, present %u, data %u\n",
		report_ma, chg->usb_ma, chg->present, chg->usb_on);
	if (!chg->stopping) {
		tristar_update_target(chg);
		mod_delayed_work(chg->wq, &chg->poll_work, 0);
	}
	mutex_unlock(&chg->lock);

	if (READ_ONCE(chg->code) != old_code || old_ma != READ_ONCE(chg->usb_ma))
		power_supply_changed(psy);
	return 0;
}

static const enum power_supply_property tristar_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc tristar_desc = {
	.name = "lightning",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     (IS_ENABLED(CONFIG_APPLE_TRISTAR_ACCESSORY) ?
		      BIT(POWER_SUPPLY_USB_TYPE_ACA) : 0),
	.properties = tristar_properties,
	.num_properties = ARRAY_SIZE(tristar_properties),
	.get_property = tristar_get_property,
	.set_property = tristar_set_property,
};

/* ---- Probe ---- */

static int tristar_get_bank(struct device *dev, const char *name, u32 size,
			    u32 *base)
{
	int index = of_property_match_string(dev->of_node, "reg-names", name);
	u64 address, length;
	int ret;

	if (index < 0)
		return dev_err_probe(dev, index, "missing %s register range\n", name);
	ret = of_property_read_reg(dev->of_node, index, &address, &length);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s register range\n", name);
	if (length < size || address + size - 1 > U32_MAX)
		return dev_err_probe(dev, -EINVAL, "invalid %s register range\n", name);
	*base = address;
	return 0;
}

static void tristar_put_client(void *data)
{
	put_device(&((struct i2c_client *)data)->dev);
}

static void tristar_put_role_switch(void *data)
{
	usb_role_switch_put(data);
}

#include "apple_tristar_d2355.h"

/* Leave the limit as iBoot did, so a reboot or a kexec'd kernel starts safe. */
static void tristar_stop(struct tristar_charger *chg, const char *reason)
{
	unsigned int i;

	mutex_lock(&chg->lock);
	chg->stopping = true;
	mutex_unlock(&chg->lock);
	if (chg->adc_nb.notifier_call) {
		apple_pmic_adc_unregister_notifier(chg->adc_iio, &chg->adc_nb);
		chg->adc_nb.notifier_call = NULL;
	}
	for (i = 0; i < chg->nirqs; i++)
		disable_irq(chg->irqs[i]);
	cancel_delayed_work_sync(&chg->poll_work);
	tristar_accessory_stop(chg->acc);
	mutex_lock(&chg->lock);
	if (tristar_set_handoff(chg))
		dev_crit(chg->dev, "%s: handoff restore failed\n", reason);
	if ((chg->bands || chg->charge_forced) &&
	    tristar_set_charge_code(chg, chg->boot_charge_code, NULL))
		dev_crit(chg->dev, "%s: battery charge-current restore failed\n", reason);
	/* Without this driver nothing holds USB data off. */
	tristar_set_usb(chg, true);
	mutex_unlock(&chg->lock);
}

static void tristar_stop_action(void *data)
{
	tristar_stop(data, "remove");
}

/* IRQ resources unwind first; stop work before the power supply is freed. */
static void tristar_abort_probe(void *data)
{
	struct tristar_charger *chg = data;

	if (chg->probe_ready)
		return;
	mutex_lock(&chg->lock);
	chg->stopping = true;
	mutex_unlock(&chg->lock);
	cancel_delayed_work_sync(&chg->poll_work);
	mutex_lock(&chg->lock);
	if (tristar_set_handoff(chg))
		dev_crit(chg->dev, "probe failure: input handoff failed\n");
	tristar_set_usb(chg, true);
	mutex_unlock(&chg->lock);
}

static void tristar_disable_wakeup(void *data)
{
	device_init_wakeup(data, false);
}

static bool tristar_is_plug_event(const struct tristar_pmic *pmic,
				  irq_hw_number_t hwirq)
{
	unsigned int i;

	for (i = 0; i < pmic->nplug_events; i++)
		if (pmic->plug_events[i] == hwirq)
			return true;
	return false;
}

static bool tristar_has_plug_irq(const struct tristar_charger *chg, int irq)
{
	unsigned int i;

	for (i = 0; i < chg->nplug_irqs; i++)
		if (chg->plug_irqs[i] == irq)
			return true;
	return false;
}

static int tristar_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config config = {};
	struct tristar_charger *chg;
	struct device_node *np;
	unsigned int code, i;
	u32 max_ua;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->dev = dev;
	atomic_set(&chg->epoch, 0);
	chg->pmic = device_get_match_data(dev);
	if (!chg->pmic)
		return -ENODEV;
	chg->chip = chg->pmic->chip;
	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "parent regmap unavailable\n");

	if (device_property_match_string(dev, "io-channel-names", "adc") >= 0) {
		if (!IS_REACHABLE(CONFIG_IIO))
			return -EOPNOTSUPP;
		chg->adc_iio = devm_iio_channel_get(dev, "adc");
		if (IS_ERR(chg->adc_iio))
			return dev_err_probe(dev, PTR_ERR(chg->adc_iio), "brick-ID ADC unavailable\n");
	}
	chg->irq_source = chg->adc_iio ? 1 : 2;
	chg->adc_regmap = chg->regmap;
	ret = tristar_get_bank(dev, "status",
			       max_t(unsigned int, chg->chip->status_size,
				     max(chg->pmic->connected, chg->pmic->status) + 1),
			       &chg->status_base);
	if (!ret)
		ret = tristar_get_bank(dev, "control",
				       max_t(unsigned int, chg->chip->control_size,
					     chg->pmic->input_limit + 1),
				       &chg->control_base);
	if (!ret && !chg->adc_iio)
		ret = tristar_get_bank(dev, "adc", chg->pmic->adc_result + 2, &chg->adc_base);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "input-current-limit-microamp", &max_ua);
	if (ret)
		return dev_err_probe(dev, ret, "missing board input-current maximum\n");
	chg->max_ma = max_ua / 1000;
	if (device_property_match_string(dev, "io-channel-names", "vbus") >= 0) {
		if (!IS_REACHABLE(CONFIG_IIO))
			return -EOPNOTSUPP;
		chg->vbus = devm_iio_channel_get(dev, "vbus");
		if (IS_ERR(chg->vbus))
			return dev_err_probe(dev, PTR_ERR(chg->vbus), "VBUS telemetry unavailable\n");
	}

	if (chg->chip->prepare) {
		ret = chg->chip->prepare(chg);
		if (ret)
			return dev_err_probe(dev, ret, "PMIC preparation failed\n");
	}

	np = of_parse_phandle(dev->of_node, "apple,tristar", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing apple,tristar\n");
	chg->tristar = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!chg->tristar)
		return dev_err_probe(dev, -EPROBE_DEFER, "Tristar not available yet\n");
	ret = devm_add_action_or_reset(dev, tristar_put_client, chg->tristar);
	if (ret)
		return ret;
	if (!i2c_check_functionality(chg->tristar->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP, "Tristar bus lacks plain I2C\n");

	chg->role_sw = usb_role_switch_get(dev);
	if (IS_ERR(chg->role_sw))
		return dev_err_probe(dev, PTR_ERR(chg->role_sw),
				     "USB role switch not available\n");
	if (!chg->role_sw)
		return dev_err_probe(dev, -EINVAL, "missing USB role switch connection\n");
	ret = devm_add_action_or_reset(dev, tristar_put_role_switch, chg->role_sw);
	if (ret)
		return ret;

	ret = platform_irq_count(pdev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to count the PMU event interrupts\n");
	if (ret < chg->irq_source || ret > TRISTAR_IRQS_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "invalid number of PMU interrupts\n");
	chg->nirqs = ret;
	for (i = 0; i < chg->nirqs; i++) {
		chg->irqs[i] = platform_get_irq(pdev, i);
		if (chg->irqs[i] < 0)
			return chg->irqs[i];
		if (i >= chg->irq_source &&
		    tristar_is_plug_event(chg->pmic,
					  irqd_to_hwirq(irq_get_irq_data(chg->irqs[i]))) &&
		    !tristar_has_plug_irq(chg, chg->irqs[i]) &&
		    chg->nplug_irqs < ARRAY_SIZE(chg->plug_irqs))
			chg->plug_irqs[chg->nplug_irqs++] = chg->irqs[i];
	}

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &chg->cc_lock);
	if (ret)
		return ret;
	chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg->charge_end = 100;
	chg->charge_start = -1;
	init_completion(&chg->adc_done);
	chg->wq = devm_alloc_workqueue(dev, "tristar-charger",
				       WQ_UNBOUND | WQ_HIGHPRI | WQ_FREEZABLE, 1);
	if (!chg->wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&chg->poll_work, tristar_poll);
	ret = tristar_accessory_probe(dev, chg->tristar, &chg->lock, &chg->acc);
	if (ret)
		return ret;

	/* Never adopt a limit we cannot explain; anything higher drops to the fallback. */
	ret = chg->chip->read_limit(chg, &code);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the input-current limit\n");
	chg->code = code;

	tristar_init_charge_current(chg);

	config.drv_data = chg;
	config.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &tristar_desc, &config);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "failed to register power supply\n");
	tristar_read_battery_info(chg);

	/* Register before changing limits or requesting IRQs. */
	ret = devm_add_action_or_reset(dev, tristar_abort_probe, chg);
	if (ret)
		return ret;
	if (code > chg->chip->fallback_code) {
		dev_warn(dev, "Input limit %u mA at probe; dropping to %u mA\n",
			 tristar_code_ma(chg, code), tristar_code_ma(chg, chg->chip->fallback_code));
		ret = tristar_set_code(chg, chg->chip->fallback_code);
		if (ret)
			return dev_err_probe(dev, ret, "failed to lower the input-current limit\n");
	}

	for (i = 0; i < chg->nirqs; i++) {
		ret = devm_request_threaded_irq(dev, chg->irqs[i], NULL,
						i == TRISTAR_IRQ_LINE ? tristar_line_irq :
						!chg->adc_iio && i == TRISTAR_IRQ_ADC ? tristar_adc_irq :
						tristar_source_irq,
						IRQF_ONESHOT, dev_name(dev), chg);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request PMU event %u\n", i);
	}

	if (chg->adc_iio) {
		chg->adc_nb.notifier_call = tristar_adc_source_event;
		ret = apple_pmic_adc_register_notifier(chg->adc_iio, &chg->adc_nb);
		if (ret)
			return dev_err_probe(dev, ret, "cannot subscribe to ADC source events\n");
	}

	platform_set_drvdata(pdev, chg);
	ret = devm_add_action_or_reset(dev, tristar_stop_action, chg);
	if (ret)
		return ret;
	chg->probe_ready = true;

	if (chg->nplug_irqs) {
		ret = device_init_wakeup(dev, true);
		if (ret) {
			device_init_wakeup(dev, false);
			return ret;
		}
		ret = devm_add_action_or_reset(dev, tristar_disable_wakeup, dev);
		if (ret)
			return ret;
	}

	/* Whatever is attached gets identified before USB data comes on. */
	mutex_lock(&chg->lock);
	chg->hold_ns = ktime_get_ns();
	tristar_set_usb(chg, false);
	mutex_unlock(&chg->lock);

	mod_delayed_work(chg->wq, &chg->poll_work, 0);
	tristar_accessory_start(chg->acc);
	return 0;
}

static void tristar_shutdown(struct platform_device *pdev)
{
	struct tristar_charger *chg = platform_get_drvdata(pdev);

	if (chg)
		tristar_stop(chg, "shutdown");
}

/*
 * From here until complete, a USB budget report is the device controller's
 * own suspend (it disconnects from its host), not the host's: see
 * tristar_set_property().
 */
static int tristar_prepare(struct device *dev)
{
	struct tristar_charger *chg = dev_get_drvdata(dev);

	mutex_lock(&chg->lock);
	chg->sleeping = true;
	mutex_unlock(&chg->lock);
	return 0;
}

static void tristar_complete(struct device *dev)
{
	struct tristar_charger *chg = dev_get_drvdata(dev);
	bool changed = false;

	mutex_lock(&chg->lock);
	chg->sleeping = false;
	if (chg->usb_report_held) {
		chg->usb_report_held = false;
		chg->usb_ma = chg->usb_report_ma;
		tristar_update_target(chg);
		mod_delayed_work(chg->wq, &chg->poll_work, 0);
		changed = true;
	}
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);
}

/*
 * When the plug event is armed as a wake source, sleep hides no source swap
 * and an identified source keeps its grant, as in iOS 16, which keeps a USB
 * host's granted current across sleep too (IOAccessoryUSBCurrentLimit): a
 * tablet left on a charger or a computer charges at the same rate while it
 * sleeps. Anything without an armed plug event parks at the handoff and is
 * identified again on resume.
 *
 * Sleep never waits for the charger. iOS 16 (AppleARMPMUCharger) cancels the
 * ramp on sleep and leaves the limit as written; after wake the ramp goes on
 * from there. So does this driver: a ramp in progress keeps the limit it has
 * reached, which is never above the grant, and continues on resume. An
 * identification in progress is abandoned: it runs within one poll, so the
 * mux is back in place here, and the source draws the handoff it already
 * has until it is identified again on resume. The poll work is frozen by
 * now, so waiting for either would wait forever.
 */
static void tristar_disarm_plug_wake(struct tristar_charger *chg)
{
	while (chg->plug_irqs_wake_armed)
		disable_irq_wake(chg->plug_irqs[--chg->plug_irqs_wake_armed]);
}

static int tristar_suspend(struct device *dev)
{
	struct tristar_charger *chg = dev_get_drvdata(dev);
	unsigned int i;
	bool keep;
	int wake_ret;
	int ret = 0;

	if (chg->nplug_irqs && device_may_wakeup(dev)) {
		for (i = 0; i < chg->nplug_irqs; i++) {
			wake_ret = enable_irq_wake(chg->plug_irqs[i]);
			if (wake_ret) {
				dev_warn(dev, "cannot wake on plug events: %d\n", wake_ret);
				tristar_disarm_plug_wake(chg);
				break;
			}
			chg->plug_irqs_wake_armed++;
		}
	}

	mutex_lock(&chg->lock);
	keep = chg->pmic->nplug_events &&
	       chg->plug_irqs_wake_armed == chg->pmic->nplug_events &&
	       chg->present &&
	       (chg->phase == TRISTAR_RAMPING || chg->phase == TRISTAR_CHARGING);
	chg->stopping = true;
	tristar_cc_suspend(chg);
	if (keep) {
		chg->reidentify_on_event = true;
	} else {
		chg->present = false;
		chg->phase = TRISTAR_EMPTY;
		chg->reidentify_on_event = false;
		ret = tristar_set_handoff(chg);
		tristar_reset_sag(chg);
		if (ret) {
			chg->stopping = false;
			tristar_cc_resume(chg);
		}
	}
	mutex_unlock(&chg->lock);
	if (ret) {
		tristar_disarm_plug_wake(chg);
		return ret;
	}
	cancel_delayed_work_sync(&chg->poll_work);
	tristar_accessory_stop(chg->acc);

	return 0;
}

static int tristar_resume(struct device *dev)
{
	struct tristar_charger *chg = dev_get_drvdata(dev);

	tristar_disarm_plug_wake(chg);
	mutex_lock(&chg->lock);
	chg->stopping = false;
	tristar_cc_resume(chg);
	mutex_unlock(&chg->lock);
	mod_delayed_work(chg->wq, &chg->poll_work, 0);
	tristar_accessory_start(chg->acc);
	return 0;
}

static const struct dev_pm_ops tristar_pm_ops = {
	.prepare = pm_sleep_ptr(tristar_prepare),
	.complete = pm_sleep_ptr(tristar_complete),
	SYSTEM_SLEEP_PM_OPS(tristar_suspend, tristar_resume)
};

static const struct of_device_id tristar_of_match[] = {
	{ .compatible = "apple,d2045-tristar-charger", .data = &tristar_d2045 },
	{ .compatible = "apple,d2089-tristar-charger", .data = &tristar_d2089 },
	{ .compatible = "apple,d2207-tristar-charger", .data = &tristar_d2207 },
	{ .compatible = "apple,d2231-tristar-charger", .data = &tristar_d2231 },
	{ .compatible = "apple,tristar-charger", .data = &tristar_d2365 },
	{ .compatible = "apple,d2355-tristar-charger", .data = &tristar_d2355 },
	{ }
};
MODULE_DEVICE_TABLE(of, tristar_of_match);

static struct platform_driver tristar_driver = {
	.driver = {
		.name = "apple-tristar-charger",
		.of_match_table = tristar_of_match,
		.pm = pm_sleep_ptr(&tristar_pm_ops),
	},
	.probe = tristar_probe,
	.shutdown = tristar_shutdown,
};
module_platform_driver(tristar_driver);

MODULE_DESCRIPTION("Apple Tristar Lightning charging");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
