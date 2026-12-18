// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A9 Mesa (Touch ID) sensor: AP-side power, patch and capture transport.
 *
 * The normal iOS path was recovered from libBKDM1, AppleMesa and
 * AppleMesaSEPDriver.  biometrickitd's initSensor first resets the sensor:
 * reset type 2, the sensor's 16-byte status record as SBIO 0x17, then for
 * command mode 1 / sensor type 0x6e the paired session 0x15 -> sensor 0x72 ->
 * 0x16 and 0x42 -> sensor 0x73 -> 0x18, the SensorID-0x3350 patch from 0x5f,
 * the two encrypted parameter records 0x5d/0x5c, 0x01 and 0x1f.  Only then
 * does it load this unit's signed FDR calibration: 0x5b, the 28-byte 0x63
 * reply, the parameters again, and the 12-byte platform serial with 0x48
 * last.  One prepare write runs that order as a single state machine (the
 * flow core below) and stops at the first failure it does not recognize.
 * This driver keeps calibration and session material volatile, uploads the
 * patch as one SPI transfer, and can then acquire one volatile 19,668-byte
 * frame with the proven StartCapture/readSensorData/Pause sequence.  A
 * normal match continues through Apple's 0x09 result fetch, 0x1f
 * operation-state query and observed asynchronous SBIO notifications before
 * the bounded cancel. The frame and all opaque result buffers are never
 * exposed by debugfs, logged, hashed or retained after the transfer.
 *
 * No provisioning, persistent-key, sensor-NVM write, reset or HV-boost command
 * exists here. Calibration, session material and patch bytes remain in kernel
 * memory and are explicitly erased. The calibration input must be the signed
 * blob pulled read-only from this same unit's iOS FDR service.
 *
 * The driver is inert unless loaded with mesa_a9.enable=1. Even then probe
 * only acquires resources: it does not enable a rail, request a transfer or
 * touch the bus. The SPI prepare_sensor attribute performs a single
 * calibrated startup. Individual research controls in debugfs:
 *
 *   arm        write 1 once per boot, or 0 for a safe disarm
 *   power      write "on" or "off"
 *   status     read one legacy status poll (requires arm and power)
 *   calibration write the same-unit signed FDR blob (binary, write-only)
 *              while the sensor is off; it is sent only from inside prepare
 *   prepare    write "session" once for the same order up to the commit and
 *              the operating state, without a calibration (the patch stays
 *              loaded and the sensor powered), or
 *              write "run" once: reset/status/0x17 -> session -> patch ->
 *              parameters -> commit -> calibration
 *   patch-hex  write the hex reply bytes from SBIO 0x5f
 *   patch      write "apply" once, keeping power on after success
 *   capture    write "once"; acquire and immediately erase one frame
 *   state      read-only snapshot
 *   irq-count  read-only interrupt counter
 *
 * Every mutating operation requires CAP_SYS_RAWIO; status does too, because
 * it is the only operation that transacts with the sensor. The IRQ handler
 * never transacts and never takes the driver mutex.
 *
 * Device tree (apple,s8000-mesa): a "vdd-1v8" and a "vdd-3v0" supply, an
 * optional interrupt whose trigger comes from firmware, spi-max-frequency and
 * an optional apple,power-off-delay-ms.
 */

#include <linux/atomic.h>
#include <linux/capability.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/sched/task_stack.h>
#include <linux/workqueue.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include <linux/apple-sep-a9.h>

/* >>> MESA_A9_STATUS_CORE_BEGIN (host-testable block) */
/*
 * Host-testable half of the driver: the sensor's status frame and its
 * parser. This block can be lifted out of the file and compiled on a host
 * with a small prelude, so tests drive this code and not a copy of it.
 * Nothing here may use a kernel API, or the block stops compiling on the host.
 */
#define MESA_A9_STATUS_XFER_LEN	23
#define MESA_A9_STATUS_ECHO_LEN	7
#define MESA_A9_STATUS_DATA_LEN	16

/* Response header at rx[7..10]; rx[9] is the one "??" byte. */
#define MESA_A9_STATUS_HDR0	0x80
#define MESA_A9_STATUS_HDR1	0x20
#define MESA_A9_STATUS_HDR3	0x10

/* Volatile session-transform sizes and the proven j71t sensor class. */
#define MESA_A9_KX_LEN			40
#define MESA_A9_COUNTER_RESPONSE_LEN	64
#define MESA_A9_SENSOR_REPLY_OVERHEAD	11
#define MESA_A9_SENSOR_PAYLOAD_OFFSET	9
#define MESA_A9_MODE1_SENSOR_TYPE	0x6e

/* Status payload offsets, relative to rx[7]. */
#define MESA_A9_STATUS_ST_STATE		7
#define MESA_A9_STATUS_ST_STATUS	8
#define MESA_A9_STATUS_ST_FLAGS9	9
#define MESA_A9_STATUS_ST_FLAGS11	11
#define MESA_A9_STATUS_ST_CONTEXT	12

/*
 * The whole request: tx[0..6] = 80 10 00 07 00 00 00 (opcode 0x10, total
 * length 7 as a little-endian u32, then three zero bytes). Bytes 7..22 are
 * 0xff, as in AppleSamsungSPI PIO: the sensor answers with 16 status bytes
 * after seven echo/dummy bytes.
 */
static const u8 mesa_a9_status_tx[MESA_A9_STATUS_XFER_LEN] = {
	0x80, 0x10, 0x00, 0x07, 0x00, 0x00, 0x00,
	/* AppleSamsungSPI PIO pads the 7-byte TX to 23 clocks with 0xff. */
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

struct mesa_a9_status {
	u8 raw[MESA_A9_STATUS_DATA_LEN];	/* rx[7..22], untouched */
	u8 state;				/* raw[7] */
	u8 status;				/* raw[8], state-machine status */
	u8 flags9;				/* raw[9] */
	u8 flags11;				/* raw[11] */
	u32 context;				/* raw[12..15], LE */
};

#define MESA_A9_IMAGE_RESULT_LEN	192

/* Scalar fields AppleMesaSEPDriver consumes from SBIO 0x07's 192-byte reply. */
struct mesa_a9_image_result {
	u16 error_raw;
	u32 assessment;
	u8 image_for_enroll;
	u8 image_for_match;
	u8 result_flags;
	u32 purpose;
	u32 feedback;
	u32 contrast_bits;
	u32 brightness_bits;
	u32 feature_strength_bits;
	u32 pixel_outliers;
	u8 dirt_on_sensor;
	u8 notification_selector;
	u64 processing_start;
	u64 processing_end;
};

static inline u32 mesa_a9_le32(const u8 *p)
{
	return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 |
	       (u32)p[3] << 24;
}

static inline u64 mesa_a9_le64(const u8 *p)
{
	return (u64)mesa_a9_le32(p) | (u64)mesa_a9_le32(p + 4) << 32;
}

static inline int mesa_a9_image_result_parse(const u8 *raw, size_t len,
					      struct mesa_a9_image_result *result)
{
	if (!raw || !result || len != MESA_A9_IMAGE_RESULT_LEN)
		return -EPROTO;

	memset(result, 0, sizeof(*result));
	result->error_raw = (u16)raw[0] | (u16)raw[1] << 8;
	result->assessment = mesa_a9_le32(raw + 2);
	result->image_for_enroll = raw[6];
	result->image_for_match = raw[7];
	result->result_flags = raw[8];
	result->purpose = mesa_a9_le32(raw + 0x0e);
	result->feedback = mesa_a9_le32(raw + 0x12);
	result->contrast_bits = mesa_a9_le32(raw + 0x18);
	result->brightness_bits = mesa_a9_le32(raw + 0x1c);
	result->feature_strength_bits = mesa_a9_le32(raw + 0x20);
	result->pixel_outliers = mesa_a9_le32(raw + 0x24);
	result->dirt_on_sensor = raw[0x40];
	result->notification_selector = raw[0x51];
	result->processing_start = mesa_a9_le64(raw + 0x75);
	result->processing_end = mesa_a9_le64(raw + 0x7d);
	return 0;
}

static inline bool mesa_status_valid_mask(const u8 *rx, size_t len, u8 mask)
{
	if (len != MESA_A9_STATUS_XFER_LEN)
		return false;

	return rx[MESA_A9_STATUS_ECHO_LEN + 0] == MESA_A9_STATUS_HDR0 &&
	       (rx[MESA_A9_STATUS_ECHO_LEN + 1] & mask) == MESA_A9_STATUS_HDR1 &&
	       rx[MESA_A9_STATUS_ECHO_LEN + 3] == MESA_A9_STATUS_HDR3;
}

/*
 * Validate first, then copy. On failure the caller's structure is not touched,
 * so a stale status can never be mistaken for a fresh one.
 */
static inline int mesa_status_parse(const u8 *rx, size_t len,
				       struct mesa_a9_status *st, u8 mask)
{
	const u8 *raw;

	if (!mesa_status_valid_mask(rx, len, mask))
		return -EPROTO;

	raw = rx + MESA_A9_STATUS_ECHO_LEN;
	memcpy(st->raw, raw, MESA_A9_STATUS_DATA_LEN);
	st->state = raw[MESA_A9_STATUS_ST_STATE];
	st->status = raw[MESA_A9_STATUS_ST_STATUS];
	st->flags9 = raw[MESA_A9_STATUS_ST_FLAGS9];
	st->flags11 = raw[MESA_A9_STATUS_ST_FLAGS11];
	st->context = (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 0] |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 1] << 8 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 2] << 16 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 3] << 24;

	return 0;
}

static inline bool mesa_a9_status_valid(const u8 *rx, size_t len)
{
	return mesa_status_valid_mask(rx, len, 0xff);
}

static inline int mesa_a9_status_parse(const u8 *rx, size_t len,
				       struct mesa_a9_status *st)
{
	return mesa_status_parse(rx, len, st, 0xff);
}

/* Reflected CRC-16/IBM, polynomial 0xa001 and initial value zero. */
static inline u16 mesa_a9_crc16(const u8 *data, size_t len)
{
	u16 crc = 0;
	size_t i;
	unsigned int bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
	}

	return crc;
}

/*
 * AppleMesa accepts a transform reply only after validating the trailing
 * little-endian CRC over every preceding byte.  The 40 or 64 opaque result
 * bytes are copied verbatim from offset nine; no word swap or other transform
 * occurs between the sensor and SBIO.
 */
static inline int mesa_a9_sensor_response_extract(const u8 *rx, size_t len,
						   u8 *output,
						   size_t output_len)
{
	u16 expected;

	if (!rx || !output || !output_len ||
	    len != output_len + MESA_A9_SENSOR_REPLY_OVERHEAD)
		return -EPROTO;

	expected = (u16)rx[len - 2] | (u16)rx[len - 1] << 8;
	if (mesa_a9_crc16(rx, len - 2) != expected)
		return -EBADMSG;

	memcpy(output, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, output_len);
	return 0;
}

/* <<< MESA_A9_STATUS_CORE_END */

/* >>> MESA_A9_FLOW_CORE_BEGIN (host-testable block) */
/*
 * Apple's cold command-mode-1 order as one deterministic state machine.  The
 * kernel runs one step at a time and reports only its errno, the command that
 * failed and the SEP application status; this block picks the next step.  It
 * never sees a payload, so sanitized transcripts can be replayed on a host
 * against the code that ships.  No kernel API may appear here.
 *
 * biometrickitd initSensor (libBKDM1 0x20a1dbbc0):
 *   cachePatch         no user command unless MesaCustomPatch.binary exists
 *   resetSensor        user cmd 2 -> resetSensorAndCheckProvisioning:
 *                      reset type 2, status, 0x17, type-1 0x15/0x72/0x16,
 *                      0x42/0x73/0x18, 0x5f + patch, 0x5d/0x5c, 0x01, 0x1f
 *   cacheSensorInfo    user cmd 0x35, a local copy
 *   loadCalibrationData -> setCalibrationData(setSensorParams=1, FDR):
 *                      0x5b, 0x63 (28 bytes), 0x5d/0x5c, 0x48 last
 *
 * initSensor reaches loadCalibrationData even when all three resetSensor
 * calls failed.  This port makes one reset attempt.  It continues to the
 * calibration only after the one session failure already observed on this
 * unit, the type-1 0x16 rejected with SEP status 0x16 (Apple's failcode 8).
 * Apple's failcode-8 type-3 retry and the two further resetSensor calls are
 * not run: on this unit that branch failed with 0x2d and 0x16.  Any other
 * failure stops before 0x5b.  j71t has no modulation-ratio, so no 0x61.
 */
#define MESA_A9_FAILCODE_COLD		4
#define MESA_A9_FAILCODE_TYPE1		8
#define MESA_A9_SEP_RELOAD_REQUIRED	0x12d
#define MESA_A9_SEP_CAL_SIGNATURE	0x12e
#define MESA_A9_SEP_CAL_SERIAL		0x12f

enum mesa_a9_step {
	MESA_A9_STEP_NONE,
	MESA_A9_STEP_RESET,		/* reset type 2: full rail cycle */
	MESA_A9_STEP_STATUS,		/* physical status: generation, type */
	MESA_A9_STEP_REPORT,		/* SBIO 0x17 */
	MESA_A9_STEP_PAIR,		/* 0x15(type 1), sensor 0x72, 0x16 */
	MESA_A9_STEP_COUNTER,		/* 0x42, sensor 0x73, 0x18 */
	MESA_A9_STEP_PATCH_FETCH,	/* SBIO 0x5f(type 2) */
	MESA_A9_STEP_PATCH_LOAD,	/* sensor 0x60, raw upload, 0x29 */
	MESA_A9_STEP_PARAMS,		/* 0x5d/0x5c, sensor 0x50 carriers */
	MESA_A9_STEP_COMMIT,		/* SBIO 0x01 */
	MESA_A9_STEP_OPSTATE,		/* SBIO 0x1f */
	MESA_A9_STEP_CAL_LOAD,		/* SBIO 0x5b */
	MESA_A9_STEP_CAL_INFO,		/* SBIO 0x63 */
	MESA_A9_STEP_CAL_PARAMS,	/* 0x5d/0x5c, sensor 0x50 carriers */
	MESA_A9_STEP_CAL_SERIAL,	/* SBIO 0x48 */
	MESA_A9_STEP_DONE,
	MESA_A9_STEP_STOP,
	MESA_A9_STEP_COUNT,
};

enum mesa_a9_stop {
	MESA_A9_STOP_NONE,
	MESA_A9_STOP_TRANSPORT,		/* SPI, rail or GenericTransfer failure */
	MESA_A9_STOP_PROTOCOL,		/* length, CRC or sensor invariant */
	MESA_A9_STOP_SEP_STATUS,	/* unrecognized SEP application status */
	MESA_A9_STOP_UNSUPPORTED,	/* not generation 1 / type 0x6e */
	MESA_A9_STOP_RELOAD,		/* 0x12d: Apple reloads; not implemented */
	MESA_A9_STOP_CAL_SIGNATURE,	/* 0x5b -> 0x12e */
	MESA_A9_STOP_CAL_SERIAL,	/* 0x5b -> 0x12f */
	MESA_A9_STOP_SESSION_FAILED,	/* calibrated after the recognized failure */
	MESA_A9_STOP_GATE,		/* a step was requested before its gate */
	MESA_A9_STOP_COUNT,
};

static const char *const mesa_a9_step_names[MESA_A9_STEP_COUNT] = {
	"none", "reset", "status", "report", "pair", "counter",
	"patch_fetch", "patch_load", "params", "commit", "opstate",
	"cal_load", "cal_info", "cal_params", "cal_serial", "done", "stop",
};

static const char *const mesa_a9_stop_names[MESA_A9_STOP_COUNT] = {
	"none", "transport", "protocol", "sep_status", "unsupported",
	"reload_branch", "cal_signature", "cal_serial", "session_failed",
	"gate",
};

struct mesa_a9_flow_result {
	int ret;			/* 0 or a negative errno */
	u8 failed_cmd;			/* SBIO or sensor command, else 0 */
	u32 sep_status;			/* SEP application status, else 0 */
	u8 command_mode;		/* STATUS: 1..4 from status byte 12 */
	u8 sensor_type;			/* STATUS: composite sensor type */
};

struct mesa_a9_flow {
	bool sanddollar;
	u8 pair_failcode;
	enum mesa_a9_step step;		/* issued, result pending; or terminal */
	enum mesa_a9_step stop_step;
	enum mesa_a9_stop stop_reason;
	int stop_ret;
	u8 stop_cmd;
	u32 stop_sep_status;
	unsigned int steps;		/* steps issued, terminal excluded */
	u32 failcode;			/* AppleMesaSEPDriver this+0x1f4 */
	bool status_parsed;		/* handleSensorStatus set generation */
	bool status_reported;		/* 0x17 accepted */
	bool session_complete;		/* 0x1f accepted */
	bool session_failed;		/* the recognized type-1 failure */
	bool calibration_loaded;	/* 0x5b accepted */
	bool calibration_complete;	/* 0x48 sent, rejected or skipped */
	bool serial_rejected;		/* 0x48 answered with an SEP status */
};

static inline const char *mesa_a9_step_name(enum mesa_a9_step step)
{
	return step < MESA_A9_STEP_COUNT ? mesa_a9_step_names[step] : "invalid";
}

static inline const char *mesa_a9_stop_name(enum mesa_a9_stop stop)
{
	return stop < MESA_A9_STOP_COUNT ? mesa_a9_stop_names[stop] : "invalid";
}

/* The only (command, SEP status) pair after which calibration may follow. */
static inline bool mesa_a9_flow_recognized_failure(
		const struct mesa_a9_flow_result *r)
{
	return r->failed_cmd == 0x16 && r->ret == -EIO &&
	       r->sep_status == 0x16;
}

/*
 * setCalibrationData refuses without a parsed generation (this+0x204), and
 * initSensor reaches it only after resetSensor has returned: with the session
 * complete or, here, after the one recognized failure.  0x5b is sent once.
 */
static inline bool mesa_a9_flow_calibration_gate(const struct mesa_a9_flow *flow)
{
	return flow->status_parsed && flow->status_reported &&
	       (flow->session_complete || flow->session_failed) &&
	       !flow->calibration_loaded;
}

/* Defence in depth for the executor: may this step be run now? */
static inline bool mesa_a9_flow_step_allowed(const struct mesa_a9_flow *flow,
					     enum mesa_a9_step step)
{
	if (flow->step != step)
		return false;
	switch (step) {
	case MESA_A9_STEP_RESET:
		return flow->steps == 1;
	case MESA_A9_STEP_CAL_LOAD:
		return mesa_a9_flow_calibration_gate(flow);
	case MESA_A9_STEP_CAL_INFO:
	case MESA_A9_STEP_CAL_PARAMS:
	case MESA_A9_STEP_CAL_SERIAL:
		return flow->calibration_loaded;
	case MESA_A9_STEP_NONE:
	case MESA_A9_STEP_DONE:
	case MESA_A9_STEP_STOP:
	case MESA_A9_STEP_COUNT:
		return false;
	default:
		return flow->status_parsed || step == MESA_A9_STEP_STATUS;
	}
}

static inline enum mesa_a9_stop mesa_a9_flow_classify(
		const struct mesa_a9_flow_result *r)
{
	if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_RELOAD_REQUIRED)
		return MESA_A9_STOP_RELOAD;
	if (r->ret == -EIO && r->sep_status)
		return MESA_A9_STOP_SEP_STATUS;
	if (r->ret == -EPROTO || r->ret == -EBADMSG || r->ret == -ENODEV)
		return MESA_A9_STOP_PROTOCOL;
	if (r->ret == -EOPNOTSUPP)
		return MESA_A9_STOP_UNSUPPORTED;
	if (r->ret == -EPERM)
		return MESA_A9_STOP_GATE;
	return MESA_A9_STOP_TRANSPORT;
}

static inline enum mesa_a9_step mesa_a9_flow_stop(
		struct mesa_a9_flow *flow, enum mesa_a9_stop reason,
		const struct mesa_a9_flow_result *r)
{
	flow->stop_step = flow->step;
	flow->stop_reason = reason;
	flow->stop_ret = r ? r->ret : 0;
	flow->stop_cmd = r ? r->failed_cmd : 0;
	flow->stop_sep_status = r ? r->sep_status : 0;
	flow->step = MESA_A9_STEP_STOP;
	return flow->step;
}

static inline enum mesa_a9_step mesa_a9_flow_begin(struct mesa_a9_flow *flow)
{
	memset(flow, 0, sizeof(*flow));
	/* resetSensorAndCheckProvisioning stores failcode 4 before the reset. */
	flow->failcode = MESA_A9_FAILCODE_COLD;
	flow->step = MESA_A9_STEP_RESET;
	flow->steps = 1;
	return flow->step;
}

/* Consume the pending step's result and issue the next step exactly once. */
static inline enum mesa_a9_step mesa_a9_flow_next(
		struct mesa_a9_flow *flow, const struct mesa_a9_flow_result *r)
{
	enum mesa_a9_step next;

	if (flow->step == MESA_A9_STEP_DONE || flow->step == MESA_A9_STEP_STOP)
		return flow->step;	/* terminal: no retry */
	if (flow->step == MESA_A9_STEP_NONE || flow->step >= MESA_A9_STEP_COUNT ||
	    flow->steps >= MESA_A9_STEP_COUNT)
		return mesa_a9_flow_stop(flow, MESA_A9_STOP_GATE, r);

	switch (flow->step) {
	case MESA_A9_STEP_STATUS:
		if (r->ret)
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		if (r->command_mode < 1 || r->command_mode > 4)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_PROTOCOL, r);
		flow->status_parsed = true;
		if (!flow->sanddollar && (r->command_mode != 1 ||
		    r->sensor_type != MESA_A9_MODE1_SENSOR_TYPE))
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_UNSUPPORTED, r);
		next = MESA_A9_STEP_REPORT;
		break;
	case MESA_A9_STEP_PAIR:
		if (!r->ret) {
			next = MESA_A9_STEP_COUNTER;
			break;
		}
		if (flow->sanddollar) {
			if (r->failed_cmd == 0x16 && r->sep_status && flow->pair_failcode)
				flow->failcode = flow->pair_failcode;
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		}
		if (!mesa_a9_flow_recognized_failure(r))
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		/* performKeyExchange: mode 1, type 0x6e, session type 1. */
		flow->failcode = MESA_A9_FAILCODE_TYPE1;
		flow->session_failed = true;
		next = MESA_A9_STEP_CAL_LOAD;
		break;
	case MESA_A9_STEP_CAL_LOAD:
		if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_CAL_SIGNATURE)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_CAL_SIGNATURE, r);
		if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_CAL_SERIAL)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_CAL_SERIAL, r);
		if (r->ret)
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		flow->calibration_loaded = true;
		next = MESA_A9_STEP_CAL_INFO;
		break;
	case MESA_A9_STEP_CAL_SERIAL:
		/*
		 * Apple logs and ignores a rejected 0x48.  An SEP application
		 * status is that case; any other failure means the mailbox is
		 * no longer trustworthy and the flow stops.
		 */
		if (r->ret && !(r->ret == -EIO && r->sep_status))
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		flow->serial_rejected = r->ret != 0;
		flow->calibration_complete = true;
		if (flow->session_failed)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_SESSION_FAILED,
						 NULL);
		flow->step = MESA_A9_STEP_DONE;
		return flow->step;
	default:
		if (r->ret)
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		if (flow->step == MESA_A9_STEP_REPORT)
			flow->status_reported = true;
		if (flow->step == MESA_A9_STEP_OPSTATE)
			flow->session_complete = true;
		next = flow->step + 1;
		break;
	}

	if (next == MESA_A9_STEP_CAL_LOAD && !mesa_a9_flow_calibration_gate(flow))
		return mesa_a9_flow_stop(flow, MESA_A9_STOP_GATE, NULL);
	flow->step = next;
	flow->steps++;
	return next;
}
/* <<< MESA_A9_FLOW_CORE_END */

/* >>> MESA_A9_LOCK_CORE_BEGIN (host-testable block) */
/*
 * Kind-1 lock-state bits for the T7000 sensor session. The decoder renders
 * the latest push for debugfs state and dmesg; unknown bits are named bit<n>
 * (0-based bit index) so a future SEP release cannot hide behind a silent mask.
 */
static const char *const mesa_a9_lock_state_names[10] = {
	"DeviceLocked",		/* 0x001 */
	"PasscodeLockout",	/* 0x002 */
	"BioLockout",		/* 0x004 */
	"UnlockTokenPresent",	/* 0x008 */
	"BeforeFirstUnlock",	/* 0x010 */
	"PasscodeValidated",	/* 0x020 */
	"IdentificationLockout",	/* 0x040 */
	"CatacombCorrupted",	/* 0x080 */
	NULL,			/* 0x100: not observed on T7000 */
	"ApplePayTokenPresent",	/* 0x200 */
};

/*
 * Write "name1|name2|..." of the set bits into out, always NUL-terminating
 * and truncating to size. Returns the bytes written, excluding the
 * terminator.
 */
static int mesa_a9_lock_state_decode(u16 state, char *out, size_t size)
{
	size_t off = 0;
	unsigned int i;
	u16 bits = state;

	if (!size)
		return 0;
	out[0] = '\0';
	for (i = 0; i < 16 && bits; i++, bits >>= 1) {
		const char *name = i < ARRAY_SIZE(mesa_a9_lock_state_names) ?
				      mesa_a9_lock_state_names[i] : NULL;
		char tmp[16];

		if (!(bits & 1))
			continue;
		if (!name) {
			snprintf(tmp, sizeof(tmp), "bit%u", i);
			name = tmp;
		}
		if (off + 1 >= size)
			break;
		off += scnprintf(out + off, size - off, "%s%s",
				 off ? "|" : "", name);
	}
	return (int)off;
}
/* <<< MESA_A9_LOCK_CORE_END */

/* >>> MESA_A9_FRESH_CORE_BEGIN (host-testable block) */
/*
 * The T7000 fresh-provisioning opt-in is a one-way-per-boot state machine:
 * granting spends the boot's only window, clearing the flag never restores
 * a spent window, and a re-grant of a still-open window is a no-op. The
 * write handler adds the capability gate, the WRITE_ONCE stores and the
 * audit logs around this.
 */
static int mesa_a9_fresh_optin_next(bool allowed, bool used, bool on,
				    bool *next_allowed, bool *next_used)
{
	if (!on) {
		*next_allowed = false;
		*next_used = used;
		return 0;
	}
	if (allowed) {
		*next_allowed = true;
		*next_used = used;
		return 0;
	}
	if (used)
		return -EPERM;
	*next_allowed = true;
	*next_used = true;
	return 0;
}
/* <<< MESA_A9_FRESH_CORE_END */

/* Never ask the bus for more than the ADT's spi-frequency. */
#define MESA_A9_XFER_HZ_MAX	8000000

/* Apple startup allows three sanity checks; this experiment takes only one. */
#define MESA_A9_STATUS_MAX_ATTEMPTS 1

/* Proven AppleMesa command frames and bounds. */
#define MESA_A9_PATCH_MAX		(64 * 1024)
#define MESA_A9_PATCH_POLL_MS		1000
#define MESA_A9_CAPTURE_WAIT_MS		600000
#define MESA_A9_POLL_INTERVAL_MS	10
#define MESA_A9_FRAME_LEN		19668
#define MESA_A9_SENSOR_ID		0x3350
#define MESA_A9_PATCH_DONE_STATUS	0x29
#define MESA_A9_MATCH_FLAGS		9
#define MESA_A9_USER_ID			501
#define MESA_A9_MATCH_MODE_LEN		68
#define MESA_A9_IMAGE_INIT_LEN		151
#define MESA_A9_MATCH_RESULT_LEN		3234
#define MESA_A9_BACKGROUND_RESULT_LEN	3214
#define MESA_A9_OPERATION_STATE_LEN	2
#define MESA_A9_NOTIFY_SETTLE_MS	50
#define MESA_A9_SESSION_WAIT_MS		1000
#define MESA_A9_COUNTER_CHALLENGE_LEN	12
#define MESA_A9_ENCRYPTED_PARAM_MAX	54
#define MESA_A9_ENCRYPTED_FRAME_LEN	64
#define MESA_A9_ENCRYPTED_CRC_OFFSET	62
#define MESA_A9_CALIBRATION_MAX		0xfffc
#define MESA_A9_CALIBRATION_INFO_LEN	28
#define MESA_A9_CALIBRATION_SOURCE_FDR	3

static const u8 mesa_a9_patch_setup_tx[] = {
	/* AppleMesa handleCMD case 7 builds LE16 0x6080: bytes 80 60. */
	0x80, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00,
};

static const u8 mesa_a9_capture_start_tx[] = {
	0x80, 0x40, 0x00, 0x07, 0x00, 0x00, 0x00,
};

static const u8 mesa_a9_capture_pause_tx[] = {
	0x80, 0x41, 0x00, 0x07, 0x00, 0x00, 0x00,
};

/* Power sequencing delays from AppleMesa_setSensorPower (static analysis). */
#define MESA_A9_OFF_DEFAULT_MS	1000
#define MESA_A9_OFF_MAX_MS	5000

#define MESA_A9_BIO_STAGES 16
#define MESA_A9_STATUS_RETRY 5

struct mesa_a9_bio {
	struct workqueue_struct *queue;
	struct work_struct work;
	wait_queue_head_t *wq;
	/* Snapshots never take the hardware lock, which spans the finger wait. */
	struct mutex lock;
	struct sep_bio_a9_identities ids;
	struct sep_bio_enrol_poll enrol;
	struct sep_bio_verify_poll verify;
	u8 label[SEP_BIO_LABEL_LEN];
	u8 nonce[SEP_BIO_NONCE_LEN];
	u8 token_nonce[SEP_BIO_NONCE_LEN];
	u8 token_identity[SEP_BIO_UUID_LEN];
	u64 minted_mono, minted_boot;
	u64 generation;
	bool news;
	bool active;
	bool testing;		/* debugfs owns the sensor */
	bool cancel;
	bool capturing;		/* under the hardware lock, false for debugfs */
	bool global_loaded;
	bool user_loaded;
	bool restoring;
	bool needs_recovery;
};

enum mesa_catacomb_proto {
	MESA_CATACOMB_S8000 = 0,
	MESA_CATACOMB_T8010,
	MESA_CATACOMB_T7000,
};

struct mesa_variant {
	u16 id_min, id_max;
	u8 status_mask, patch_state, flagged_state;
	u8 counter_len, param_opcode, param_max, pair_failcode;
	u8 extra_param_len, module_serial_len;
	u32 frame_len, fallback_len, subarray_len;
	u32 on_gap_ms, on_delay_ms, off_gap_ms, off_delay_ms;
	enum mesa_catacomb_proto catacomb;
	bool sanddollar;
	bool vdd_1v8_optional;
	bool requires_restored_store;
};

static const struct mesa_variant mesa_t7000 = {
	.id_min = MESA_A9_SENSOR_ID, .id_max = MESA_A9_SENSOR_ID,
	.status_mask = 0xff, .patch_state = MESA_A9_MODE1_SENSOR_TYPE,
	.counter_len = MESA_A9_COUNTER_CHALLENGE_LEN, .param_opcode = 0x50,
	.param_max = MESA_A9_ENCRYPTED_PARAM_MAX, .pair_failcode = MESA_A9_FAILCODE_TYPE1,
	.frame_len = MESA_A9_FRAME_LEN, .on_gap_ms = 0, .on_delay_ms = 100,
	.off_gap_ms = 0, .off_delay_ms = 100,
	.catacomb = MESA_CATACOMB_T7000,
	.vdd_1v8_optional = true,
	/* T7000 requires either a restored store or no-iOS fresh-enrol opt-in. */
	.requires_restored_store = true,
};

static const struct mesa_variant mesa_s8000 = {
	.id_min = MESA_A9_SENSOR_ID, .id_max = MESA_A9_SENSOR_ID,
	.status_mask = 0xff, .patch_state = MESA_A9_MODE1_SENSOR_TYPE,
	.counter_len = MESA_A9_COUNTER_CHALLENGE_LEN, .param_opcode = 0x50,
	.param_max = MESA_A9_ENCRYPTED_PARAM_MAX, .pair_failcode = MESA_A9_FAILCODE_TYPE1,
	.frame_len = MESA_A9_FRAME_LEN, .on_gap_ms = 1, .on_delay_ms = 100,
	.off_gap_ms = 1, .off_delay_ms = MESA_A9_OFF_DEFAULT_MS,
	.catacomb = MESA_CATACOMB_S8000,
};

static const struct mesa_variant mesa_t8010 = {
	.id_min = 0x3351, .id_max = 0x3352, .status_mask = 0x3f,
	.patch_state = 0x20, .flagged_state = 0x1d,
	.counter_len = 64, .param_opcode = 0x55, .param_max = 55, .pair_failcode = 9,
	.extra_param_len = 77, .module_serial_len = 73,
	.frame_len = 29184, .fallback_len = 18432, .subarray_len = 2432,
	.on_gap_ms = 3, .on_delay_ms = 7, .off_gap_ms = 4, .off_delay_ms = 6,
	.catacomb = MESA_CATACOMB_T8010,
	.sanddollar = true,
};

struct mesa_a9 {
	const struct mesa_variant *variant;
	u32 on_gap_us, off_gap_us, on_delay_ms;
	atomic_t irq_pending;
	struct mesa_a9_bio bio;
	struct device *dev;
	struct spi_device *spi;
	struct regulator *vdd_1v8;
	struct regulator *vdd_3v0;

	/*
	 * One mutex for power sequencing and the status transfer. The IRQ
	 * handler does not take it, so disable_irq() under this lock cannot
	 * deadlock against the handler.
	 */
	struct mutex lock;
	u8 *sbio_raw_reply;
	size_t sbio_raw_len;

	struct dentry *dbg;

	bool armed;
	bool arm_used;			/* arm is one-way per boot */
	bool enroll_fresh_allowed;	/* opt-in: release the store gate this boot */
	bool enroll_fresh_used;		/* opt-in window spent; one-way per boot */
	bool powered;
	bool vdd_1v8_on;
	bool vdd_3v0_on;
	bool irq_requested;
	bool irq_enabled;
	bool mode_supported;
	bool configured;		/* spi_setup() done at first transfer */

	u32 bus_hz;			/* DT spi-max-frequency */
	u32 xfer_hz;			/* clamped to MESA_A9_XFER_HZ_MAX */
	u32 power_off_ms;

	atomic_t irq_count;
	wait_queue_head_t irq_wait;
	unsigned long last_irq;

	unsigned int status_attempts;
	int last_status_err;
	bool last_status_valid;
	u8 last_rx[MESA_A9_STATUS_XFER_LEN];
	struct mesa_a9_status last_status;

	/*
	 * Formatted output of the last status poll. A read that starts at
	 * offset 0 performs exactly one poll and fills this; later chunks of
	 * the same read sequence are served from here, so a short userspace
	 * buffer cannot turn one read into several transfers.
	 */
	char status_text[768];
	size_t status_text_len;

	u8 *patch_buf;
	size_t patch_len;
	int patch_half;
	bool patch_attempted;
	bool patch_loaded;
	u16 patch_version;
	int patch_result;
	u8 *calibration_buf;
	size_t calibration_len;
	bool calibration_attempted;
	bool calibration_applied;
	int calibration_result;
	u32 calibration_sep_status;
	size_t calibration_info_len;
	bool calibration_device_serial_sent;
	bool calibration_device_serial_skipped;
	bool calibration_gate_met;
	bool calibration_params_complete;
	struct mesa_a9_flow flow;
	bool session_attempted;
	bool session_ready;
	bool session_exchange_complete;
	bool session_counter_complete;
	bool session_pairing_skipped;
	bool session_params_complete;
	bool session_commit_complete;
	bool session_fallback_attempted;
	bool session_fallback_complete;
	bool session_teardown_attempted;
	bool session_teardown_complete;
	int session_result;
	u8 session_failed_cmd;
	u32 session_sep_status;
	u32 session_initial_sep_status;
	u32 session_teardown_sep_status;
	u32 session_exchange_type;
	u32 session_prepare_failcode;
	unsigned int session_sensor_crc_ok;
	unsigned int session_status_reports;
	unsigned int session_status_samples;
	unsigned int session_sensor_power_cycles;
	size_t session_patch_len;
	u8 session_command_mode;
	u8 session_sensor_type;
	u16 session_commit_value;

	bool capture_attempted;
	bool capture_complete;
	size_t capture_len;
	int capture_result;
	unsigned int capture_polls;

	/* First enrolment (debugfs enroll), under lock. */
	bool enroll_attempted;
	bool enroll_complete;
	bool enroll_no_catacomb_sent;
	u8 enroll_image_eligible;
	int enroll_image_error;
	int enroll_result;
	unsigned int enroll_touches;
	u32 enroll_stored;
	u32 enroll_sep_status;
	u16 enroll_step_status;
	u16 enroll_progress;
	u8 enroll_failed_cmd;
	u8 enroll_identity[20];
	bool relay_attempted;
	bool relay_complete;
	int relay_result;
	u8 relay_failed_cmd;
	u32 relay_sep_status;
	size_t relay_reply_len;
	unsigned long last_match_frame;	/* jiffies of the last frame a verify consumed, 0 = none */
	bool match_result_fetched;
	bool match_identity_found;
	u8 match_identity[20];
	u16 match_operation_state;
	u16 match_processing_error;
	u32 match_assessment;
	u32 match_feedback;
	u32 match_purpose;
	u8 match_image_eligible;
	u8 match_dirt_on_sensor;
	unsigned int match_notifications;
	unsigned int match_background_fetches;
	unsigned int lockstate_pushes;	/* kind-1 pushes drained this boot */
	u32 lockstate_last_user;	/* info field of the latest kind-1 push */
	u16 lockstate_last_value;	/* lock-state bits of the latest push */
};

/*
 * Every debugfs write and the status read pass through these two helpers.
 * Both run with mesa->lock held. The mutating entry points (arm, power) are
 * additionally write-only debugfs files (0200); state and irq-count are pure
 * memory reads and need no capability.
 */
/* Capture bring-up knobs, changeable at runtime under /sys/module/mesa_a9/parameters. */
/*
 * 250 ms: with a 10 ms status poll the sensor never reached state 7 (frame ready); at 250 ms every touch
 * produced a frame (measured on a j71t).  Apple does not poll at all, it waits for the interrupt.
 */
static unsigned int capture_poll_ms = 250;
static unsigned int capture_wait_ms = MESA_A9_CAPTURE_WAIT_MS;

static int mesa_a9_may_mutate(void)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	return 0;
}

static int mesa_a9_guard(struct mesa_a9 *mesa, bool require_power)
{
	int ret = mesa_a9_may_mutate();

	if (ret)
		return ret;
	if (!mesa->armed)
		return -EACCES;
	if (require_power && !mesa->powered)
		return -ENODEV;

	return 0;
}

static void mesa_a9_hex(char *out, size_t out_size, const u8 *data, size_t len)
{
	size_t i, used = 0;

	if (!out_size)
		return;

	out[0] = '\0';
	for (i = 0; i < len; i++) {
		int n = scnprintf(out + used, out_size - used, "%s%02x",
				  i ? " " : "", data[i]);

		if (!n)
			break;
		used += n;
	}
}

static void mesa_a9_irq_enable_locked(struct mesa_a9 *mesa);
static void mesa_a9_irq_disable_locked(struct mesa_a9 *mesa);

/*
 * Power on: 1V8, 1 ms, 3V0, 100 ms. If 3V0 fails, 1V8 goes back off before
 * the error is returned. The per-rail flags make a partial state explicit and
 * keep regulator_disable() balanced (the regulator core warns on unbalanced
 * disables).
 */
static int mesa_a9_power_on_locked(struct mesa_a9 *mesa)
{
	bool enabled_1v8 = false;
	int ret;

	if (mesa->powered) {
		mesa_a9_irq_enable_locked(mesa);
		return 0;
	}

	if (mesa->vdd_1v8 && !mesa->vdd_1v8_on) {
		ret = regulator_enable(mesa->vdd_1v8);
		if (ret) {
			dev_err(mesa->dev, "1v8 enable failed: %d\n", ret);
			return ret;
		}
		mesa->vdd_1v8_on = true;
		enabled_1v8 = true;
	}

	if (mesa->vdd_1v8 && mesa->on_gap_us)
		usleep_range(mesa->on_gap_us, mesa->on_gap_us + 250);

	if (!mesa->vdd_3v0_on) {
		ret = regulator_enable(mesa->vdd_3v0);
		if (ret) {
			dev_err(mesa->dev,
				"3v0 enable failed: %d%s\n",
				ret, enabled_1v8 ? "; rolling 1v8 back off" : "");
			if (enabled_1v8 && !regulator_disable(mesa->vdd_1v8))
				mesa->vdd_1v8_on = false;
			return ret;
		}
		mesa->vdd_3v0_on = true;
	}

	msleep(mesa->on_delay_ms);
	WRITE_ONCE(mesa->powered, true);
	/* Keep a potentially floating sensor IRQ disabled until supplies have
	 * settled. Firmware owns its trigger type; this only controls delivery.
	 */
	mesa_a9_irq_enable_locked(mesa);
	dev_info(mesa->dev, "power on: %s (%u ms settle)\n",
		 mesa->vdd_1v8 ? "1v8 then 3v0" : "3v0 only",
		 mesa->on_delay_ms);

	return 0;
}

/*
 * Power off: 3V0, 1 ms, 1V8, configured delay (default 1000 ms). Handles a
 * partial state: each rail is only disabled if this driver enabled it.
 */
static void mesa_a9_power_off_locked(struct mesa_a9 *mesa)
{
	bool any = mesa->vdd_1v8_on || mesa->vdd_3v0_on;

	/* Stop new sensor events before removing either rail. */
	mesa_a9_irq_disable_locked(mesa);

	if (mesa->vdd_3v0_on) {
		if (regulator_disable(mesa->vdd_3v0))
			dev_err(mesa->dev, "3v0 disable failed\n");
		else
			mesa->vdd_3v0_on = false;
	}

	if (any && mesa->vdd_1v8 && mesa->off_gap_us)
		usleep_range(mesa->off_gap_us, mesa->off_gap_us + 250);

	if (mesa->vdd_1v8 && mesa->vdd_1v8_on) {
		if (regulator_disable(mesa->vdd_1v8))
			dev_err(mesa->dev, "1v8 disable failed\n");
		else
			mesa->vdd_1v8_on = false;
	}

	WRITE_ONCE(mesa->powered, false);
	mesa->last_status_valid = false;
	/* The Mesa patch is RAM-only and disappears with either rail. */
	WRITE_ONCE(mesa->patch_loaded, false);
	mesa->patch_version = 0;

	if (any) {
		msleep(mesa->power_off_ms);
		dev_info(mesa->dev, "power off: %s (%u ms)\n",
			 mesa->vdd_1v8 ? "3v0 then 1v8" : "3v0 only",
			 mesa->power_off_ms);
	}
}

/*
 * AppleMesaSEPDriver::resetSensor always asks the physical Mesa provider for
 * reset type 2 before resetSensorAndLoadPatch/prepareSession.  AppleMesa maps
 * that selector to command 0x15, "Power cycle the sensor": on j71t this is a
 * complete 3V0/1V8 rail cycle using the board delays above, not the short
 * 0x14 SPI reset.  A failed UID exchange is retried only after this boundary.
 */
static int mesa_a9_session_power_cycle_locked(struct mesa_a9 *mesa)
{
	int ret;

	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		return -EIO;

	ret = mesa_a9_power_on_locked(mesa);
	if (!ret)
		mesa->session_sensor_power_cycles++;

	return ret;
}

static void mesa_a9_irq_enable_locked(struct mesa_a9 *mesa)
{
	if (mesa->irq_requested && !mesa->irq_enabled) {
		enable_irq(mesa->spi->irq);
		mesa->irq_enabled = true;
	}
}

static void mesa_a9_irq_disable_locked(struct mesa_a9 *mesa)
{
	if (mesa->irq_enabled) {
		disable_irq(mesa->spi->irq);
		if (atomic_xchg(&mesa->irq_pending, 0))
			enable_irq(mesa->spi->irq);
		mesa->irq_enabled = false;
	}
}

/*
 * The handler counts and times the edge. It never powers a rail, never talks
 * to the sensor, never logs per interrupt and never takes mesa->lock, so it
 * cannot deadlock with disable_irq() or with the status path. Trigger type is
 * whatever firmware put on the interrupt; no IRQF_TRIGGER_* flag is passed.
 */
static irqreturn_t mesa_a9_irq(int irq, void *data)
{
	struct mesa_a9 *mesa = data;

	if (mesa->variant->sanddollar && !atomic_xchg(&mesa->irq_pending, 1))
		disable_irq_nosync(irq);
	atomic_inc(&mesa->irq_count);
	WRITE_ONCE(mesa->last_irq, jiffies);
	wake_up(&mesa->irq_wait);

	return IRQ_HANDLED;
}

static int mesa_a9_configure_locked(struct mesa_a9 *mesa)
{
	int ret;

	if (!mesa->powered)
		return -ENODEV;
	if (!mesa->mode_supported)
		return -EOPNOTSUPP;
	if (mesa->configured)
		return 0;

	mesa->spi->max_speed_hz = mesa->xfer_hz;
	mesa->spi->bits_per_word = 8;
	ret = spi_setup(mesa->spi);
	if (!ret)
		mesa->configured = true;
	return ret;
}

static int mesa_a9_spi_locked(struct mesa_a9 *mesa, const void *tx,
			      void *rx, size_t len)
{
	void *tx_dma = NULL, *rx_dma = NULL;
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
		.speed_hz = mesa->xfer_hz,
		.bits_per_word = 8,
	};
	int ret;

	ret = mesa_a9_configure_locked(mesa);
	if (ret)
		return ret;
	if (!len || len > spi_max_transfer_size(mesa->spi))
		return -EMSGSIZE;

	/* Bounce stack, rodata or vmalloc buffers into DMA-safe kmalloc memory. */
	if (tx && (!virt_addr_valid(tx) || object_is_on_stack(tx))) {
		tx_dma = kmemdup(tx, len, GFP_KERNEL);
		if (!tx_dma)
			return -ENOMEM;
		xfer.tx_buf = tx_dma;
	}
	if (rx && (!virt_addr_valid(rx) || object_is_on_stack(rx))) {
		rx_dma = kzalloc(len, GFP_KERNEL);
		if (!rx_dma) {
			kfree_sensitive(tx_dma);
			return -ENOMEM;
		}
		xfer.rx_buf = rx_dma;
	}

	ret = spi_sync_transfer(mesa->spi, &xfer, 1);
	if (!ret && rx_dma)
		memcpy(rx, rx_dma, len);
	kfree_sensitive(tx_dma);
	kfree_sensitive(rx_dma);
	if (!ret && tx == mesa_a9_status_tx && atomic_xchg(&mesa->irq_pending, 0))
		enable_irq(mesa->spi->irq);
	return ret;
}

/* Internal status polls are not constrained by the legacy one-shot counter. */
static int mesa_a9_status_once_locked(struct mesa_a9 *mesa,
				      struct mesa_a9_status *status)
{
	u8 rx[MESA_A9_STATUS_XFER_LEN] = { 0 };
	unsigned int try;
	int ret;

	/*
	 * A status read changes nothing in the sensor, so a reply that does not parse is read again
	 * (twice at most).  On 2026-11-30 one such reply during the patch load stopped the whole
	 * session bring-up for that boot.
	 */
	for (try = 0; try < 3; try++) {
		memset(rx, 0, sizeof(rx));
		ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx, rx, sizeof(rx));
		if (ret)
			return ret;
		ret = mesa_status_parse(rx, sizeof(rx), status, mesa->variant->status_mask);
		if (ret != -EPROTO)
			return ret;
		dev_warn(mesa->dev, "status reply did not parse (try %u): %*ph\n", try + 1,
			 (int)sizeof(rx), rx);
		usleep_range(2000, 3000);
	}
	return ret;
}

/*
 * Exactly one bounded full-duplex transfer, exactly once per call. Nothing
 * retries: a caller either gets a validated status or the raw bytes and an
 * error. The transfer is 23 bytes at no more than 8 MHz.
 */
static int mesa_a9_status_locked(struct mesa_a9 *mesa)
{
	int ret;

	if (mesa->status_attempts >= MESA_A9_STATUS_MAX_ATTEMPTS)
		return -EALREADY;

	/* Never expose a previous reply as if it were the current one. */
	memset(mesa->last_rx, 0, sizeof(mesa->last_rx));
	memset(&mesa->last_status, 0, sizeof(mesa->last_status));
	mesa->last_status_valid = false;
	mesa->last_status_err = 0;

	mesa->status_attempts++;
	ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx, mesa->last_rx,
				 sizeof(mesa->last_rx));
	if (ret) {
		mesa->last_status_err = ret;
		mesa->last_status_valid = false;
		dev_err(mesa->dev, "status transfer failed: %d\n", ret);
		return ret;
	}

	ret = mesa_status_parse(mesa->last_rx, sizeof(mesa->last_rx),
				   &mesa->last_status, mesa->variant->status_mask);
	mesa->last_status_err = ret;
	mesa->last_status_valid = !ret;
	if (ret)
		dev_warn(mesa->dev, "status reply failed validation: %d\n", ret);

	return ret;
}

static void mesa_a9_patch_clear_locked(struct mesa_a9 *mesa)
{
	if (mesa->patch_buf) {
		memzero_explicit(mesa->patch_buf, MESA_A9_PATCH_MAX);
		kvfree(mesa->patch_buf);
	}
	mesa->patch_buf = NULL;
	mesa->patch_len = 0;
	mesa->patch_half = -1;
}

static void mesa_a9_calibration_clear_locked(struct mesa_a9 *mesa)
{
	if (mesa->calibration_buf) {
		memzero_explicit(mesa->calibration_buf, MESA_A9_CALIBRATION_MAX);
		kvfree(mesa->calibration_buf);
	}
	mesa->calibration_buf = NULL;
	mesa->calibration_len = 0;
}

static int mesa_a9_hex_nibble(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -EINVAL;
}

/*
 * Stage a SEP 0x5f reply as hexadecimal text. A new open starts at ppos zero
 * and replaces any previous staging. Arbitrary VFS write chunking is accepted;
 * whitespace is ignored and a half-byte is carried across writes.
 */
static ssize_t mesa_a9_patch_hex_write(struct file *file,
				       const char __user *ubuf,
				       size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char tmp[512];
	size_t done = 0;
	int ret;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_guard(mesa, false);
	if (ret)
		goto out;
	if (mesa->patch_attempted) {
		ret = -EALREADY;
		goto out;
	}
	if (!*ppos) {
		mesa_a9_patch_clear_locked(mesa);
		mesa->patch_buf = kvzalloc(MESA_A9_PATCH_MAX, GFP_KERNEL);
		if (!mesa->patch_buf) {
			ret = -ENOMEM;
			goto out;
		}
	}
	if (!mesa->patch_buf) {
		ret = -EINVAL;
		goto out;
	}

	while (done < count) {
		size_t i, n = min(sizeof(tmp), count - done);

		if (copy_from_user(tmp, ubuf + done, n)) {
			ret = -EFAULT;
			goto bad;
		}
		for (i = 0; i < n; i++) {
			int nibble;

			if (isspace(tmp[i]))
				continue;
			nibble = mesa_a9_hex_nibble(tmp[i]);
			if (nibble < 0) {
				ret = -EINVAL;
				goto bad;
			}
			if (mesa->patch_half < 0) {
				mesa->patch_half = nibble;
				continue;
			}
			if (mesa->patch_len >= MESA_A9_PATCH_MAX) {
				ret = -EFBIG;
				goto bad;
			}
			mesa->patch_buf[mesa->patch_len++] =
				(mesa->patch_half << 4) | nibble;
			mesa->patch_half = -1;
		}
		done += n;
	}

	*ppos += count;
	ret = count;
	goto out;
bad:
	mesa_a9_patch_clear_locked(mesa);
out:
	mutex_unlock(&mesa->lock);
	return ret;
}

static bool mesa_id_matches(struct mesa_a9 *mesa, const struct mesa_a9_status *st)
{
	u16 id = st->context;

	return !st->state && id >= mesa->variant->id_min && id <= mesa->variant->id_max;
}

static int mesa_a9_apply_patch_locked(struct mesa_a9 *mesa)
{
	struct mesa_a9_status st = { };
	unsigned int polls, max_polls;
	int ret;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (mesa->patch_attempted)
		return -EALREADY;
	if (!mesa->patch_buf || !mesa->patch_len || mesa->patch_half >= 0)
		return -EINVAL;

	mesa->patch_attempted = true;
	mesa->patch_result = -EINPROGRESS;

	ret = mesa_a9_status_once_locked(mesa, &st);
	if (ret)
		goto done;
	if (!mesa_id_matches(mesa, &st)) {
		ret = -ENODEV;
		goto done;
	}

	ret = mesa_a9_spi_locked(mesa, mesa_a9_patch_setup_tx, NULL,
				 sizeof(mesa_a9_patch_setup_tx));
	if (ret)
		goto done;

	/* Apple waits up to one second for kCMDSetupPatchEnable to reach idle. */
	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			goto done;
		if (st.state == 0)
			break;
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls) {
		ret = -ETIMEDOUT;
		goto done;
	}

	/* The SEP-provided blob is the exact raw transfer used by AppleMesa. */
	ret = mesa_a9_spi_locked(mesa, mesa->patch_buf, NULL,
				 mesa->patch_len);
	if (ret)
		goto done;

	max_polls = DIV_ROUND_UP(MESA_A9_PATCH_POLL_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			goto done;
		/* AppleMesa case 0x19 gates completion only on status 0x29. */
		if (st.raw[MESA_A9_STATUS_ST_STATUS] ==
					MESA_A9_PATCH_DONE_STATUS) {
			WRITE_ONCE(mesa->patch_loaded, true);
			mesa->patch_version = st.raw[15] |
				((st.flags9 & BIT(1)) ? BIT(8) : 0);
			ret = 0;
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls)
		ret = -ETIMEDOUT;

done:
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	mesa->patch_result = ret;
	mesa_a9_patch_clear_locked(mesa);
	return ret;
}

static int mesa_a9_sbio_xfer(u8 command, const void *input, size_t input_len,
			     void *output, size_t output_capacity,
			     size_t *output_len, u32 *sep_status)
{
	int ret;

	ret = apple_sep_a9_sbio_transfer(command, input, input_len, output,
					 output_capacity, output_len, sep_status);
	return ret;
}

/*
 * sendDeviceSerialNumberToSbio (0xfffffff0066ad7a4) sends
 * IOPlatformSerialNumber only when it is exactly 12 characters; otherwise it
 * skips 0x48 and returns success.  The device tree property may be a bare 12
 * bytes, a NUL-terminated 13 or zero padded; the string length decides, not
 * the property length.  Returns 1 with the serial copied, 0 when Apple would
 * skip the command.  The value never leaves this function except as the
 * 0x48 payload.
 */
static int mesa_a9_platform_serial(u8 serial[12])
{
	struct device_node *root;
	const char *property;
	int len, ret = 0;

	root = of_find_node_by_path("/");
	if (!root)
		return 0;
	property = of_get_property(root, "serial-number", &len);
	if (property && len >= 12 && strnlen(property, len) == 12) {
		memcpy(serial, property, 12);
		ret = 1;
	}
	of_node_put(root);
	return ret;
}

/*
 * AppleMesaSEPDriver::setCalibrationData (0xfffffff0066aa548) prefixes the
 * signed blob with a little-endian u32 source and sends the whole record as
 * SBIO 0x5b; 0x12e is "signature is not valid", 0x12f "serial number in
 * calibration doesn't match sensor serial number".  The live registry names
 * this unit's accepted source as FDR (3).  Only the flow may issue this step,
 * and the single-use staging is wiped whatever the outcome.
 */
static int mesa_a9_calibration_load_locked(struct mesa_a9 *mesa,
					   struct mesa_a9_flow_result *r)
{
	u8 *request = NULL;
	size_t request_len, out_len = 0;
	int ret;

	r->failed_cmd = 0x5b;
	if (!mesa_a9_flow_step_allowed(&mesa->flow, MESA_A9_STEP_CAL_LOAD) ||
	    !mesa->powered || mesa->calibration_attempted) {
		ret = -EPERM;
		goto done;
	}
	if (!mesa->calibration_buf || !mesa->calibration_len) {
		ret = -ENODATA;
		goto done;
	}
	if (check_add_overflow(mesa->calibration_len, sizeof(u32),
			       &request_len)) {
		ret = -EOVERFLOW;
		goto done;
	}

	mesa->calibration_gate_met = true;
	mesa->calibration_attempted = true;
	mesa->calibration_result = -EINPROGRESS;
	request = kvzalloc(request_len, GFP_KERNEL);
	if (!request) {
		ret = -ENOMEM;
		goto done;
	}
	put_unaligned_le32(MESA_A9_CALIBRATION_SOURCE_FDR, request);
	memcpy(request + sizeof(u32), mesa->calibration_buf,
	       mesa->calibration_len);

	ret = mesa_a9_sbio_xfer(0x5b, request, request_len, NULL, 0,
				&out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
done:
	if (request) {
		memzero_explicit(request, request_len);
		kvfree(request);
	}
	/* The same-unit FDR blob is single-use staging, even on failure. */
	mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

/* 0x63 takes no input and must return exactly the 28-byte info record. */
static int mesa_a9_calibration_info_locked(struct mesa_a9 *mesa,
					   struct mesa_a9_flow_result *r)
{
	u8 info[MESA_A9_CALIBRATION_INFO_LEN] = { };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x63;
	ret = mesa_a9_sbio_xfer(0x63, NULL, 0, info, sizeof(info),
				&out_len, &r->sep_status);
	if (!ret && out_len != sizeof(info))
		ret = -EPROTO;
	if (!ret)
		mesa->calibration_info_len = out_len;
	memzero_explicit(info, sizeof(info));
	return ret;
}

/*
 * Last step of setCalibrationData.  Apple logs and ignores a 0x48 failure,
 * and so does the flow for an SEP application status; a transport or
 * protocol failure leaves the mailbox unusable and stops it.  An absent or
 * non-12-character serial is Apple's skip, not a failure.
 */
static int mesa_a9_calibration_serial_locked(struct mesa_a9 *mesa,
					     struct mesa_a9_flow_result *r)
{
	u8 device_serial[12] = { };
	size_t out_len = 0;
	int ret = 0;

	r->failed_cmd = 0x48;
	if (!mesa_a9_platform_serial(device_serial)) {
		mesa->calibration_device_serial_skipped = true;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x48, device_serial, sizeof(device_serial),
				NULL, 0, &out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret)
		mesa->calibration_device_serial_sent = true;
done:
	memzero_explicit(device_serial, sizeof(device_serial));
	return ret;
}

/*
 * Carry one opaque SEP parameter record to Mesa exactly as AppleMesa's
 * command 0x16 does: fixed 64-byte 0x50 frame, payload at byte seven, zero
 * fill and a little-endian CRC over bytes 0..61.  The reply is asynchronous;
 * Apple accepts sensor status byte 8 equal to either zero or 0x29.
 */
#define MESA_T8010_PARAM2_LEN	77
#define MESA_CONTAINER_OVERHEAD	9

static int mesa_send_container(struct mesa_a9 *mesa, const u8 *payload,
			       size_t payload_len, size_t frame_len)
{
	u8 frame[MESA_T8010_PARAM2_LEN] = {};
	int irqs = atomic_read(&mesa->irq_count);
	int ret;

	if (!payload_len || frame_len < MESA_CONTAINER_OVERHEAD ||
	    frame_len > sizeof(frame) || payload_len > frame_len - MESA_CONTAINER_OVERHEAD)
		return -EINVAL;
	frame[0] = 0x80;
	frame[1] = mesa->variant->param_opcode;
	put_unaligned_le16(frame_len, frame + 3);
	memcpy(frame + 7, payload, payload_len);
	put_unaligned_le16(mesa_a9_crc16(frame, frame_len - 2), frame + frame_len - 2);
	ret = mesa_a9_spi_locked(mesa, frame, NULL, frame_len);
	memzero_explicit(frame, sizeof(frame));
	if (ret || !mesa->variant->sanddollar)
		return ret;
	if (!wait_event_timeout(mesa->irq_wait, atomic_read(&mesa->irq_count) != irqs,
				msecs_to_jiffies(MESA_A9_SESSION_WAIT_MS)))
		return -ETIMEDOUT;
	return 0;
}

static int mesa_a9_send_encrypted_params_locked(struct mesa_a9 *mesa,
						const u8 *payload, size_t payload_len,
						size_t frame_len)
{
	struct mesa_a9_status st = {};
	unsigned int max_polls, polls;
	int ret;

	ret = mesa_send_container(mesa, payload, payload_len, frame_len);
	if (ret)
		return ret;
	if (!mesa->variant->sanddollar)
		msleep(MESA_A9_SESSION_WAIT_MS);
	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			return ret;
		if (st.state == 0 &&
		    (st.status == 0 || st.status == MESA_A9_PATCH_DONE_STATUS))
			return 0;
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	return -ETIMEDOUT;
}

/*
 * AppleMesaSEPDriver::applySensorParams(coverageParamsOnly=0) for command
 * mode 1 on this j71t sensor applies exactly two encrypted records: SBIO 0x5d
 * with the LE32 signal-quality level, then SBIO 0x5c with four zero bytes.
 * The level ivar (this+0x1d28) is written only by the "SignalQuality"
 * property setter, which libBKDM1 never calls, so it is zero on this cold
 * path.  Each non-empty reply goes to the physical sensor in the 0x50
 * carrier above.  idleSensor first has no physical effect from session
 * state 2.  Apple answers SEP status 0x12d with a full reload, which this
 * port does not implement; the flow stops on it.  The same routine runs after
 * the patch and again inside setCalibrationData after 0x63.
 */
static int mesa_a9_apply_sensor_params_locked(struct mesa_a9 *mesa,
					       struct mesa_a9_flow_result *r)
{
	u8 input[4] = { };
	u8 output[MESA_T8010_PARAM2_LEN - MESA_CONTAINER_OVERHEAD] = { };
	const u8 commands[] = { 0x5d, 0x5c, 0x6a };
	size_t output_len;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < (mesa->variant->sanddollar ? ARRAY_SIZE(commands) : 2); i++) {
		bool extra = commands[i] == 0x6a;
		size_t frame_len = extra ? mesa->variant->extra_param_len : MESA_A9_ENCRYPTED_FRAME_LEN;
		size_t cap = extra ? sizeof(output) : mesa->variant->param_max;

		output_len = 0;
		r->sep_status = 0;
		r->failed_cmd = commands[i];
		ret = mesa_a9_sbio_xfer(commands[i], extra ? NULL : input,
					extra ? 0 : sizeof(input),
					output, cap, &output_len,
					&r->sep_status);
		if (!ret && extra && !output_len)
			continue;
		if (ret || !output_len || output_len > cap) {
			if (!ret)
				ret = -EPROTO;
			goto done;
		}

		r->failed_cmd = mesa->variant->param_opcode;
		ret = mesa_a9_send_encrypted_params_locked(mesa, output,
							 output_len, frame_len);
		memzero_explicit(output, sizeof(output));
		if (ret)
			goto done;
	}
	/* Type 3 can also use 0x6f; its enabling flag is unread. */
	r->failed_cmd = 0;
done:
	memzero_explicit(input, sizeof(input));
	memzero_explicit(output, sizeof(output));
	return ret;
}

/*
 * The rest of Apple's loadPatch path.  The 20-byte module-serial read is
 * intentionally omitted: it is a read-only cache population in XNU and no
 * byte from it is consumed by the SEP.  0x01 and 0x1f are unconditional in
 * Apple's path; the two-byte 0x1f value is kept only as non-secret
 * state-machine metadata.
 */
static int mesa_a9_commit_locked(struct mesa_a9_flow_result *r)
{
	size_t output_len = 0;
	int ret;

	r->failed_cmd = 0x01;
	ret = mesa_a9_sbio_xfer(0x01, NULL, 0, NULL, 0, &output_len,
				&r->sep_status);
	if (!ret && output_len)
		ret = -EPROTO;
	return ret;
}

static int mesa_a9_operation_state_locked(struct mesa_a9 *mesa,
					  struct mesa_a9_flow_result *r)
{
	u8 commit_reply[2] = { };
	size_t output_len = 0;
	int ret;

	r->failed_cmd = 0x1f;
	ret = mesa_a9_sbio_xfer(0x1f, NULL, 0, commit_reply,
				sizeof(commit_reply), &output_len,
				&r->sep_status);
	if (!ret && output_len != sizeof(commit_reply))
		ret = -EPROTO;
	if (!ret) {
		mesa->session_commit_value = get_unaligned_le16(commit_reply);
		mesa->session_commit_complete = true;
	}
	memzero_explicit(commit_reply, sizeof(commit_reply));
	return ret;
}

/*
 * AppleMesa's command-mode-1 sensor transforms used during session setup.
 * The request is one 0x80-framed command (0x72 or 0x73).  The sensor then
 * reports state 7 and the complete response length in the normal status
 * record.  Apple follows with readSensorData (0x13), clocks the response, and
 * takes the transform bytes at offset 9.  Both exchanges are volatile: they
 * neither address nor write sensor NVM.
 */
static int mesa_read_transform(struct mesa_a9 *mesa, u8 *output, size_t output_len,
			       bool final_status, bool check_crc)
{
	struct mesa_a9_status st = {};
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b, 0, 0, 0 };
	u8 rx[MESA_A9_SENSOR_REPLY_OVERHEAD +
	      MESA_A9_COUNTER_RESPONSE_LEN] = { };
	u8 zeros[sizeof(rx)] = { };
	const size_t rx_len = MESA_A9_SENSOR_REPLY_OVERHEAD + output_len;
	unsigned int max_polls, polls;
	int ret;

	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			goto done;
		if (st.state == 7) {
			if (st.context != rx_len) {
				ret = -EPROTO;
				goto done;
			}
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls) {
		ret = -ETIMEDOUT;
		goto done;
	}

	put_unaligned_le32(rx_len, read_cmd + 7);
	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret)
		goto done;
	ret = mesa_a9_spi_locked(mesa, zeros, rx, rx_len);
	if (ret)
		goto done;
	if (check_crc) {
		ret = mesa_a9_sensor_response_extract(rx, rx_len, output, output_len);
		if (ret)
			goto done;
		mesa->session_sensor_crc_ok++;
	} else {
		memcpy(output, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, output_len);
	}

	if (final_status)
		ret = mesa_a9_status_once_locked(mesa, &st);
done:
	memzero_explicit(rx, sizeof(rx));
	memzero_explicit(zeros, sizeof(zeros));
	return ret;
}

static int mesa_a9_sensor_transform_locked(struct mesa_a9 *mesa, u8 command,
					   const u8 *input, size_t input_len,
					   u8 *output, size_t output_len)
{
	u8 tx[7 + MESA_A9_COUNTER_RESPONSE_LEN] = {};
	const size_t tx_len = 7 + input_len;
	int ret;

	if ((command != 0x72 && command != 0x73) || !input || !output ||
	    !input_len || input_len > sizeof(tx) - 7 ||
	    !output_len || output_len > MESA_A9_COUNTER_RESPONSE_LEN)
		return -EINVAL;

	tx[0] = 0x80;
	tx[1] = command;
	put_unaligned_le32(tx_len, tx + 3);
	memcpy(tx + 7, input, input_len);
	ret = mesa_a9_spi_locked(mesa, tx, NULL, tx_len);
	memzero_explicit(tx, sizeof(tx));
	if (ret)
		return ret;
	return mesa_read_transform(mesa, output, output_len, true,
				   command != 0x72 || !mesa->variant->sanddollar);
}

static int mesa_t8010_module_serial(struct mesa_a9 *mesa, struct mesa_a9_flow_result *r)
{
	struct mesa_a9_status st;
	u8 request[64] = {}, response[64] = {}, serial[20] = {};
	size_t len;
	int ret;

	ret = mesa_a9_status_once_locked(mesa, &st);
	if (ret)
		return ret;
	r->failed_cmd = 0x31;
	ret = mesa_a9_sbio_xfer(0x31, NULL, 0, request, sizeof(request), &len, &r->sep_status);
	if (!ret && len != sizeof(request))
		ret = -EPROTO;
	if (ret)
		goto out;
	r->failed_cmd = mesa->variant->param_opcode;
	ret = mesa_send_container(mesa, request, sizeof(request),
				  mesa->variant->module_serial_len);
	if (ret)
		goto out;
	ret = mesa_read_transform(mesa, response, sizeof(response), false, true);
	if (ret)
		goto out;
	r->failed_cmd = 0x32;
	ret = mesa_a9_sbio_xfer(0x32, response, sizeof(response), serial, sizeof(serial),
				&len, &r->sep_status);
	if (!ret && len != 18 && len != 20)
		ret = -EPROTO;
out:
	memzero_explicit(request, sizeof(request));
	memzero_explicit(response, sizeof(response));
	memzero_explicit(serial, sizeof(serial));
	return ret;
}

/* One complete, volatile 0x15 -> sensor 0x72 -> 0x16 exchange. */
static int mesa_a9_key_exchange_locked(struct mesa_a9 *mesa, u32 session_type,
					       u8 *failed_cmd,
					       u32 *last_sep_status)
{
	u8 request[4] = { };
	u8 challenge[MESA_A9_KX_LEN] = { };
	u8 response[MESA_A9_KX_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	*failed_cmd = 0;
	*last_sep_status = 0;
	put_unaligned_le32(session_type, request);

	ret = mesa_a9_sbio_xfer(0x15, request, sizeof(request), challenge,
				sizeof(challenge), &out_len, &status);
	*last_sep_status = status;
	if (ret || out_len != sizeof(challenge)) {
		if (!ret)
			ret = -EPROTO;
		*failed_cmd = 0x15;
		goto done;
	}

	ret = mesa_a9_sensor_transform_locked(mesa, 0x72, challenge,
					      sizeof(challenge), response,
					      sizeof(response));
	if (ret) {
		*failed_cmd = 0x72;
		goto done;
	}

	out_len = 0;
	status = 0;
	ret = mesa_a9_sbio_xfer(0x16, response, sizeof(response), NULL, 0,
				&out_len, &status);
	*last_sep_status = status;
	if (ret || out_len) {
		if (!ret)
			ret = -EPROTO;
		*failed_cmd = 0x16;
	}

done:
	memzero_explicit(request, sizeof(request));
	memzero_explicit(challenge, sizeof(challenge));
	memzero_explicit(response, sizeof(response));
	return ret;
}

/*
 * The physical half of handleSensorStatus after reset type 2: one fresh
 * status, SensorID 0x3350 in state 0, command mode from status byte 12 and
 * the composite sensor type from bytes 8 and 10.  With no AP session yet
 * there is no 0x19/0x1a teardown.  The record is kept for 0x17.
 */
static int mesa_a9_session_status_locked(struct mesa_a9 *mesa,
					 struct mesa_a9_status *st,
					 struct mesa_a9_flow_result *r)
{
	int ret;

	ret = mesa_a9_status_once_locked(mesa, st);
	if (ret)
		return ret;
	if (!mesa_id_matches(mesa, st))
		return -ENODEV;
	mesa->session_status_samples++;
	switch (st->raw[12]) {
	case 0x50:
		r->command_mode = 1;
		break;
	case 0x51:
		r->command_mode = 2;
		break;
	case 0x52:
		r->command_mode = 3;
		break;
	case 0x54:
		r->command_mode = 4;
		break;
	default:
		return -EPROTO;
	}
	r->sensor_type = (st->raw[8] & 0x3f) | st->raw[10];
	mesa->session_command_mode = r->command_mode;
	mesa->session_sensor_type = r->sensor_type;
	return 0;
}

/*
 * kCMDGetSerialNum (AppleMesa command 0): header 80 70 00 07 00 00 00, then
 * the usual data-available status (state 7, 27 bytes), readSensorData and a
 * 27-byte reply whose bytes 9..24 are the 16-byte sensor serial.  Apple checks
 * only the length (0x1b; 0x0b is the error reply), not the CRC.
 */
#define MESA_A9_SERIAL_LEN		16
#define MESA_A9_SERIAL_REPLY_LEN	27

static int mesa_a9_sensor_serial_locked(struct mesa_a9 *mesa,
					u8 serial[MESA_A9_SERIAL_LEN])
{
	static const u8 tx[7] = { 0x80, 0x70, 0x00, 0x07, 0x00, 0x00, 0x00 };
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b, 0, 0, 0 };
	u8 rx[MESA_A9_SERIAL_REPLY_LEN] = { };
	u8 zeros[MESA_A9_SERIAL_REPLY_LEN] = { };
	struct mesa_a9_status st = { };
	unsigned int max_polls, polls;
	u16 crc;
	int ret;

	ret = mesa_a9_spi_locked(mesa, tx, NULL, sizeof(tx));
	if (ret)
		return ret;

	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			return ret;
		if (st.state == 7) {
			if (st.context != sizeof(rx)) {
				dev_err(&mesa->spi->dev,
					"serial: data-available length %u, want %zu\n",
					st.context, sizeof(rx));
				return -EPROTO;
			}
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls)
		return -ETIMEDOUT;

	put_unaligned_le32(sizeof(rx), read_cmd + 7);
	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret)
		return ret;
	ret = mesa_a9_spi_locked(mesa, zeros, rx, sizeof(rx));
	if (ret)
		return ret;

	crc = (u16)rx[sizeof(rx) - 2] | (u16)rx[sizeof(rx) - 1] << 8;
	dev_info(&mesa->spi->dev, "serial: read 27 bytes, crc_ok=%u\n",
		 mesa_a9_crc16(rx, sizeof(rx) - 2) == crc);
	memcpy(serial, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, MESA_A9_SERIAL_LEN);

	/* Same trailing validity poll as the other data replies. */
	return mesa_a9_status_once_locked(mesa, &st);
}

/* The CALB payload contains the sensor serial at offset 0x1c. */
static const u8 *mesa_a9_calibration_serial(const struct mesa_a9 *mesa)
{
	const u8 *buf = mesa->calibration_buf;
	size_t i;

	if (!buf || mesa->calibration_len < 0x200)
		return NULL;
	for (i = 0x10; i < 0x200; i++) {
		if (i + 0x0c + MESA_A9_SERIAL_LEN > mesa->calibration_len)
			break;
		if (!memcmp(buf + i, "CALB", 4))
			return buf + i + 0x0c;
	}
	return NULL;
}

/*
 * prepareSession: AppleMesa command 0 (kCMDGetSerialNum), then SBIO 0x17 with
 * the 16-byte sensor serial.  Not the status record: sepOS stores these bytes,
 * derives the type-1 pairing key from them and checks the calibration serial
 * against them (from reverse engineering of sepOS for this device).
 */
static int mesa_a9_session_report_locked(struct mesa_a9 *mesa,
					 const struct mesa_a9_status *st,
					 struct mesa_a9_flow_result *r)
{
	u8 serial[MESA_A9_SERIAL_LEN] = { };
	const u8 *expected = mesa_a9_calibration_serial(mesa);
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x70;
	ret = mesa_a9_sensor_serial_locked(mesa, serial);
	if (ret) {
		dev_err(&mesa->spi->dev, "serial: GetSerialNum failed %d\n", ret);
		return ret;
	}
	/*
	 * Session-only diagnostics have no calibration. Sanddollar uses
	 * another record layout. On T7000 reject a mismatch before reporting
	 * the serial or submitting calibration; keep S8000 diagnostic-only.
	 */
	if (mesa->calibration_len && !mesa->variant->sanddollar) {
		int match = expected ? !memcmp(expected, serial, sizeof(serial)) : -1;

		if (mesa->variant->catacomb == MESA_CATACOMB_T7000) {
			if (match != 1) {
				memzero_explicit(serial, sizeof(serial));
				return -EINVAL;
			}
		} else {
			dev_info(&mesa->spi->dev, "serial: matches_calibration=%d\n",
				 match);
		}
	}

	r->failed_cmd = 0x17;
	ret = mesa_a9_sbio_xfer(0x17, serial, sizeof(serial), NULL, 0,
				&out_len, &r->sep_status);
	memzero_explicit(serial, sizeof(serial));
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret) {
		mesa->session_status_reports++;
		r->failed_cmd = 0;
	}
	return ret;
}

/* initializeSequenceCounter: 0x42 -> sensor 0x73 -> 0x18, all volatile. */
static int mesa_a9_session_counter_locked(struct mesa_a9 *mesa,
					  struct mesa_a9_flow_result *r)
{
	u8 counter_challenge[MESA_A9_COUNTER_RESPONSE_LEN] = { };
	u8 counter_response[MESA_A9_COUNTER_RESPONSE_LEN] = { };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x42;
	ret = mesa_a9_sbio_xfer(0x42, NULL, 0, counter_challenge,
				mesa->variant->counter_len, &out_len,
				&r->sep_status);
	if (!ret && out_len != mesa->variant->counter_len)
		ret = -EPROTO;
	if (ret)
		goto done;
	r->failed_cmd = 0x73;
	ret = mesa_a9_sensor_transform_locked(mesa, 0x73, counter_challenge,
					      mesa->variant->counter_len,
					      counter_response,
					      sizeof(counter_response));
	if (ret)
		goto done;
	out_len = 0;
	r->failed_cmd = 0x18;
	ret = mesa_a9_sbio_xfer(0x18, counter_response,
				sizeof(counter_response), NULL, 0,
				&out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret) {
		mesa->session_counter_complete = true;
		r->failed_cmd = 0;
	}
done:
	memzero_explicit(counter_challenge, sizeof(counter_challenge));
	memzero_explicit(counter_response, sizeof(counter_response));
	return ret;
}

/* loadPatch normalizes automatic type 4 to LE16 2 for the 0x6e sensor. */
static int mesa_a9_patch_fetch_locked(struct mesa_a9 *mesa,
				      struct mesa_a9_flow_result *r)
{
	u8 patch_type[2] = { 2, 0 };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x5f;
	mesa_a9_patch_clear_locked(mesa);
	mesa->patch_buf = kvzalloc(MESA_A9_PATCH_MAX, GFP_KERNEL);
	if (!mesa->patch_buf)
		return -ENOMEM;
	ret = mesa_a9_sbio_xfer(0x5f, patch_type, sizeof(patch_type),
				mesa->patch_buf, MESA_A9_PATCH_MAX,
				&out_len, &r->sep_status);
	if (!ret && (!out_len || out_len > MESA_A9_PATCH_MAX))
		ret = -EPROTO;
	if (ret) {
		mesa_a9_patch_clear_locked(mesa);
		return ret;
	}
	mesa->patch_len = out_len;
	mesa->session_patch_len = out_len;
	mesa->patch_half = -1;
	return 0;
}

/* Run exactly one flow step; every payload stays inside these helpers. */
static int mesa_a9_flow_run_step_locked(struct mesa_a9 *mesa,
					enum mesa_a9_step step,
					struct mesa_a9_status *st,
					struct mesa_a9_flow_result *r)
{
	int ret;

	if (!mesa_a9_flow_step_allowed(&mesa->flow, step))
		return -EPERM;

	switch (step) {
	case MESA_A9_STEP_RESET:
		mesa->flow.sanddollar = mesa->variant->sanddollar;
		mesa->flow.pair_failcode = mesa->variant->pair_failcode;
		/* With apple,aop-mesa the owner sends the AOP's reset notices. */
		/* resetSensorAndLoadPatch: reset type 2 is a full rail cycle. */
		return mesa_a9_session_power_cycle_locked(mesa);
	case MESA_A9_STEP_STATUS:
		return mesa_a9_session_status_locked(mesa, st, r);
	case MESA_A9_STEP_REPORT:
		return mesa_a9_session_report_locked(mesa, st, r);
	case MESA_A9_STEP_PAIR:
		if (mesa->variant->sanddollar &&
		    mesa->session_sensor_type != mesa->variant->patch_state &&
		    mesa->session_sensor_type != mesa->variant->flagged_state)
			mesa->flow.pair_failcode = 0;
		/*
		 * prepareNotPairedSession leaves outEstablishPaired=true for
		 * generation 1, type 0x6e and failcode 4, so prepareSession runs
		 * performKeyExchange(type 1).
		 */
		mesa->session_exchange_type = 1;
		ret = mesa_a9_key_exchange_locked(mesa, 1, &r->failed_cmd,
						  &r->sep_status);
		if (!ret)
			mesa->session_exchange_complete = true;
		return ret;
	case MESA_A9_STEP_COUNTER:
		return mesa_a9_session_counter_locked(mesa, r);
	case MESA_A9_STEP_PATCH_FETCH:
		if (mesa->variant->sanddollar &&
		    (st->status == 0 || st->status == 0x1d || st->status == 0x3d ||
		     (mesa->session_sensor_type != mesa->variant->patch_state &&
		      !(mesa->session_sensor_type == mesa->variant->flagged_state &&
			(st->status & BIT(7)))))) {
			dev_warn(mesa->dev, "state %#x (raw %#x): patch type 1 selection is not implemented (condition unread)\n",
				 mesa->session_sensor_type, st->status);
			return -EOPNOTSUPP;
		}
		return mesa_a9_patch_fetch_locked(mesa, r);
	case MESA_A9_STEP_PATCH_LOAD:
		r->failed_cmd = 0x06;
		return mesa_a9_apply_patch_locked(mesa);
	case MESA_A9_STEP_PARAMS:
		ret = mesa_a9_apply_sensor_params_locked(mesa, r);
		if (!ret)
			mesa->session_params_complete = true;
		return ret;
	case MESA_A9_STEP_COMMIT:
		if (mesa->variant->sanddollar) {
			ret = mesa_t8010_module_serial(mesa, r);
			if (ret)
				return ret;
		}
		return mesa_a9_commit_locked(r);
	case MESA_A9_STEP_OPSTATE:
		return mesa_a9_operation_state_locked(mesa, r);
	case MESA_A9_STEP_CAL_LOAD:
		return mesa_a9_calibration_load_locked(mesa, r);
	case MESA_A9_STEP_CAL_INFO:
		return mesa_a9_calibration_info_locked(mesa, r);
	case MESA_A9_STEP_CAL_PARAMS:
		ret = mesa_a9_apply_sensor_params_locked(mesa, r);
		if (!ret)
			mesa->calibration_params_complete = true;
		return ret;
	case MESA_A9_STEP_CAL_SERIAL:
		return mesa_a9_calibration_serial_locked(mesa, r);
	default:
		return -EPERM;
	}
}

#define MESA_A9_NOTIFY_TAGS (BIT(1) | BIT(2) | BIT(3) | BIT(APPLE_SEP_A9_NOTIFY_DEVICE_LIST))

static bool mesa_bio_present(struct mesa_a9 *mesa)
{
	return READ_ONCE(mesa->session_ready) && READ_ONCE(mesa->powered) &&
	       READ_ONCE(mesa->patch_loaded);
}

/* Keep the readiness event, discovery and request admission consistent. */
static int mesa_bio_check_ready(struct mesa_a9 *mesa)
{
	if (!mesa_bio_present(mesa) || READ_ONCE(mesa->bio.needs_recovery))
		return -ENODEV;

	return apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
}

/*
 * One prepare write is Apple's initSensor up to AppleMesa initSensor: the
 * first resetSensorAndCheckProvisioning, then setCalibrationData.  The flow
 * core decides every transition; this loop only executes and records.  The
 * calibration blob must already be staged so that 0x5b cannot be sent from
 * anywhere else.  Any stop powers the sensor down and wipes all staging.
 *
 * Keep the complete transaction in kernel memory.  Neither the status-derived
 * session material, the calibration nor the proprietary patch blob is
 * exported or logged.
 */
static int mesa_a9_prepare_session_locked(struct mesa_a9 *mesa, bool session_only)
{
	struct mesa_a9_status st = { };
	struct mesa_a9_flow_result r = { };
	enum mesa_a9_step step, ran;
	int ret;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	/* A second session would need reset notice 0x19 or 0x1a on T8010.
	 * Their selecting condition is unread. Keep the one-attempt limit.
	 */
	if (mesa->session_attempted && mesa->variant->sanddollar)
		dev_warn(mesa->dev, "second session refused: reset notice selector unknown\n");
	if (mesa->session_attempted || mesa->patch_attempted ||
	    mesa->calibration_attempted)
		return -EALREADY;
	if (!session_only && (!mesa->calibration_buf || !mesa->calibration_len))
		return -ENOKEY;
	/* Without the calibration steps nothing may be staged for them. */
	if (session_only && mesa->calibration_buf)
		return -EBUSY;

	mesa->session_attempted = true;
	WRITE_ONCE(mesa->session_ready, false);
	mesa->session_exchange_complete = false;
	mesa->session_counter_complete = false;
	mesa->session_pairing_skipped = false;
	mesa->session_params_complete = false;
	mesa->session_commit_complete = false;
	mesa->session_fallback_attempted = false;
	mesa->session_fallback_complete = false;
	mesa->session_teardown_attempted = false;
	mesa->session_teardown_complete = false;
	mesa->session_result = -EINPROGRESS;
	mesa->session_failed_cmd = 0;
	mesa->session_sep_status = 0;
	mesa->session_initial_sep_status = 0;
	mesa->session_teardown_sep_status = 0;
	mesa->session_exchange_type = 0;
	mesa->session_prepare_failcode = 4;
	mesa->session_sensor_crc_ok = 0;
	mesa->session_status_reports = 0;
	mesa->session_status_samples = 0;
	mesa->session_sensor_power_cycles = 0;
	mesa->session_patch_len = 0;
	mesa->session_command_mode = 0;
	mesa->session_sensor_type = 0;
	mesa->session_commit_value = 0;
	mesa->calibration_applied = false;
	mesa->calibration_sep_status = 0;
	mesa->calibration_info_len = 0;
	mesa->calibration_device_serial_sent = false;
	mesa->calibration_device_serial_skipped = false;
	mesa->calibration_gate_met = false;
	mesa->calibration_params_complete = false;

	for (step = mesa_a9_flow_begin(&mesa->flow);
	     step != MESA_A9_STEP_DONE && step != MESA_A9_STEP_STOP;
	     step = mesa_a9_flow_next(&mesa->flow, &r)) {
		memset(&r, 0, sizeof(r));
		ran = step;
		r.ret = mesa_a9_flow_run_step_locked(mesa, step, &st, &r);
		if (ran <= MESA_A9_STEP_OPSTATE) {
			if (r.ret) {
				mesa->session_result = r.ret;
				mesa->session_failed_cmd = r.failed_cmd;
				mesa->session_sep_status = r.sep_status;
			} else if (ran == MESA_A9_STEP_OPSTATE) {
				mesa->session_result = 0;
			}
		} else {
			mesa->calibration_sep_status = r.sep_status;
			if (r.ret)
				mesa->calibration_result = r.ret;
		}
		if (ran == MESA_A9_STEP_PAIR && mesa->flow.pair_failcode &&
		    (mesa_a9_flow_recognized_failure(&r) ||
		     (mesa->variant->sanddollar && r.failed_cmd == 0x16 && r.sep_status)))
			mesa->session_prepare_failcode = mesa->variant->pair_failcode;
		/*
		 * The session alone: stop once the commit and the operating
		 * state went through. The sensor keeps its patch and stays
		 * powered; no calibration is sent and no match can start.
		 */
		if (session_only && ran == MESA_A9_STEP_OPSTATE && !r.ret) {
			mesa->last_status = st;
			mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
			memzero_explicit(&st, sizeof(st));
			memzero_explicit(&r, sizeof(r));
			dev_info(mesa->dev,
				 "flow session-only: done through commit, steps=%u\n",
				 mesa->flow.steps);
			return 0;
		}
	}

	/* A rejected 0x48 is ignored by Apple: the calibration still counts. */
	mesa->calibration_applied = mesa->flow.calibration_complete;
	if (mesa->flow.calibration_complete)
		mesa->calibration_result = 0;
	WRITE_ONCE(mesa->session_ready, step == MESA_A9_STEP_DONE);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	memzero_explicit(&st, sizeof(st));
	memzero_explicit(&r, sizeof(r));
	mesa_a9_calibration_clear_locked(mesa);

	dev_info(mesa->dev,
		 "flow %s: stop_step=%s reason=%s ret=%d cmd=%#x sep_status=%#x steps=%u\n",
		 mesa_a9_step_name(step),
		 mesa_a9_step_name(mesa->flow.stop_step),
		 mesa_a9_stop_name(mesa->flow.stop_reason),
		 mesa->flow.stop_ret, mesa->flow.stop_cmd,
		 mesa->flow.stop_sep_status, mesa->flow.steps);
	if (mesa->session_ready) {
		/* Preparation succeeded even if a service event blocks capture. */
		ret = mesa_bio_check_ready(mesa);
		if (!ret)
			apple_sep_a9_bio_sensor_ready();
		else
			dev_warn(mesa->dev, "sensor prepared, biometric service unavailable (%d)\n",
				 ret);
		return 0;
	}

	/* One attempt per boot: no retry, rails off, nothing left staged. */
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_power_off_locked(mesa);
	return mesa->flow.stop_ret ? mesa->flow.stop_ret : -ECANCELED;
}

/*
 * One observed normal-unlock operation.  libBKDM1 builds MatchMode as a
 * zeroed 68-byte record with processedFlags at +0 and userID at +4.  The
 * first-unlock trace uses flags 9 and user 501.  There is no credential-set,
 * extend-enrolment, no-bio-lockout or selected-identity attachment here.
 *
 * The per-image record is the 151-byte base form recovered from
 * AppleMesaSEPDriver.  This single-frame attempt marks only firstImage; the
 * optional identity/template tails are absent.  The frame and the 192-byte
 * result remain in kernel memory and are explicitly erased.
 */
static __maybe_unused int mesa_a9_match_begin_locked(struct mesa_a9 *mesa)
{
	u8 match[MESA_A9_MATCH_MODE_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	mesa->relay_attempted = true;
	mesa->relay_complete = false;
	mesa->relay_result = -EINPROGRESS;
	mesa->relay_failed_cmd = 0;
	mesa->relay_sep_status = 0;
	mesa->relay_reply_len = 0;
	mesa->match_result_fetched = false;
	mesa->match_identity_found = false;
	mesa->match_operation_state = 0;
	mesa->match_processing_error = 0;
	mesa->match_assessment = 0;
	mesa->match_feedback = 0;
	mesa->match_purpose = 0;
	mesa->match_image_eligible = 0;
	mesa->match_dirt_on_sensor = 0;
	mesa->match_notifications = 0;
	mesa->match_background_fetches = 0;

	put_unaligned_le32(MESA_A9_MATCH_FLAGS, match + 0);
	put_unaligned_le32(MESA_A9_USER_ID, match + 4);
	ret = mesa_a9_sbio_xfer(0x25, match, sizeof(match), NULL, 0,
				&out_len, &status);
	memzero_explicit(match, sizeof(match));
	if (ret) {
		mesa->relay_failed_cmd = 0x25;
		mesa->relay_sep_status = status;
		mesa->relay_result = ret;
	}
	return ret;
}

static int mesa_a9_relay_frame_locked(struct mesa_a9 *mesa, const u8 *frame,
				      struct mesa_a9_image_result *decoded,
				      bool enroll, bool first)
{
	u8 image[MESA_A9_IMAGE_INIT_LEN] = { };
	u8 result[MESA_A9_IMAGE_RESULT_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	ret = mesa_a9_sbio_xfer(0x23, NULL, 0, NULL, 0, &out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x23;
		goto done;
	}

	put_unaligned_le32(enroll ? 0 : MESA_A9_MATCH_FLAGS, image + 0x00);
	image[0x07] = first;			/* firstImage */
	image[0x12] = !enroll;			/* mode == match */
	image[0x13] = enroll;			/* mode == enrollment */
	put_unaligned_le64(ktime_get_ns(), image + 0x40);
	put_unaligned_le32(1, image + 0x48);	/* Mesa image type */
	/*
	 * +0x4d is the Home button state of the image, which AppleMesa fills for every image on this
	 * sensor generation (handleCaptureData): 1 = no button event since the previous image and the
	 * button is up.  sepOS takes a no-match on any other value as provisional (the AP is expected
	 * to replay a passive image) and counts it; after two it answers 0x09 with status 1 until the
	 * next match.  Linux relays one passive image per touch, so the value is always 1.  Seen on
	 * 2026-12-01 with 0 here: three matches in a row failed after two no-match touches.
	 */
	image[0x4d] = 1;
	put_unaligned_le32(1, image + 0x4f);	/* local Mesa image */
	put_unaligned_le32(MESA_A9_USER_ID, image + 0x67);
	/* +0x53 UUID, +0x83 identity, +0x93 count stay zero. */

	ret = mesa_a9_sbio_xfer(0x06, image, sizeof(image), NULL, 0,
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x06;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x65, frame, mesa->variant->frame_len, NULL, 0,
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x65;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x07, NULL, 0, result, sizeof(result),
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	if (out_len != sizeof(result)) {
		ret = -EPROTO;
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	ret = mesa_a9_image_result_parse(result, out_len, decoded);
	if (ret) {
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	mesa->relay_reply_len = out_len;
done:
	mesa->relay_sep_status = status;
	mesa->relay_result = ret;
	memzero_explicit(image, sizeof(image));
	memzero_explicit(result, sizeof(result));
	return ret;
}

/*
 * Kind-1 lock-state pushes are the session's unlock evidence: log every one
 * with its decoded bits and keep the latest in debugfs state.
 */
static void mesa_a9_log_lock_state(struct device *dev, u32 user, u16 state)
{
	char names[192];

	mesa_a9_lock_state_decode(state, names, sizeof(names));
	dev_info(dev, "kind-1 lock-state push: user %u, state %#06x [%s]\n",
		 user, state, names);
}

/*
 * Drain the self-contained SBIO service words already captured by sep-a9.
 * Kinds 1 and 2 update Apple's per-user caches and require no wire reply;
 * kind 1 is the lock-state push, logged and remembered in debugfs state.
 * Kind 3 is the only observed notification that causes an immediate transfer:
 * Apple fetches one 3214-byte background result with command 0x21.
 */
static int mesa_a9_drain_notifications_locked(struct mesa_a9 *mesa,
					       bool fetch_background)
{
	struct apple_sep_a9_notification notification;
	u8 *background = NULL;
	size_t out_len;
	u32 status;
	unsigned int drained = 0;
	int ret;

	while (drained++ < 64) {
		ret = apple_sep_a9_sbio_next_notification(&notification,
							  MESA_A9_NOTIFY_TAGS);
		if (ret == -EAGAIN) {
			ret = 0;
			break;
		}
		if (ret)
			break;

		mesa->match_notifications++;
		switch (notification.tag) {
		case APPLE_SEP_A9_NOTIFY_DEVICE_LIST:
			/* Validated by the queue. No response or identity change. */
			dev_info(mesa->dev, "biometric device list announced during startup\n");
			break;
		case 1:
			mesa->lockstate_pushes++;
			mesa->lockstate_last_user = notification.data;
			mesa->lockstate_last_value = notification.value;
			mesa_a9_log_lock_state(mesa->dev, notification.data,
					       notification.value);
			break;
		case 2:
			break;
		case 3:
			if (!fetch_background)
				break;
			if (!background) {
				background = kvzalloc(MESA_A9_BACKGROUND_RESULT_LEN,
						       GFP_KERNEL);
				if (!background) {
					ret = -ENOMEM;
					goto done;
				}
			}
			out_len = 0;
			status = 0;
			ret = mesa_a9_sbio_xfer(0x21, NULL, 0, background,
						MESA_A9_BACKGROUND_RESULT_LEN,
						&out_len, &status);
			if (ret || out_len != MESA_A9_BACKGROUND_RESULT_LEN) {
				if (!ret)
					ret = -EPROTO;
				mesa->relay_failed_cmd = 0x21;
				mesa->relay_sep_status = status;
				goto done;
			}
			mesa->match_background_fetches++;
			memzero_explicit(background,
					 MESA_A9_BACKGROUND_RESULT_LEN);
			break;
		default:
			ret = -EPROTO;
			goto done;
		}
	}
	if (drained > 64)
		ret = -EOVERFLOW;
done:
	if (background)
		memzero_explicit(background, MESA_A9_BACKGROUND_RESULT_LEN);
	kvfree(background);
	memzero_explicit(&notification, sizeof(notification));
	return ret;
}

/* Complete Apple's normal-match result path after a successful 0x07 reply. */
static int mesa_a9_match_result_locked(struct mesa_a9 *mesa,
				       const struct mesa_a9_image_result *image)
{
	u8 operation_state[MESA_A9_OPERATION_STATE_LEN] = { };
	u8 *match = NULL;
	size_t out_len = 0;
	u32 status = 0;
	int ret = 0;

	mesa->match_processing_error = image->error_raw;
	mesa->match_assessment = image->assessment;
	mesa->match_feedback = image->feedback;
	mesa->match_purpose = image->purpose;
	mesa->match_image_eligible = image->image_for_match;
	mesa->match_dirt_on_sensor = image->dirt_on_sensor;

	/* Apple does not fabricate a 0x09 result for an ineligible image. */
	if (!image->image_for_match)
		goto notifications;

	match = kvzalloc(MESA_A9_MATCH_RESULT_LEN, GFP_KERNEL);
	if (!match)
		return -ENOMEM;
	ret = mesa_a9_sbio_xfer(0x09, NULL, 0, match,
				MESA_A9_MATCH_RESULT_LEN, &out_len, &status);
	if (ret || out_len != MESA_A9_MATCH_RESULT_LEN) {
		if (!ret)
			ret = -EPROTO;
		mesa->relay_failed_cmd = 0x09;
		goto done;
	}
	mesa->match_result_fetched = true;
	/* Apple treats -1 in the first result word as no matched identity. */
	mesa->match_identity_found = get_unaligned_le32(match) != U32_MAX;
	dev_info(&mesa->spi->dev, "match: identity %s, provisional=%u\n",
		 mesa->match_identity_found ? "found" : "not found", match[0x14]);
	if (mesa->match_identity_found)
		memcpy(mesa->match_identity, match, sizeof(mesa->match_identity));

	out_len = 0;
	status = 0;
	/* The iOS trace has 0x1f after only some matches: best effort. */
	if (!mesa_a9_sbio_xfer(0x1f, NULL, 0, operation_state,
			       MESA_A9_OPERATION_STATE_LEN, &out_len, &status) &&
	    out_len == MESA_A9_OPERATION_STATE_LEN)
		mesa->match_operation_state = get_unaligned_le16(operation_state);
	status = 0;

notifications:
	/* 0x22 closes the per-frame bracket opened by 0x23. */
	out_len = 0;
	ret = mesa_a9_sbio_xfer(0x22, NULL, 0, NULL, 0, &out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x22;
		goto done;
	}
	/* Let the SEP poller file any notification causally emitted by this frame. */
	msleep(MESA_A9_NOTIFY_SETTLE_MS);
	ret = mesa_a9_drain_notifications_locked(mesa, true);
done:
	mesa->relay_sep_status = status;
	if (match)
		memzero_explicit(match, MESA_A9_MATCH_RESULT_LEN);
	kvfree(match);
	memzero_explicit(operation_state, sizeof(operation_state));
	return ret;
}

/*
 * One enrolment touch, after 0x07: an image the SEP accepts for enrolment is
 * followed by 0x08, whose 3224-byte reply says whether the template is
 * complete; 0x22 always closes the frame bracket.
 */
#define MESA_A9_ENROLL_RESULT_LEN	3224

static int mesa_a9_enroll_result_locked(struct mesa_a9 *mesa,
					const struct mesa_a9_image_result *image)
{
	size_t out_len = 0, close_len = 0;
	u32 status = 0, close_status = 0;
	u8 *reply = NULL;
	int ret = 0, close_ret;

	mesa->enroll_image_eligible = image->image_for_enroll;
	mesa->enroll_image_error = image->error_raw;
	if (image->image_for_enroll) {
		reply = kvzalloc(MESA_A9_ENROLL_RESULT_LEN, GFP_KERNEL);
		if (!reply)
			return -ENOMEM;
		ret = mesa_a9_sbio_xfer(0x08, NULL, 0, reply,
					MESA_A9_ENROLL_RESULT_LEN, &out_len,
					&status);
		if (!ret && out_len != MESA_A9_ENROLL_RESULT_LEN)
			ret = -EPROTO;
		if (ret) {
			mesa->enroll_failed_cmd = 0x08;
			mesa->enroll_sep_status = status;
		} else {
			mesa->enroll_step_status = get_unaligned_le16(reply + 2);
			mesa->enroll_progress = get_unaligned_le16(reply + 4);
			mesa->enroll_stored = get_unaligned_le32(reply + 0xbfe);
			mesa->enroll_complete =
				get_unaligned_le16(reply) == 1 &&
				mesa->enroll_stored == 1;
			if (mesa->enroll_complete)
				memcpy(mesa->enroll_identity, reply + 0xc02,
				       sizeof(mesa->enroll_identity));
		}
		memzero_explicit(reply, MESA_A9_ENROLL_RESULT_LEN);
		kvfree(reply);
	}
	close_ret = mesa_a9_sbio_xfer(0x22, NULL, 0, NULL, 0, &close_len,
				      &close_status);
	if (!ret && close_ret) {
		ret = close_ret;
		mesa->enroll_failed_cmd = 0x22;
		mesa->enroll_sep_status = close_status;
	}
	return ret;
}

static __maybe_unused int mesa_a9_match_cancel_locked(struct mesa_a9 *mesa)
{
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	ret = mesa_a9_sbio_xfer(0x0b, NULL, 0, NULL, 0, &out_len, &status);
	if (ret) {
		mesa->relay_complete = false;
		mesa->relay_failed_cmd = 0x0b;
		mesa->relay_sep_status = status;
		mesa->relay_result = ret;
	}
	return ret;
}

static void mesa_bio_changed(struct mesa_a9_bio *bio)
{
	lockdep_assert_held(&bio->lock);
	bio->generation++;
	WRITE_ONCE(bio->news, true);
	wake_up_interruptible(bio->wq);
}

static void mesa_bio_capture_ready(struct mesa_a9_bio *bio, bool enrol)
{
	mutex_lock(&bio->lock);
	if (!bio->cancel) {
		if (enrol)
			bio->enrol.guidance = SEP_BIO_GUIDANCE_PLACE;
		else
			bio->verify.guidance = SEP_BIO_GUIDANCE_PLACE;
		mesa_bio_changed(bio);
	}
	mutex_unlock(&bio->lock);
}

/* mode: 0 = frame only, 1 = match touch, 2 = enrolment touch. */
static int mesa_a9_capture_once_locked(struct mesa_a9 *mesa, int mode,
				       bool first)
{
	bool relay = mode != 0;
	struct mesa_a9_status st = { };
	struct mesa_a9_image_result image_result = { };
	size_t frame_len = mesa->variant->frame_len;
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b };
	u8 *frame = NULL, *zeros = NULL;
	unsigned int max_polls, polls, poll_ms, logged = 0;
	unsigned int seen_state = ~0U, seen_status = ~0U, seen_flags9 = ~0U;
	unsigned int seen_flags11 = ~0U, seen_context = ~0U;
	bool started = false;
	int pause_ret, relay_ret = 0, ret;
	int irqs;
	unsigned int rearms = 0;
	unsigned long lift_deadline = 0, clear_since = 0;
	bool need_lift = false, stale = false, prompted = false;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (!mesa->patch_loaded)
		return -EHOSTDOWN;
	if (mesa->capture_attempted && !relay)
		return -EALREADY;

	mesa->capture_attempted = true;
	mesa->capture_result = -EINPROGRESS;
	mesa->capture_complete = false;
	mesa->capture_len = 0;
	mesa->capture_polls = 0;
	if (relay) {
		/* Catch up every already-recorded service event before this op. */
		ret = mesa_a9_drain_notifications_locked(mesa, true);
		if (ret)
			goto done;
		/*
		 * No MatchMode (0x25) here: sepOS matches in its idle mode and
		 * 0x25 only attaches a credential or token to the next match.
		 */
		mesa->relay_attempted = true;
		mesa->relay_complete = false;
		mesa->relay_result = -EINPROGRESS;
		mesa->relay_failed_cmd = 0;
		mesa->relay_sep_status = 0;
		mesa->match_result_fetched = false;
		mesa->match_identity_found = false;
	}

	ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
				 sizeof(mesa_a9_capture_start_tx));
	if (ret)
		goto done;
	started = true;

	poll_ms = clamp(capture_poll_ms, 1U, 2000U);
	max_polls = DIV_ROUND_UP(clamp(capture_wait_ms, 100U, 600000U), poll_ms);
	/*
	 * One press, one verdict.  For 3 s after a frame that a verify consumed, the next verify takes a
	 * frame only once the sensor has shown no finger (state 0x11, flags11 bit 1 clear) for 400 ms;
	 * frames of the same resting finger are read and dropped.  Seen on 2026-11-30: one press
	 * satisfied two fprintd-verify runs 250 ms apart.
	 */
	if (mode == 1 && mesa->bio.capturing && mesa->last_match_frame) {
		lift_deadline = mesa->last_match_frame + 3 * HZ;
		need_lift = time_before(jiffies, lift_deadline);
	}
	for (polls = 0; mesa->bio.capturing || polls < max_polls; polls++) {
		if (mesa->bio.capturing && READ_ONCE(mesa->bio.cancel)) {
			ret = -ECANCELED;
			goto pause;
		}
		ret = mesa_a9_status_once_locked(mesa, &st);
		mesa->capture_polls++;
		if (ret)
			goto pause;
		/* Status bytes are not secret: log each change (bounded). */
		if ((st.state != seen_state || st.status != seen_status ||
		     st.flags9 != seen_flags9 || st.flags11 != seen_flags11 ||
		     st.context != seen_context) && logged < 32) {
			dev_info(&mesa->spi->dev,
				 "capture: poll %u state=%#x status=%#x flags9=%#x flags11=%#x context=%u irqs=%d\n",
				 polls, st.state, st.status, st.flags9,
				 st.flags11, st.context,
				 atomic_read(&mesa->irq_count));
			seen_state = st.state;
			seen_status = st.status;
			seen_flags9 = st.flags9;
			seen_flags11 = st.flags11;
			seen_context = st.context;
			logged++;
		}
		/*
		 * State 0 = idle: the sensor dropped a scan (state 0x11, error 5: the finger left) and ended
		 * the capture.  Apple re-arms; so do we.  Seen on a j71t during enrolment, after touch 3.
		 */
		if (polls && st.state == 0 && !(st.flags11 & 0x70) &&
		    (mesa->bio.capturing || rearms < 200)) {
			rearms++;
			ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
						 sizeof(mesa_a9_capture_start_tx));
			if (ret)
				goto pause;
			if (!mesa->bio.capturing || rearms <= 32)
				dev_info(&mesa->spi->dev, "capture: idle, re-armed (%u)\n", rearms);
		}
		if (need_lift) {
			if (time_after(jiffies, lift_deadline)) {
				need_lift = false;
			} else if (st.state == 0x11 && !(st.flags11 & 0x2)) {
				if (!clear_since)
					clear_since = jiffies | 1;
				else if (time_after(jiffies, clear_since + msecs_to_jiffies(400)))
					need_lift = false;
			} else {
				clear_since = 0;
			}
		}
		if (st.state == 7) {
			if (mesa->variant->fallback_len && st.context <= SZ_64K &&
			    st.context >= mesa->variant->fallback_len)
				frame_len = st.context >= mesa->variant->frame_len ?
					mesa->variant->frame_len : mesa->variant->fallback_len;
			else if (st.context != frame_len) {
				ret = -EPROTO;
				goto pause;
			}
			put_unaligned_le32(frame_len, read_cmd + 7);
			/*
			 * A frame that is ready on the very first status read of an operation was taken
			 * before the operation started (the sensor stays armed between operations, and
			 * the Home button gets pressed).  It is not this operation's touch: drop it.  A
			 * finger that is resting on the sensor produces a new frame right after.  Seen
			 * on 2026-12-01: an enrolment counted touch 1 before the owner touched.
			 */
			stale = first && !polls && mesa->bio.capturing;
			if (need_lift || stale) {
				u8 *drop = kvzalloc(2 * frame_len, GFP_KERNEL);

				if (!drop) {
					ret = -ENOMEM;
					goto pause;
				}
				ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
				if (!ret)
					ret = mesa_a9_spi_locked(mesa, drop, drop + frame_len,
								 frame_len);
				memzero_explicit(drop, 2 * frame_len);
				kvfree(drop);
				if (!ret)
					ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
								 sizeof(mesa_a9_capture_start_tx));
				if (ret)
					goto pause;
				dev_info(&mesa->spi->dev, "capture: %s, frame dropped\n",
					 stale ? "frame from before the operation" : "resting finger");
				clear_since = 0;
				goto wait;
			}
			break;
		}
		/*
		 * Apple reads the status when the sensor interrupts.  Wake on the interrupt when there is
		 * one; the poll interval stays as the fallback until the interrupt is proven on hardware.
		 */
wait:
		/* Each touch needs a fresh wait with the sensor clear. */
		if (relay && mesa->bio.capturing && !prompted && !need_lift &&
		    st.state == 0x11 && !(st.flags11 & 0x2)) {
			mesa_bio_capture_ready(&mesa->bio, mode == 2);
			prompted = true;
		}
		irqs = atomic_read(&mesa->irq_count);
		wait_event_timeout(mesa->irq_wait,
				   atomic_read(&mesa->irq_count) != irqs ||
				   (mesa->bio.capturing && READ_ONCE(mesa->bio.cancel)),
				   msecs_to_jiffies(poll_ms));
	}
	if (!mesa->bio.capturing && polls == max_polls) {
		ret = -ETIMEDOUT;
		goto pause;
	}

	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret)
		goto pause;

	frame = kvzalloc(frame_len, GFP_KERNEL);
	zeros = kvzalloc(frame_len, GFP_KERNEL);
	if (!frame || !zeros) {
		ret = -ENOMEM;
		goto pause;
	}
	ret = mesa_a9_spi_locked(mesa, zeros, frame, frame_len);
	if (ret)
		goto pause;

	if (frame_len == mesa->variant->frame_len && mesa->variant->subarray_len) {
		size_t n = mesa->variant->subarray_len, off;

		for (off = 0; off < frame_len; off += n) {
			if (get_unaligned_le32(frame + off + 3) != n ||
			    get_unaligned_le16(frame + off + n - 2) != mesa_a9_crc16(frame + off, n - 2))
				dev_warn_ratelimited(mesa->dev, "capture subarray %zu failed length/CRC check\n",
						     off / n);
		}
	}
	mesa->capture_complete = true;
	mesa->capture_len = frame_len;
	if (mode == 1 && mesa->bio.capturing)
		mesa->last_match_frame = jiffies | 1;
	if (relay && frame_len != mesa->variant->frame_len) {
		dev_warn(mesa->dev, "8-bit capture (%zu bytes) cannot be relayed\n", frame_len);
		ret = -EMSGSIZE;
		goto pause;
	}
	if (relay) {
		relay_ret = mesa_a9_relay_frame_locked(mesa, frame,
						 &image_result, mode == 2,
						 first);
		if (!relay_ret)
			relay_ret = mode == 2 ?
				mesa_a9_enroll_result_locked(mesa,
							     &image_result) :
				mesa_a9_match_result_locked(mesa,
							    &image_result);
		mesa->relay_result = relay_ret;
		mesa->relay_complete = !relay_ret;
		if (relay_ret)
			ret = relay_ret;
	}

pause:
	pause_ret = started ?
		mesa_a9_spi_locked(mesa, mesa_a9_capture_pause_tx, NULL,
				   sizeof(mesa_a9_capture_pause_tx)) : 0;
	if (!ret && pause_ret)
		ret = pause_ret;
done:
	if (frame)
		memzero_explicit(frame, frame_len);
	if (zeros)
		memzero_explicit(zeros, frame_len);
	kvfree(frame);
	kvfree(zeros);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	mesa->capture_result = ret;
	memzero_explicit(&image_result, sizeof(image_result));
	return ret;
}

static int mesa_a9_copy_command(const char __user *ubuf, size_t count,
				char *buf, size_t size)
{
	if (!count || count >= size || copy_from_user(buf, ubuf, count))
		return -EINVAL;
	buf[count] = '\0';
	return 0;
}

static ssize_t mesa_a9_patch_apply_write(struct file *file,
					 const char __user *ubuf,
					 size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char cmd[16];
	int ret;

	ret = mesa_a9_copy_command(ubuf, count, cmd, sizeof(cmd));
	if (ret)
		return ret;
	if (strcmp(strim(cmd), "apply") && strcmp(strim(cmd), "1"))
		return -EINVAL;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_apply_patch_locked(mesa);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}

static ssize_t mesa_a9_calibration_write(struct file *file,
					 const char __user *ubuf,
					 size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	size_t end;
	int ret;

	if (!count)
		return 0;
	if (*ppos < 0 || check_add_overflow((size_t)*ppos, count, &end) ||
	    end > MESA_A9_CALIBRATION_MAX)
		return -EMSGSIZE;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_guard(mesa, false);
	if (ret)
		goto out;
	if (mesa->powered || mesa->session_attempted ||
	    mesa->calibration_attempted) {
		ret = -EBUSY;
		goto out;
	}
	if (!*ppos) {
		mesa_a9_calibration_clear_locked(mesa);
		mesa->calibration_buf = kvzalloc(MESA_A9_CALIBRATION_MAX,
						       GFP_KERNEL);
		if (!mesa->calibration_buf) {
			ret = -ENOMEM;
			goto out;
		}
	}
	if (!mesa->calibration_buf) {
		ret = -EINVAL;
		goto out;
	}
	if (copy_from_user(mesa->calibration_buf + *ppos, ubuf, count)) {
		ret = -EFAULT;
		goto out;
	}
	*ppos = end;
	mesa->calibration_len = max(mesa->calibration_len, end);
	ret = count;
out:
	mutex_unlock(&mesa->lock);
	return ret;
}

static ssize_t mesa_a9_prepare_write(struct file *file,
				     const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char cmd[16];
	int ret;

	ret = mesa_a9_copy_command(ubuf, count, cmd, sizeof(cmd));
	if (ret)
		return ret;
	if (strcmp(strim(cmd), "run") && strcmp(strim(cmd), "1") &&
	    strcmp(strim(cmd), "session"))
		return -EINVAL;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_prepare_session_locked(mesa, !strcmp(strim(cmd), "session"));
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}

static ssize_t mesa_a9_capture_write(struct file *file,
				     const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char cmd[16];
	int ret;

	ret = mesa_a9_copy_command(ubuf, count, cmd, sizeof(cmd));
	if (ret)
		return ret;
	if (strcmp(strim(cmd), "once") && strcmp(strim(cmd), "1"))
		return -EINVAL;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_capture_once_locked(mesa, 0, true);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}

/*
 * A zero Linux count says nothing about identities held by the service.
 * Never initialise a potentially shared store on that evidence. A complete
 * restore only permits a request. The service still authorises enrolment.
 */
static bool mesa_bio_missing_store(struct mesa_a9 *mesa)
{
	return mesa->variant->requires_restored_store &&
	       (!mesa->bio.global_loaded || !mesa->bio.user_loaded ||
		READ_ONCE(mesa->bio.restoring));
}

static bool mesa_t7000_needs_consent(const struct mesa_a9 *mesa)
{
	return mesa->variant->catacomb == MESA_CATACOMB_T7000 &&
	       !apple_sep_a9_no_ios_consented();
}

static bool mesa_bio_enrol_blocked(struct mesa_a9 *mesa)
{
	if (mesa_t7000_needs_consent(mesa))
		return true;
	return mesa_bio_missing_store(mesa) &&
	       !READ_ONCE(mesa->enroll_fresh_allowed);
}

/*
 * echo N > enroll: first enrolment for user 501, at most N touches (1..60).
 * NoCatacomb 0x2d may clear an existing store. Do not issue it on a
 * platform that needs a restored context. EnrollMode 0x03 uses the
 * auth-token form with a zero-length token (empty-passcode keybag),
 * then one capture per touch until
 * the 0x08 reply reports a stored identity.  Lift the finger between touches.
 */
static void mesa_bio_touch(struct mesa_a9 *mesa)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	unsigned int progress = min_t(unsigned int, mesa->enroll_progress, 255);
	bool accepted = mesa->enroll_image_eligible && !mesa->enroll_step_status;

	mutex_lock(&bio->lock);
	bio->enrol.status = accepted ? 0 : MESA_A9_STATUS_RETRY;
	if (accepted) {
		bio->enrol.state = SEP_BIO_STATE_PROGRESS;
		bio->enrol.stage = max(bio->enrol.stage,
				      progress * (MESA_A9_BIO_STAGES - 1) / 255);
		bio->enrol.progress_percent = progress * 100 / 255;
	}
	bio->enrol.guidance = accepted ? SEP_BIO_GUIDANCE_LIFT_AND_MOVE :
					SEP_BIO_GUIDANCE_NONE;
	mesa_bio_changed(bio);
	mutex_unlock(&bio->lock);
	/* The next capture signals PLACE only after its own successful poll. */
	wait_event_timeout(mesa->irq_wait, READ_ONCE(bio->cancel), msecs_to_jiffies(900));
}

/* Also reset diagnostics for work cancelled before the hardware call. */
static void mesa_a9_reset_enroll_report(struct mesa_a9 *mesa)
{
	lockdep_assert_held(&mesa->lock);
	mesa->enroll_attempted = false;
	mesa->enroll_complete = false;
	mesa->enroll_touches = 0;
	mesa->enroll_failed_cmd = 0;
	mesa->enroll_sep_status = 0;
	mesa->enroll_step_status = 0;
	mesa->enroll_progress = 0;
	mesa->enroll_stored = 0;
	mesa->relay_failed_cmd = 0;
	mesa->relay_sep_status = 0;
}

static int mesa_a9_enroll_locked(struct mesa_a9 *mesa, unsigned int touches)
{
	static const u8 no_catacomb[4] = { 0xff, 0xff, 0xff, 0xff };
	u8 record[MESA_A9_MATCH_MODE_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	unsigned int i, idle = 0;
	int ret;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (!mesa->patch_loaded)
		return -EHOSTDOWN;

	mesa->enroll_attempted = true;
	if (mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}
	if (mesa_bio_missing_store(mesa)) {
		if (!READ_ONCE(mesa->enroll_fresh_allowed)) {
			ret = -ENODATA;
			goto out;
		}
		dev_warn(mesa->dev,
			 "enroll: fresh-provisioning opt-in active on a missing/unrestored store\n");
	}
	ret = mesa_a9_drain_notifications_locked(mesa, true);
	if (ret)
		goto out;
	if (!mesa->enroll_no_catacomb_sent && !mesa->bio.global_loaded &&
	    !mesa->bio.user_loaded && !mesa->bio.ids.count) {
		ret = mesa_a9_sbio_xfer(0x2d, no_catacomb, sizeof(no_catacomb),
					NULL, 0, &out_len, &status);
		if (ret) {
			mesa->enroll_failed_cmd = 0x2d;
			mesa->enroll_sep_status = status;
			goto out;
		}
		mesa->enroll_no_catacomb_sent = true;
	}
	put_unaligned_le32(MESA_A9_USER_ID, record + 4);
	put_unaligned_le32(1, record + 8);	/* auth-token form, length 0 */
	out_len = 0;
	status = 0;
	ret = mesa_a9_sbio_xfer(0x03, record, sizeof(record), NULL, 0,
				&out_len, &status);
	if (ret) {
		mesa->enroll_failed_cmd = 0x03;
		mesa->enroll_sep_status = status;
		goto out;
	}

	for (i = 0; (mesa->bio.capturing || i < touches) && !mesa->enroll_complete; ) {
		/* Count a frame even if its relay fails, never a failed wait. */
		mesa->capture_complete = false;
		ret = mesa_a9_capture_once_locked(mesa, 2, i == 0);
		/* A wait without a finger is not a touch; two in a row end the enrolment. */
		if (!mesa->bio.capturing && ret == -ETIMEDOUT && ++idle < 2)
			continue;
		if (ret != -ETIMEDOUT)
			idle = 0;
		if (mesa->capture_complete)
			mesa->enroll_touches++;
		i++;
		dev_info(&mesa->spi->dev,
			 "enroll: attempt %u ret=%d eligible=%u image_error=%d step=%#x progress=%u stored=%u complete=%u failed_cmd=%#x relay_cmd=%#x sep_status=%#x\n",
			 i, ret, mesa->enroll_image_eligible,
			 mesa->enroll_image_error, mesa->enroll_step_status,
			 mesa->enroll_progress, mesa->enroll_stored,
			 mesa->enroll_complete, mesa->enroll_failed_cmd,
			 mesa->relay_failed_cmd, mesa->relay_sep_status);
		if (ret)
			break;
		/* Time to lift the finger before the next capture is started. */
		if (!mesa->enroll_complete) {
			if (mesa->bio.capturing)
				mesa_bio_touch(mesa);
			else
				msleep(900);
		}
	}
	/* Exhausting the debugfs touch budget is not a completed enrolment. */
	if (!ret && !mesa->enroll_complete)
		ret = -ENODATA;
	if (ret && !mesa->enroll_complete) {
		int abort_ret;

		/* 0x05 leaves EnrollMode even when no frame was ready. */
		abort_ret = mesa_a9_sbio_xfer(0x05, NULL, 0, NULL, 0, &out_len, &status);
		if (abort_ret) {
			WRITE_ONCE(mesa->bio.needs_recovery, true);
			dev_warn(mesa->dev, "enrol abort failed: %d SEP %#x\n", abort_ret, status);
		}
	}
out:
	mesa->enroll_result = ret;
	dev_info(&mesa->spi->dev,
		 "enroll: done ret=%d touches=%u complete=%u failed_cmd=%#x sep_status=%#x\n",
		 ret, mesa->enroll_touches, mesa->enroll_complete,
		 mesa->enroll_failed_cmd, mesa->enroll_sep_status);
	return ret;
}

static int mesa_bio_find(const struct sep_bio_a9_identities *ids, const u8 *uuid)
{
	unsigned int i;

	for (i = 0; i < ids->count; i++)
		if (!memcmp(ids->id[i].uuid, uuid, SEP_BIO_UUID_LEN))
			return i;
	return -ENOENT;
}

static void mesa_bio_info(void *priv, struct sep_bio_info *out)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;

	mutex_lock(&bio->lock);
	out->sensor_present = !mesa_bio_check_ready(mesa);
	/* The local index cannot attest to a live SEP identity count. */
	out->enrolled = bio->ids.count;
	/* Capacity is usable slots in this context, not a hardware count. */
	out->capacity = mesa_bio_enrol_blocked(mesa) ? 0 : SEP_BIO_A9_CAPACITY;
	out->enroll_stages = MESA_A9_BIO_STAGES;
	mutex_unlock(&bio->lock);
}

static void mesa_bio_list(void *priv, struct sep_bio_list *out)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;

	mutex_lock(&bio->lock);
	out->count = bio->ids.count;
	memcpy(out->id, bio->ids.id, out->count * sizeof(out->id[0]));
	mutex_unlock(&bio->lock);
}

static void mesa_bio_clear_op(struct mesa_a9_bio *bio)
{
	memset(&bio->enrol, 0, sizeof(bio->enrol));
	memzero_explicit(&bio->verify, sizeof(bio->verify));
	memzero_explicit(bio->nonce, sizeof(bio->nonce));
	memzero_explicit(bio->token_nonce, sizeof(bio->token_nonce));
	memset(bio->token_identity, 0, sizeof(bio->token_identity));
	memset(bio->label, 0, sizeof(bio->label));
	WRITE_ONCE(bio->news, false);
}

static int mesa_bio_start(struct mesa_a9 *mesa, const u8 *label, const u8 *nonce)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	int ret = 0;

	bool fresh_enrol = label && READ_ONCE(mesa->enroll_fresh_allowed) &&
			   !(bio->global_loaded && bio->user_loaded);

	mutex_lock(&bio->lock);
	if (bio->active || (bio->restoring && !fresh_enrol) || bio->testing)
		ret = -EBUSY;
	else
		ret = mesa_bio_check_ready(mesa);
	if (!ret && label && mesa_t7000_needs_consent(mesa))
		ret = -EPERM;
	if (!ret && label && mesa_bio_missing_store(mesa)) {
		if (!READ_ONCE(mesa->enroll_fresh_allowed)) {
			ret = -ENODATA;
		} else {
			dev_warn(mesa->dev,
				 "bio start: fresh-provisioning opt-in active on a missing/unrestored store\n");
		}
	}
	if (!ret && label && bio->ids.count >= SEP_BIO_A9_CAPACITY)
		ret = -ENOSPC;
	if (ret)
		goto out;
	mesa_bio_clear_op(bio);
	WRITE_ONCE(bio->cancel, false);
	if (label) {
		memcpy(bio->label, label, sizeof(bio->label));
		bio->enrol.state = SEP_BIO_STATE_PENDING;
		bio->enrol.stages_total = MESA_A9_BIO_STAGES;
		bio->enrol.guidance = SEP_BIO_GUIDANCE_NONE;
	} else if (!bio->ids.count) {
		bio->verify.state = SEP_BIO_STATE_DONE;
		bio->verify.result = SEP_BIO_NO_MATCH;
		mesa_bio_changed(bio);
		goto out;
	} else {
		memcpy(bio->nonce, nonce, sizeof(bio->nonce));
		bio->verify.state = SEP_BIO_STATE_PENDING;
		bio->verify.guidance = SEP_BIO_GUIDANCE_NONE;
	}
	WRITE_ONCE(bio->active, true);
	mesa_bio_changed(bio);
	queue_work(bio->queue, &bio->work);
out:
	mutex_unlock(&bio->lock);
	return ret;
}

static int mesa_bio_enrol(void *priv, const struct sep_bio_enrol_start *req)
{
	return mesa_bio_start(priv, req->label, NULL);
}

static int mesa_bio_verify(void *priv, const struct sep_bio_verify_start *req)
{
	return mesa_bio_start(priv, NULL, req->nonce);
}

/* Only an explicit negative result counts as a non-match. */
static int mesa_bio_check_match(struct mesa_a9 *mesa)
{
	const u8 *uuid = mesa->match_identity + sizeof(__le32);

	if (!mesa->match_result_fetched)
		return -ENODATA;
	if (mesa->match_identity_found &&
	    (get_unaligned_le32(mesa->match_identity) != MESA_A9_USER_ID ||
	     mesa_bio_find(&mesa->bio.ids, uuid) < 0))
		return -EPROTO;
	return 0;
}

static int mesa_bio_match(struct mesa_a9 *mesa)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	struct sep_bio_verify_poll *v = &bio->verify;
	const u8 *uuid = mesa->match_identity + sizeof(__le32);
	int ret;

	ret = mesa_bio_check_match(mesa);
	if (ret) {
		if (ret == -ENODATA)
			v->status = MESA_A9_STATUS_RETRY;
		return ret;
	}
	if (!mesa->match_identity_found) {
		v->result = SEP_BIO_NO_MATCH;
		return 0;
	}
	ret = get_random_bytes_wait(v->token, sizeof(v->token));
	if (ret || !memchr_inv(v->token, 0, sizeof(v->token))) {
		memzero_explicit(v->token, sizeof(v->token));
		return ret ?: -EIO;
	}
	memcpy(v->uuid, uuid, sizeof(v->uuid));
	memcpy(bio->token_nonce, bio->nonce, sizeof(bio->nonce));
	memcpy(bio->token_identity, uuid, sizeof(bio->token_identity));
	bio->minted_mono = ktime_get_ns();
	bio->minted_boot = ktime_get_boottime_ns();
	v->deadline_ns = bio->minted_mono + 10ULL * NSEC_PER_SEC;
	v->result = SEP_BIO_MATCH;
	return 0;
}

static int mesa_bio_record(struct mesa_a9 *mesa, const u8 *label)
{
	struct sep_bio_a9_identities *ids = &mesa->bio.ids;
	const u8 *uuid = mesa->enroll_identity + sizeof(__le32);
	int i;

	if (get_unaligned_le32(mesa->enroll_identity) != MESA_A9_USER_ID ||
	    !memchr_inv(uuid, 0, SEP_BIO_UUID_LEN))
		return -EPROTO;
	/* A new enrolment must not relabel an existing finger. */
	if (mesa_bio_find(ids, uuid) >= 0)
		return -EEXIST;
	if (ids->count >= SEP_BIO_A9_CAPACITY)
		return -ENOSPC;
	i = ids->count++;
	memcpy(ids->id[i].uuid, uuid, SEP_BIO_UUID_LEN);
	if (label)
		memcpy(ids->id[i].label, label, SEP_BIO_LABEL_LEN);
	return 0;
}

static void mesa_bio_work(struct work_struct *work)
{
	struct mesa_a9_bio *bio = container_of(work, struct mesa_a9_bio, work);
	struct mesa_a9 *mesa = container_of(bio, struct mesa_a9, bio);
	bool enrol, stored = false, dirty = false;
	int ret;

	mutex_lock(&mesa->lock);
	enrol = bio->enrol.state != SEP_BIO_STATE_IDLE;
	if (enrol)
		mesa_a9_reset_enroll_report(mesa);
	else
		mesa->relay_sep_status = 0;
	bio->capturing = true;
	if (READ_ONCE(bio->cancel))
		ret = -ECANCELED;
	else if (!mesa_bio_present(mesa))
		ret = -ENODEV;
	else if (bio->restoring &&
		 !(enrol && READ_ONCE(mesa->enroll_fresh_allowed) &&
		   !(bio->global_loaded && bio->user_loaded)))
		ret = -EBUSY;
	else if (enrol && bio->ids.count >= SEP_BIO_A9_CAPACITY)
		ret = -ENOSPC;
	else if (enrol) {
		ret = mesa_a9_enroll_locked(mesa, 0);
		stored = mesa->enroll_complete;
	} else {
		ret = mesa_a9_capture_once_locked(mesa, 1, true);
		if (READ_ONCE(bio->cancel) && mesa_a9_match_cancel_locked(mesa))
			WRITE_ONCE(bio->needs_recovery, true);
	}
	bio->capturing = false;
	mutex_lock(&bio->lock);
	if (enrol) {
		if (stored) {
			/* 0x08 may have stored the template even if a late cancel or close raced. */
			int record_ret = mesa_bio_record(mesa, bio->label);

			if (!record_ret) {
				memcpy(bio->enrol.uuid,
				       mesa->enroll_identity + sizeof(__le32),
				       sizeof(bio->enrol.uuid));
				bio->restoring = false;
				dirty = true;
			} else {
				WRITE_ONCE(bio->needs_recovery, true);
			}
			ret = ret ?: record_ret;
		} else if (READ_ONCE(bio->cancel)) {
			ret = -ECANCELED;
		} else if (!ret) {
			ret = -EPROTO;
		}
		mesa->enroll_result = ret;
		memzero_explicit(mesa->enroll_identity, sizeof(mesa->enroll_identity));
		bio->enrol.guidance = SEP_BIO_GUIDANCE_NONE;
		bio->enrol.status = 0;
		if (ret) {
			bio->enrol.state = SEP_BIO_STATE_FAILED;
			if (!READ_ONCE(bio->cancel))
				bio->enrol.status = mesa->enroll_sep_status ?: mesa->relay_sep_status ?: 2;
		} else {
			bio->enrol.state = SEP_BIO_STATE_DONE;
			bio->enrol.stage = MESA_A9_BIO_STAGES;
			bio->enrol.progress_percent = 100;
		}
	} else {
		if (READ_ONCE(bio->cancel))
			ret = -ECANCELED;
		if (!ret)
			ret = mesa_bio_match(mesa);
		bio->verify.guidance = SEP_BIO_GUIDANCE_NONE;
		bio->verify.state = ret ? SEP_BIO_STATE_FAILED : SEP_BIO_STATE_DONE;
		if (ret) {
			bio->verify.result = SEP_BIO_NOT_COMPARED;
			if (!bio->verify.status && ret != -ECANCELED)
				bio->verify.status = mesa->relay_sep_status ?: 2;
		}
	}
	WRITE_ONCE(bio->active, false);
	mesa_bio_changed(bio);
	mutex_unlock(&bio->lock);
	mutex_unlock(&mesa->lock);
	if (dirty)
		apple_sep_a9_bio_dirty();
}

static void mesa_bio_cancel(void *priv, bool closing)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;

	mutex_lock(&bio->lock);
	if (bio->active)
		WRITE_ONCE(bio->cancel, true);
	mutex_unlock(&bio->lock);
	wake_up(&mesa->irq_wait);
	flush_work(&bio->work);
	if (closing) {
		mutex_lock(&bio->lock);
		mesa_bio_clear_op(bio);
		mutex_unlock(&bio->lock);
	}
}

static bool mesa_bio_token_valid(struct mesa_a9_bio *bio)
{
	u64 mono = ktime_get_ns();
	u64 elapsed = ktime_get_boottime_ns() - bio->minted_boot;

	return mono <= bio->verify.deadline_ns &&
	       elapsed <= (mono - bio->minted_mono) + NSEC_PER_MSEC &&
	       !memcmp(bio->nonce, bio->token_nonce, sizeof(bio->nonce)) &&
	       !memcmp(bio->verify.uuid, bio->token_identity, sizeof(bio->token_identity));
}

static int mesa_bio_snapshot(void *priv, unsigned int cmd, void *out, u64 *generation)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;
	int ret = 0;

	mutex_lock(&bio->lock);
	*generation = bio->generation;
	if (cmd == SEP_BIO_ENROL_POLL) {
		struct sep_bio_enrol_poll *e = out;

		if (bio->verify.state)
			ret = -EBUSY;
		*e = bio->enrol;
		e->stages_total = MESA_A9_BIO_STAGES;
	} else {
		struct sep_bio_verify_poll *v = out;

		if (bio->enrol.state)
			ret = -EBUSY;
		*v = bio->verify;
		if (v->state == SEP_BIO_STATE_DONE && v->result == SEP_BIO_MATCH &&
		    !mesa_bio_token_valid(bio)) {
			v->result = SEP_BIO_NOT_COMPARED;
			memset(v->uuid, 0, sizeof(v->uuid));
			memzero_explicit(v->token, sizeof(v->token));
			v->deadline_ns = 0;
		}
	}
	mutex_unlock(&bio->lock);
	return ret;
}

static void mesa_bio_ack(void *priv, u64 generation)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;

	mutex_lock(&bio->lock);
	if (generation == bio->generation) {
		WRITE_ONCE(bio->news, false);
		if (bio->enrol.state == SEP_BIO_STATE_PROGRESS)
			bio->enrol.state = SEP_BIO_STATE_PENDING;
		if (bio->active)
			bio->enrol.status = 0;
		if (bio->verify.state == SEP_BIO_STATE_DONE &&
		    bio->verify.result == SEP_BIO_MATCH) {
			bio->verify.result = SEP_BIO_NOT_COMPARED;
			memset(bio->verify.uuid, 0, sizeof(bio->verify.uuid));
			memzero_explicit(bio->verify.token, sizeof(bio->verify.token));
			bio->verify.deadline_ns = 0;
		}
	}
	mutex_unlock(&bio->lock);
}

static bool mesa_bio_ready(void *priv)
{
	struct mesa_a9 *mesa = priv;

	return READ_ONCE(mesa->bio.news);
}

/* The misc layer serializes START with these maintenance operations. Never
 * wait behind an active capture (its hardware lock spans the finger wait).
 */
static int mesa_bio_lock_idle(struct mesa_a9 *mesa)
{
	if (!mutex_trylock(&mesa->lock))
		return -EBUSY;
	if (READ_ONCE(mesa->bio.active)) {
		mutex_unlock(&mesa->lock);
		return -EBUSY;
	}
	return 0;
}


/*
 * Remove one identity the way iOS does: SBIO 0x57 with the 20-byte identity (user id, UUID), nothing
 * before or after it.  Status 0x103 means sepOS does not hold that identity, so the local entry is
 * stale and goes as well.  The templates must be saved again afterwards; the dirty event asks for it.
 */
static int mesa_bio_remove_locked(struct mesa_a9 *mesa, unsigned int index)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	u8 identity[sizeof(__le32) + SEP_BIO_UUID_LEN];
	size_t length;
	u32 status = 0;
	int ret;

	put_unaligned_le32(MESA_A9_USER_ID, identity);
	mutex_lock(&bio->lock);
	memcpy(identity + sizeof(__le32), bio->ids.id[index].uuid, SEP_BIO_UUID_LEN);
	mutex_unlock(&bio->lock);

	ret = mesa_a9_sbio_xfer(0x57, identity, sizeof(identity), NULL, 0, &length, &status);
	dev_info(&mesa->spi->dev, "remove identity: ret=%d sep_status=%#x\n", ret, status);
	if (ret && status != 0x103)
		return ret;

	mutex_lock(&bio->lock);
	if (index < bio->ids.count) {
		memmove(&bio->ids.id[index], &bio->ids.id[index + 1],
			(bio->ids.count - index - 1) * sizeof(bio->ids.id[0]));
		bio->ids.count--;
		memset(&bio->ids.id[bio->ids.count], 0, sizeof(bio->ids.id[0]));
	}
	mutex_unlock(&bio->lock);
	return 0;
}

/* req == NULL removes every identity, one 0x57 each, as iOS does; there is no remove-all command. */
static int mesa_bio_delete(void *priv, const struct sep_bio_delete *req)
{
	struct mesa_a9 *mesa = priv;
	bool removed = false;
	int index, ret;

	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	if (mesa_t7000_needs_consent(mesa)) {
		mutex_unlock(&mesa->lock);
		return -EPERM;
	}
	if (req) {
		index = mesa_bio_find(&mesa->bio.ids, req->uuid);
		ret = index < 0 ? -ENOENT : mesa_bio_remove_locked(mesa, index);
		removed = !ret;
	} else {
		while (!ret && mesa->bio.ids.count) {
			ret = mesa_bio_remove_locked(mesa, mesa->bio.ids.count - 1);
			removed |= !ret;
		}
	}
	mutex_unlock(&mesa->lock);
	if (removed)
		apple_sep_a9_bio_dirty();
	return ret;
}

static void mesa_bio_loaded(struct mesa_a9 *mesa, bool global)
{
	mutex_lock(&mesa->bio.lock);
	if (global)
		mesa->bio.global_loaded = true;
	else
		mesa->bio.user_loaded = true;
	mesa->bio.restoring = true;
	mutex_unlock(&mesa->bio.lock);
}

/*
 * The single-user catacomb has no DSID, nonce table or commit.
 * PREPARE exports the user blob; the global export is empty. CONFIRM is
 * local. LOAD accepts the empty global or imports the user's sealed blob.
 */
static int mesa_t8010_blob(struct mesa_a9 *mesa, unsigned int cmd, u32 kind,
			   void *data, u32 *len)
{
	size_t length;
	u32 status;
	int ret;

	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (kind == SEP_BIO_A9_GLOBAL) {
			*len = 0;
			return 0;
		}
		ret = mesa_a9_sbio_xfer(0x56, NULL, 0, data, SEP_BIO_A9_BLOB_MAX,
					&length, &status);
		if (ret)
			return ret;
		if (length < 0x80 || length > SEP_BIO_A9_BLOB_MAX)
			return -EPROTO;
		*len = length;
		return 0;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		return 0;
	case SEP_BIO_A9_CATACOMB_LOAD:
		/* Reject malformed headers before 0x55 clears the live record. */
		if (*len) {
			const u8 *blob = data;

			if (*len < 0x80 || get_unaligned_le32(blob) != 0x4346544c ||
			    get_unaligned_le32(blob + 8) || blob[0x18] != 0x3a ||
			    get_unaligned_be24(blob + 0x25) != *len - 0x38)
				return -EINVAL;
			ret = mesa_a9_sbio_xfer(0x55, data, *len, NULL, 0, &length, &status);
			if (ret) {
				/* 0x55 can clear user 501 before checking the tag. */
				mutex_lock(&mesa->bio.lock);
				memset(&mesa->bio.ids, 0, sizeof(mesa->bio.ids));
				mesa->bio.user_loaded = false;
				mesa->bio.restoring = true;
				mutex_unlock(&mesa->bio.lock);
				return ret;
			}
		}
		mesa_bio_loaded(mesa, !*len);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int mesa_t7000_blob(struct mesa_a9 *mesa, unsigned int cmd, u32 kind,
			   void *data, u32 *len)
{
	size_t length;
	u32 status;
	int ret;

	if (!apple_sep_a9_no_ios_consented())
		return -EPERM;

	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (kind == SEP_BIO_A9_GLOBAL) {
			*len = 0;
			return 0;
		}
		ret = mesa_a9_sbio_xfer(0x56, NULL, 0, data, SEP_BIO_A9_BLOB_MAX,
					&length, &status);
		if (ret)
			return ret;
		if (length < 0x40 || length > SEP_BIO_A9_BLOB_MAX)
			return -EPROTO;
		*len = length;
		return 0;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		/* Single-user 0x0d confirm stays gated until hardware-verified. */
		return -EOPNOTSUPP;
	case SEP_BIO_A9_CATACOMB_LOAD:
		if (*len) {
			if (*len < 0x40 || *len > SEP_BIO_A9_BLOB_MAX)
				return -EINVAL;
			ret = mesa_a9_sbio_xfer(0x55, data, *len, NULL, 0,
						&length, &status);
			if (ret) {
				mutex_lock(&mesa->bio.lock);
				memset(&mesa->bio.ids, 0, sizeof(mesa->bio.ids));
				mesa->bio.global_loaded = false;
				mesa->bio.user_loaded = false;
				mesa->bio.restoring = true;
				mutex_unlock(&mesa->bio.lock);
				return ret;
			}
		}
		mesa_bio_loaded(mesa, !*len);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int mesa_bio_blob(void *priv, unsigned int cmd, u32 kind, void *data, u32 *len)
{
	struct mesa_a9 *mesa = priv;
	u8 key[24] = {};
	size_t length;
	u32 status;
	int ret;

	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	switch (mesa->variant->catacomb) {
	case MESA_CATACOMB_T8010:
		ret = mesa_t8010_blob(mesa, cmd, kind, data, len);
		mutex_unlock(&mesa->lock);
		return ret;
	case MESA_CATACOMB_T7000:
		ret = mesa_t7000_blob(mesa, cmd, kind, data, len);
		mutex_unlock(&mesa->lock);
		return ret;
	case MESA_CATACOMB_S8000:
		break;
	}
	put_unaligned_le32(kind == SEP_BIO_A9_GLOBAL ? U32_MAX : MESA_A9_USER_ID, key);
	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		ret = mesa_a9_sbio_xfer(0x6c, key, sizeof(key), data, SEP_BIO_A9_BLOB_MAX,
					&length, &status);
		if (!ret && (length < 0x40 || length > SEP_BIO_A9_BLOB_MAX))
			ret = -EPROTO;
		if (!ret)
			*len = length;
		break;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		ret = mesa_a9_sbio_xfer(0x37, key, sizeof(key), NULL, 0, &length, &status);
		break;
	case SEP_BIO_A9_CATACOMB_LOAD: {
		u32 uid;
		bool global;

		if (*len < 0x40) {
			ret = -EINVAL;
			break;
		}
		uid = get_unaligned_le32(data + 8);
		global = uid == U32_MAX;

		if ((!global && uid != MESA_A9_USER_ID) || memchr_inv(data + 12, 0, 20))
			ret = -EINVAL;
		else {
			ret = mesa_a9_sbio_xfer(0x6d, data, *len, NULL, 0, &length, &status);
			if (!ret)
				mesa_bio_loaded(mesa, global);
		}
		break;
	}
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&mesa->lock);
	return ret;
}

static int mesa_bio_identities(void *priv, struct sep_bio_a9_identities *ids, bool set)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;
	unsigned int i, j;
	int ret;

	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	mutex_lock(&bio->lock);
	if (!set) {
		*ids = bio->ids;
		goto out;
	}
	if (mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}
	if (ids->count > SEP_BIO_A9_CAPACITY || ids->reserved) {
		ret = -EINVAL;
		goto out;
	}
	if (bio->restoring && !(bio->global_loaded && bio->user_loaded)) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < ids->count; i++) {
		if (!memchr_inv(ids->id[i].uuid, 0, SEP_BIO_UUID_LEN)) {
			ret = -EINVAL;
			goto out;
		}
		for (j = 0; j < i; j++)
			if (!memcmp(ids->id[j].uuid, ids->id[i].uuid, SEP_BIO_UUID_LEN)) {
				ret = -EINVAL;
				goto out;
			}
	}
	mesa_bio_clear_op(bio);
	memset(&bio->ids, 0, sizeof(bio->ids));
	bio->ids.count = ids->count;
	memcpy(bio->ids.id, ids->id, ids->count * sizeof(ids->id[0]));
	bio->restoring = false;
out:
	mutex_unlock(&bio->lock);
	mutex_unlock(&mesa->lock);
	return ret;
}

static const struct apple_sep_a9_bio_ops mesa_bio_ops = {
	.info = mesa_bio_info,
	.list = mesa_bio_list,
	.enrol = mesa_bio_enrol,
	.verify = mesa_bio_verify,
	.snapshot = mesa_bio_snapshot,
	.ack = mesa_bio_ack,
	.ready = mesa_bio_ready,
	.cancel = mesa_bio_cancel,
	.delete = mesa_bio_delete,
	.blob = mesa_bio_blob,
	.identities = mesa_bio_identities,
};

/* Exclude a new userspace operation without holding bio->lock during a touch. */
static int mesa_a9_test_begin(struct mesa_a9 *mesa)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	int ret;

	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	mutex_lock(&bio->lock);
	if (bio->active || bio->restoring || READ_ONCE(bio->needs_recovery))
		ret = -EBUSY;
	else
		bio->testing = true;
	mutex_unlock(&bio->lock);
	if (ret)
		mutex_unlock(&mesa->lock);
	return ret;
}

static void mesa_a9_test_end(struct mesa_a9 *mesa)
{
	mutex_lock(&mesa->bio.lock);
	mesa->bio.testing = false;
	mutex_unlock(&mesa->bio.lock);
	mutex_unlock(&mesa->lock);
}

static ssize_t mesa_a9_match_write(struct file *file,
				  const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char cmd[16];
	int ret;

	ret = mesa_a9_copy_command(ubuf, count, cmd, sizeof(cmd));
	if (ret)
		return ret;
	if (strcmp(strim(cmd), "once"))
		return -EINVAL;

	ret = mesa_a9_test_begin(mesa);
	if (ret)
		return ret;
	if (!mesa->bio.ids.count)
		ret = -ENODATA;
	else
		ret = mesa_a9_capture_once_locked(mesa, 1, true);
	if (!ret)
		ret = mesa_bio_check_match(mesa);
	if (ret) {
		/* A failed attempt must not expose an earlier successful match. */
		mesa->match_result_fetched = false;
		mesa->match_identity_found = false;
	}
	memzero_explicit(mesa->match_identity, sizeof(mesa->match_identity));
	mesa_a9_test_end(mesa);
	return ret ? ret : count;
}

static ssize_t mesa_a9_enroll_write(struct file *file,
				    const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	unsigned int touches;
	char cmd[16];
	int ret;

	ret = mesa_a9_copy_command(ubuf, count, cmd, sizeof(cmd));
	if (ret)
		return ret;
	if (kstrtouint(strim(cmd), 10, &touches) || !touches || touches > 60)
		return -EINVAL;

	ret = mesa_a9_test_begin(mesa);
	if (ret)
		return ret;
	/* The debugfs test is only for a first enrolment in an empty session. */
	if (mesa->bio.ids.count || mesa->bio.global_loaded || mesa->bio.user_loaded) {
		mesa_a9_test_end(mesa);
		return -EEXIST;
	}
	mesa_a9_reset_enroll_report(mesa);
	ret = mesa_a9_enroll_locked(mesa, touches);
	if (!ret) {
		mutex_lock(&mesa->bio.lock);
		ret = mesa_bio_record(mesa, NULL);
		mutex_unlock(&mesa->bio.lock);
	}
	/* A stored template cannot safely be retried after a local error. */
	if (ret && mesa->enroll_complete)
		WRITE_ONCE(mesa->bio.needs_recovery, true);
	mesa->enroll_result = ret;
	memzero_explicit(mesa->enroll_identity, sizeof(mesa->enroll_identity));
	mesa_a9_test_end(mesa);
	return ret ? ret : count;
}

static ssize_t mesa_a9_enroll_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char buf[320];
	int len;

	mutex_lock(&mesa->lock);
	len = scnprintf(buf, sizeof(buf),
			"enroll_attempted=%u enroll_result=%d enroll_touches=%u enroll_complete=%u enroll_stored=%u enroll_step_status=%#x enroll_progress=%u enroll_failed_cmd=%#x enroll_sep_status=%#x relay_failed_cmd=%#x relay_sep_status=%#x match_result_fetched=%u match_identity_found=%u\n",
			mesa->enroll_attempted, mesa->enroll_result,
			mesa->enroll_touches, mesa->enroll_complete,
			mesa->enroll_stored, mesa->enroll_step_status,
			mesa->enroll_progress, mesa->enroll_failed_cmd,
			mesa->enroll_sep_status, mesa->relay_failed_cmd,
			mesa->relay_sep_status, mesa->match_result_fetched,
			mesa->match_identity_found);
	mutex_unlock(&mesa->lock);
	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations mesa_a9_enroll_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = mesa_a9_enroll_read,
	.write = mesa_a9_enroll_write,
};

/*
 * debugfs "sbio": one raw SBIO command, for the save/load bring-up from user space.
 * write: u8 command, then the request bytes.  read: s32 ret, u32 sep status, u32 reply length, reply bytes.
 */
#define MESA_A9_SBIO_RAW_MAX	0x10000

static bool mesa_t7000_sbio_cmd_mutates(u8 cmd)
{
	switch (cmd) {
	case 0x03: /* EnrollMode */
	case 0x0d: /* ConfirmSaveCatacombSU */
	case 0x2c: /* SetProtectedConfig */
	case 0x2d: /* NoCatacomb */
	case 0x37: /* ConfirmSaveCatacomb */
	case 0x3a: /* SetSystemProtectedConfig */
	case 0x3c:
	case 0x3d:
	case 0x55: /* RestoreTemplateListSU */
	case 0x56: /* SaveCatacombSU */
	case 0x57: /* RemoveIdentity */
	case 0x6c: /* SaveCatacomb */
	case 0x6d: /* LoadCatacomb */
		return true;
	default:
		return false;
	}
}

static ssize_t mesa_a9_sbio_raw_write(struct file *file, const char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	size_t out_len = 0;
	u32 status = 0;
	u8 *req, *reply;
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (!count || count > MESA_A9_SBIO_RAW_MAX)
		return -EINVAL;
	req = memdup_user(ubuf, count);
	if (IS_ERR(req))
		return PTR_ERR(req);
	if (req[0] == 0x2d || req[0] == 0x3c) {
		kfree_sensitive(req);
		return -EOPNOTSUPP;
	}
	if (mesa_t7000_needs_consent(mesa) &&
	    mesa_t7000_sbio_cmd_mutates(req[0])) {
		kfree_sensitive(req);
		return -EPERM;
	}
	reply = kvzalloc(12 + MESA_A9_SBIO_RAW_MAX, GFP_KERNEL);
	if (!reply) {
		kfree_sensitive(req);
		return -ENOMEM;
	}
	mutex_lock(&mesa->lock);
	ret = mesa_a9_sbio_xfer(req[0], count > 1 ? req + 1 : NULL, count - 1,
				reply + 12, MESA_A9_SBIO_RAW_MAX, &out_len, &status);
	if (!ret && req[0] == 0x6d && count >= 1 + 0x40) {
		u32 uid = get_unaligned_le32(req + 9);

		if (uid == U32_MAX || (uid == MESA_A9_USER_ID && !memchr_inv(req + 13, 0, 20)))
			mesa_bio_loaded(mesa, uid == U32_MAX);
	}
	put_unaligned_le32(ret, reply);
	put_unaligned_le32(status, reply + 4);
	put_unaligned_le32(out_len, reply + 8);
	if (mesa->sbio_raw_reply)
		kvfree_sensitive(mesa->sbio_raw_reply,
				 12 + MESA_A9_SBIO_RAW_MAX);
	mesa->sbio_raw_reply = reply;
	mesa->sbio_raw_len = 12 + min_t(size_t, out_len, MESA_A9_SBIO_RAW_MAX);
	mutex_unlock(&mesa->lock);
	dev_dbg(&mesa->spi->dev, "sbio raw: cmd %#x in %zu ret=%d status=%#x out %zu\n",
		req[0], count - 1, ret, status, out_len);
	kfree_sensitive(req);
	return count;
}

static ssize_t mesa_a9_sbio_raw_read(struct file *file, char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	ssize_t ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	mutex_lock(&mesa->lock);
	ret = simple_read_from_buffer(ubuf, count, ppos, mesa->sbio_raw_reply,
				      mesa->sbio_raw_reply ? mesa->sbio_raw_len : 0);
	mutex_unlock(&mesa->lock);
	return ret;
}

static const struct file_operations mesa_a9_sbio_raw_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = mesa_a9_sbio_raw_read,
	.write = mesa_a9_sbio_raw_write,
};

static ssize_t mesa_a9_state_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	ssize_t ret;
	char *buf;
	int len;

	buf = kvzalloc(4096, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&mesa->lock);
	len = scnprintf(buf, 4096,
			"mesa-a9: AP-side volatile patch and capture transport\n"
			"armed=%u arm_used=%u enroll_fresh_allowed=%u enroll_fresh_used=%u powered=%u rail_1v8=%u rail_3v0=%u\n"
			"spi_mode=%u mode_supported=%u configured=%u bus_hz=%u xfer_hz=%u\n"
			"power_off_ms=%u\n"
			"status_max_attempts=1 experiment=mesa-full4\n"
			"irq=%d irq_requested=%u irq_enabled=%u irq_count=%d last_irq_jiffies=%lu\n"
			"status_attempts=%u last_status_err=%d last_status_valid=%u\n"
			"calibration_staged=%zu calibration_attempted=%u calibration_applied=%u calibration_source=3 calibration_result=%d calibration_sep_status=%#x calibration_info_len=%zu calibration_device_serial_sent=%u calibration_material_retained=0\n"
			"calibration_order=after-reset calibration_gate_met=%u calibration_params_complete=%u calibration_device_serial_skipped=%u\n"
			"patch_staged=%zu patch_half=%d patch_attempted=%u patch_loaded=%u patch_version=%u patch_result=%d\n"
			"session_attempted=%u session_ready=%u session_result=%d session_failed_cmd=%#x session_sep_status=%#x session_patch_len=%zu\n"
			"session_exchange_complete=%u session_counter_complete=%u session_pairing_skipped=%u session_prepare_failcode=%u session_material_retained=0\n"
			"session_fallback_attempted=%u session_fallback_complete=%u session_initial_sep_status=%#x session_exchange_type=%u session_sensor_crc_ok=%u session_status_reports=%u session_status_samples=%u session_sensor_power_cycles=%u\n"
			"session_teardown_attempted=%u session_teardown_complete=%u session_teardown_cmd=0x19 session_teardown_sep_status=%#x\n"
			"session_command_mode=%u session_sensor_type=%#x session_params_complete=%u session_commit_complete=%u session_commit_value=%#x\n"
			"flow=apple-mode1-cold flow_step=%s flow_steps=%u flow_stop_step=%s flow_stop_reason=%s flow_stop_ret=%d flow_stop_cmd=%#x flow_stop_sep_status=%#x\n"
			"flow_status_parsed=%u flow_status_reported=%u flow_session_complete=%u flow_session_failed=%u flow_type3_retry_run=0 flow_extra_resets_run=0 flow_calibration_loaded=%u flow_calibration_complete=%u flow_serial_rejected=%u\n"
			"capture_attempted=%u capture_complete=%u capture_len=%zu capture_result=%d capture_polls=%u frame_retained=0\n"
			"relay_attempted=%u relay_complete=%u relay_result=%d relay_failed_cmd=%#x relay_sep_status=%#x relay_reply_len=%zu\n"
			"match_result_fetched=%u match_identity_found=%u match_operation_state=%#x match_processing_error=%#x match_assessment=%#x match_feedback=%#x match_purpose=%#x match_image_eligible=%u match_dirt_on_sensor=%u match_notifications=%u match_background_fetches=%u lockstate_pushes=%u lockstate_last_user=%u lockstate_last_value=%#06x opaque_results_retained=0\n",
			(unsigned int)mesa->armed,
			(unsigned int)mesa->arm_used,
			(unsigned int)mesa->enroll_fresh_allowed,
			(unsigned int)mesa->enroll_fresh_used,
			(unsigned int)mesa->powered,
			(unsigned int)mesa->vdd_1v8_on,
			(unsigned int)mesa->vdd_3v0_on,
			(unsigned int)mesa->spi->mode,
			(unsigned int)mesa->mode_supported,
			(unsigned int)mesa->configured,
			mesa->bus_hz, mesa->xfer_hz, mesa->power_off_ms,
			mesa->spi->irq,
			(unsigned int)mesa->irq_requested,
			(unsigned int)mesa->irq_enabled,
			atomic_read(&mesa->irq_count),
			READ_ONCE(mesa->last_irq),
			mesa->status_attempts, mesa->last_status_err,
			(unsigned int)mesa->last_status_valid,
			mesa->calibration_len,
			(unsigned int)mesa->calibration_attempted,
			(unsigned int)mesa->calibration_applied,
			mesa->calibration_result,
			mesa->calibration_sep_status,
			mesa->calibration_info_len,
			(unsigned int)mesa->calibration_device_serial_sent,
			(unsigned int)mesa->calibration_gate_met,
			(unsigned int)mesa->calibration_params_complete,
			(unsigned int)mesa->calibration_device_serial_skipped,
			mesa->patch_len, mesa->patch_half,
			(unsigned int)mesa->patch_attempted,
			(unsigned int)mesa->patch_loaded,
			mesa->patch_version, mesa->patch_result,
			(unsigned int)mesa->session_attempted,
			(unsigned int)mesa->session_ready,
			mesa->session_result, mesa->session_failed_cmd,
			mesa->session_sep_status, mesa->session_patch_len,
			(unsigned int)mesa->session_exchange_complete,
			(unsigned int)mesa->session_counter_complete,
			(unsigned int)mesa->session_pairing_skipped,
			mesa->session_prepare_failcode,
			(unsigned int)mesa->session_fallback_attempted,
			(unsigned int)mesa->session_fallback_complete,
			mesa->session_initial_sep_status,
			mesa->session_exchange_type,
			mesa->session_sensor_crc_ok,
			mesa->session_status_reports,
			mesa->session_status_samples,
			mesa->session_sensor_power_cycles,
			(unsigned int)mesa->session_teardown_attempted,
			(unsigned int)mesa->session_teardown_complete,
			mesa->session_teardown_sep_status,
			(unsigned int)mesa->session_command_mode,
			(unsigned int)mesa->session_sensor_type,
			(unsigned int)mesa->session_params_complete,
			(unsigned int)mesa->session_commit_complete,
			(unsigned int)mesa->session_commit_value,
			mesa_a9_step_name(mesa->flow.step),
			mesa->flow.steps,
			mesa_a9_step_name(mesa->flow.stop_step),
			mesa_a9_stop_name(mesa->flow.stop_reason),
			mesa->flow.stop_ret,
			(unsigned int)mesa->flow.stop_cmd,
			mesa->flow.stop_sep_status,
			(unsigned int)mesa->flow.status_parsed,
			(unsigned int)mesa->flow.status_reported,
			(unsigned int)mesa->flow.session_complete,
			(unsigned int)mesa->flow.session_failed,
			(unsigned int)mesa->flow.calibration_loaded,
			(unsigned int)mesa->flow.calibration_complete,
			(unsigned int)mesa->flow.serial_rejected,
			(unsigned int)mesa->capture_attempted,
			(unsigned int)mesa->capture_complete,
			mesa->capture_len, mesa->capture_result,
			mesa->capture_polls,
			(unsigned int)mesa->relay_attempted,
			(unsigned int)mesa->relay_complete,
			mesa->relay_result, mesa->relay_failed_cmd,
			mesa->relay_sep_status, mesa->relay_reply_len,
			(unsigned int)mesa->match_result_fetched,
			(unsigned int)mesa->match_identity_found,
			mesa->match_operation_state,
			mesa->match_processing_error,
			mesa->match_assessment, mesa->match_feedback,
			mesa->match_purpose,
			(unsigned int)mesa->match_image_eligible,
			(unsigned int)mesa->match_dirt_on_sensor,
			mesa->match_notifications,
			mesa->match_background_fetches,
			mesa->lockstate_pushes,
			mesa->lockstate_last_user,
			mesa->lockstate_last_value);
	mutex_unlock(&mesa->lock);

	ret = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kvfree(buf);
	return ret;
}

static ssize_t mesa_a9_irq_count_read(struct file *file, char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char buf[32];
	int len;

	len = scnprintf(buf, sizeof(buf), "%d\n",
			atomic_read(&mesa->irq_count));

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

/*
 * One read sequence is one poll. The first read (offset 0) performs exactly
 * one transfer and formats the result; later chunks of the same sequence are
 * served from that text, so a short buffer cannot cause more transfers. The
 * output always includes the raw bytes, including when validation or the
 * transfer failed; only guard failures return errno. This is a transport
 * check, not a Touch ID readiness claim.
 */
static ssize_t mesa_a9_status_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	char tx[MESA_A9_STATUS_XFER_LEN * 3];
	char rx[MESA_A9_STATUS_XFER_LEN * 3];
	char raw[MESA_A9_STATUS_DATA_LEN * 3];
	ssize_t len;
	int ret;

	/* A zero-length read must not trigger a transfer. */
	if (!count)
		return 0;

	mutex_lock(&mesa->lock);
	if (!*ppos) {
		ret = mesa_a9_guard(mesa, true);
		if (ret) {
			mutex_unlock(&mesa->lock);
			return ret;
		}

		ret = mesa_a9_status_locked(mesa);
		mesa->last_status_err = ret;
		mesa_a9_hex(tx, sizeof(tx), mesa_a9_status_tx,
			    MESA_A9_STATUS_XFER_LEN);
		mesa_a9_hex(rx, sizeof(rx), mesa->last_rx,
			    MESA_A9_STATUS_XFER_LEN);
		mesa_a9_hex(raw, sizeof(raw),
			    mesa->last_rx + MESA_A9_STATUS_ECHO_LEN,
			    MESA_A9_STATUS_DATA_LEN);
		mesa->status_text_len =
			scnprintf(mesa->status_text, sizeof(mesa->status_text),
				  "mesa-a9 status: one full-duplex poll, transport only\n"
				  "spi_error=%d valid=%u attempts=%u\n"
				  "tx=%s\nrx=%s\nraw=%s\n"
				  "state[7]=0x%02x status[8]=0x%02x flags[9]=0x%02x flags[11]=0x%02x context[12..15]=0x%08x\n",
				  ret, (unsigned int)mesa->last_status_valid,
				  mesa->status_attempts, tx, rx, raw,
				  mesa->last_status.state,
				  mesa->last_status.status,
				  mesa->last_status.flags9,
				  mesa->last_status.flags11,
				  mesa->last_status.context);
		/* Every completed status read tears down even on SPI/setup/header
		 * failure or a later copy_to_user fault. The saved text stays raw.
		 */
		mesa_a9_power_off_locked(mesa);
		mesa->armed = false;
	}

	len = simple_read_from_buffer(ubuf, count, ppos, mesa->status_text,
				      mesa->status_text_len);
	mutex_unlock(&mesa->lock);

	return len;
}

/*
 * One explicit start, after the biometric service is online. Keep factory
 * data out of the firmware cache and use the same one-shot arm and hardware
 * lock as the manual controls. Never open, reset or restore an identity store.
 */
static int mesa_a9_start_sensor_locked(struct mesa_a9 *mesa)
{
	const struct firmware *fw;
	int ret;

	lockdep_assert_held(&mesa->lock);
	if (mesa->variant->sanddollar)
		return -EOPNOTSUPP;
	if (!mesa->mode_supported || !mesa->irq_requested)
		return -ENODEV;
	if (mesa->arm_used || mesa->armed || mesa->powered || mesa->session_attempted)
		return -EALREADY;
	ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
	if (ret)
		return ret;

	mesa->calibration_buf = kvzalloc(MESA_A9_CALIBRATION_MAX, GFP_KERNEL);
	if (!mesa->calibration_buf)
		return -ENOMEM;
	ret = request_firmware_into_buf(&fw, "apple/mesa/FSCl.bin", mesa->dev,
					mesa->calibration_buf, MESA_A9_CALIBRATION_MAX);
	if (ret)
		goto clear;
	if (fw->data == mesa->calibration_buf && fw->size <= MESA_A9_CALIBRATION_MAX)
		mesa->calibration_len = fw->size;
	release_firmware(fw);
	if (!mesa_a9_calibration_serial(mesa)) {
		ret = -EINVAL;
		goto clear;
	}
	/* Firmware lookup can sleep. Do not consume the attempt if offline. */
	ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
	if (ret)
		goto clear;

	mesa->arm_used = true;
	mesa->armed = true;
	ret = mesa_a9_power_on_locked(mesa);
	if (!ret)
		ret = mesa_a9_prepare_session_locked(mesa, false);
	if (!ret) {
		ret = mesa_bio_check_ready(mesa);
		/* A transient pending SAVE does not invalidate a prepared session. */
		if (ret == -EBUSY) {
			apple_sep_a9_bio_sensor_ready();
			ret = 0;
		}
	}
	if (!ret)
		return 0;
	mesa_a9_power_off_locked(mesa);
	mesa_a9_patch_clear_locked(mesa);
	mesa->armed = false;
clear:
	mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

static ssize_t prepare_sensor_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	ret = mesa_a9_start_sensor_locked(mesa);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(prepare_sensor);

static struct attribute *mesa_a9_attrs[] = {
	&dev_attr_prepare_sensor.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mesa_a9);

/*
 * arm=1 is one-way per boot. arm=0 is a safe disarm: interrupts off, both
 * rails off in reverse order, then the arming bit cleared. A disarmed device
 * cannot be re-armed until the driver is reloaded or the machine reboots.
 * Volatile sensor arming matches prepare_sensor and does not mutate SEP state;
 * persistent SEP/SBIO mutations remain gated behind xart-no-ios consent.
 */
static ssize_t mesa_a9_arm_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &on);
	if (ret)
		return ret;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_may_mutate();
	if (ret)
		goto out;

	if (on) {
		if (mesa->armed) {
			ret = 0;
		} else if (mesa->arm_used) {
			dev_warn(mesa->dev,
				 "arm is one-way per boot; reboot or reload\n");
			ret = -EPERM;
		} else {
			mesa->arm_used = true;
			mesa->armed = true;
			dev_info(mesa->dev,
				 "armed; IRQ remains disabled until power is settled\n");
		}
	} else {
		mesa_a9_irq_disable_locked(mesa);
		mesa_a9_power_off_locked(mesa);
		mesa_a9_patch_clear_locked(mesa);
		mesa_a9_calibration_clear_locked(mesa);
		mesa->armed = false;
		dev_info(mesa->dev,
			 "disarmed; rails off, no further arm this boot\n");
	}
out:
	mutex_unlock(&mesa->lock);

	return ret ? ret : count;
}

/*
 * Opt-in for first-use provisioning on T7000: the enrolment paths refuse a
 * missing or unrestored store (-ENODATA) until this flag releases them.
 * Root only (CAP_SYS_RAWIO); like arm, one window per boot. The state node
 * reports both flags.
 */
static ssize_t mesa_a9_enroll_fresh_write(struct file *file,
					  const char __user *ubuf,
					  size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	bool on, was_allowed, allowed, used;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &on);
	if (ret)
		return ret;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_may_mutate();
	if (ret)
		goto out;
	if (on && mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}

	was_allowed = mesa->enroll_fresh_allowed;
	ret = mesa_a9_fresh_optin_next(was_allowed, mesa->enroll_fresh_used,
				       on, &allowed, &used);
	if (ret) {
		dev_warn(mesa->dev,
			 "enroll fresh-provisioning opt-in is one window per boot; reboot or reload\n");
		goto out;
	}
	WRITE_ONCE(mesa->enroll_fresh_allowed, allowed);
	WRITE_ONCE(mesa->enroll_fresh_used, used);
	if (on && !was_allowed)
		dev_warn(mesa->dev,
			 "enroll fresh-provisioning opt-in granted; one window this boot\n");
	else if (!on && was_allowed)
		dev_info(mesa->dev,
			 "enroll fresh-provisioning opt-in cleared\n");
out:
	mutex_unlock(&mesa->lock);

	return ret ? ret : count;
}

static ssize_t mesa_a9_power_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct mesa_a9 *mesa = file->private_data;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &on);
	if (ret)
		return ret;

	mutex_lock(&mesa->lock);
	ret = mesa_a9_guard(mesa, false);
	if (ret)
		goto out;

	if (on) {
		ret = mesa_a9_power_on_locked(mesa);
	} else {
		mesa_a9_power_off_locked(mesa);
		ret = 0;
	}
out:
	mutex_unlock(&mesa->lock);

	return ret ? ret : count;
}

static const struct file_operations mesa_a9_state_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = mesa_a9_state_read,
};

static const struct file_operations mesa_a9_irq_count_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = mesa_a9_irq_count_read,
};

static const struct file_operations mesa_a9_status_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = mesa_a9_status_read,
};

static const struct file_operations mesa_a9_arm_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_arm_write,
};

static const struct file_operations mesa_a9_enroll_fresh_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_enroll_fresh_write,
};

static const struct file_operations mesa_a9_power_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_power_write,
};

static const struct file_operations mesa_a9_patch_hex_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_patch_hex_write,
};

static const struct file_operations mesa_a9_calibration_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_calibration_write,
};

static const struct file_operations mesa_a9_prepare_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_prepare_write,
};

static const struct file_operations mesa_a9_patch_apply_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_patch_apply_write,
};

static const struct file_operations mesa_a9_capture_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_capture_write,
};

static const struct file_operations mesa_a9_match_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mesa_a9_match_write,
};

static void mesa_a9_debugfs_init(struct mesa_a9 *mesa)
{
	mesa->dbg = debugfs_create_dir("mesa-a9", NULL);
	if (IS_ERR_OR_NULL(mesa->dbg)) {
		mesa->dbg = NULL;
		return;
	}

	debugfs_create_file("state", 0444, mesa->dbg, mesa,
			    &mesa_a9_state_fops);
	debugfs_create_file("arm", 0200, mesa->dbg, mesa, &mesa_a9_arm_fops);
	debugfs_create_file("power", 0200, mesa->dbg, mesa,
			    &mesa_a9_power_fops);
	debugfs_create_file("status", 0400, mesa->dbg, mesa,
			    &mesa_a9_status_fops);
	debugfs_create_file("irq-count", 0444, mesa->dbg, mesa,
			    &mesa_a9_irq_count_fops);
	debugfs_create_file("patch-hex", 0200, mesa->dbg, mesa,
			    &mesa_a9_patch_hex_fops);
	debugfs_create_file("calibration", 0200, mesa->dbg, mesa,
			    &mesa_a9_calibration_fops);
	debugfs_create_file("prepare", 0200, mesa->dbg, mesa,
			    &mesa_a9_prepare_fops);
	debugfs_create_file("patch", 0200, mesa->dbg, mesa,
			    &mesa_a9_patch_apply_fops);
	debugfs_create_file("capture", 0200, mesa->dbg, mesa,
			    &mesa_a9_capture_fops);
	debugfs_create_file("sbio", 0600, mesa->dbg, mesa, &mesa_a9_sbio_raw_fops);
	debugfs_create_file("enroll", 0600, mesa->dbg, mesa,
			    &mesa_a9_enroll_fops);
	debugfs_create_file("enroll-fresh-allow", 0200, mesa->dbg, mesa,
			    &mesa_a9_enroll_fresh_fops);
	debugfs_create_file("match", 0200, mesa->dbg, mesa,
			    &mesa_a9_match_fops);
}

/*
 * Probe is a resource acquisition, not a bring-up. No rail is enabled, no
 * byte is clocked and spi_setup() is deferred to the first status poll (the
 * SPI core has already configured the device from firmware at registration).
 */
static int mesa_a9_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mesa_a9 *mesa;
	u32 on_gap, off_gap, on_delay, off_ms;
	int ret;

	mesa = devm_kzalloc(dev, sizeof(*mesa), GFP_KERNEL);
	if (!mesa)
		return -ENOMEM;

	mesa->variant = spi_get_device_match_data(spi);
	if (!mesa->variant)
		return -ENODEV;

	on_gap = mesa->variant->on_gap_ms;
	off_gap = mesa->variant->off_gap_ms;
	on_delay = mesa->variant->on_delay_ms;
	off_ms = mesa->variant->off_delay_ms;
	if (mesa->variant->sanddollar) {
		device_property_read_u32(dev, "apple,power-on-1v8-3v0-delay-ms", &on_gap);
		device_property_read_u32(dev, "apple,power-off-3v0-1v8-delay-ms", &off_gap);
		device_property_read_u32(dev, "apple,power-on-delay-ms", &on_delay);
		if (!on_gap || on_gap > 5000 || !off_gap || off_gap > 5000 ||
		    !on_delay || on_delay > 5000)
			return -EINVAL;
	}
	mesa->on_gap_us = on_gap * 1000;
	mesa->off_gap_us = off_gap * 1000;
	mesa->on_delay_ms = on_delay;
	mesa->dev = dev;
	mesa->spi = spi;
	mesa->patch_half = -1;
	mesa->patch_result = -ENODATA;
	mesa->calibration_result = -ENODATA;
	mesa->session_result = -ENODATA;
	mesa->capture_result = -ENODATA;
	mesa->relay_result = -ENODATA;
	mutex_init(&mesa->lock);
	init_waitqueue_head(&mesa->irq_wait);
	spi_set_drvdata(spi, mesa);

	/* Named supplies, in the same order the power-on sequence uses. */
	if (mesa->variant->vdd_1v8_optional) {
		mesa->vdd_1v8 = devm_regulator_get_optional(dev, "vdd-1v8");
		if (IS_ERR(mesa->vdd_1v8)) {
			if (PTR_ERR(mesa->vdd_1v8) == -ENODEV)
				mesa->vdd_1v8 = NULL;
			else
				return dev_err_probe(dev, PTR_ERR(mesa->vdd_1v8),
						     "vdd-1v8 supply\n");
		}
	} else {
		mesa->vdd_1v8 = devm_regulator_get(dev, "vdd-1v8");
		if (IS_ERR(mesa->vdd_1v8))
			return dev_err_probe(dev, PTR_ERR(mesa->vdd_1v8),
					     "vdd-1v8 supply\n");
	}

	mesa->vdd_3v0 = devm_regulator_get(dev, "vdd-3v0");
	if (IS_ERR(mesa->vdd_3v0))
		return dev_err_probe(dev, PTR_ERR(mesa->vdd_3v0),
				     "vdd-3v0 supply\n");

	if (!device_property_read_u32(dev, "apple,power-off-delay-ms",
				      &off_ms) &&
	    (!off_ms || off_ms > MESA_A9_OFF_MAX_MS)) {
		dev_warn(dev, "power-off delay %u ms outside 1..%u; using %u\n",
			 off_ms, MESA_A9_OFF_MAX_MS,
			 mesa->variant->off_delay_ms);
		off_ms = mesa->variant->off_delay_ms;
	}
	mesa->power_off_ms = off_ms;

	mesa->bus_hz = spi->max_speed_hz;
	mesa->xfer_hz = mesa->bus_hz;
	if (!mesa->xfer_hz || mesa->xfer_hz > MESA_A9_XFER_HZ_MAX)
		mesa->xfer_hz = MESA_A9_XFER_HZ_MAX;

	/*
	 * Mode comes from firmware. J71t Mesa uses CPOL=0, CPHA=1; Apple's
	 * additional clock-phase bit is controller-specific. Anything else (CS polarity
	 * inversion, LSB first, 3-wire, loopback, no CS) is refused rather
	 * than silently translated, and no fallback between modes exists.
	 */
	mesa->mode_supported = !(spi->mode & ~(SPI_CPOL | SPI_CPHA));
	if (!mesa->mode_supported)
		dev_warn(dev,
			 "spi mode %#x is not supported; status will refuse\n",
			 spi->mode);

	/*
	 * Optional IRQ. Its trigger is firmware-owned: no IRQF_TRIGGER_* flag
	 * is passed here. It starts disabled and is enabled only after an explicit
	 * power-on has settled both rails.
	 */
	if (!spi->irq && mesa->variant->sanddollar)
		return dev_err_probe(dev, -EINVAL, "missing sensor IRQ\n");
	if (spi->irq < 0)
		return dev_err_probe(dev, spi->irq, "IRQ lookup\n");
	if (spi->irq > 0) {
		ret = devm_request_threaded_irq(dev, spi->irq, NULL,
						mesa_a9_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						dev_name(dev), mesa);
		if (ret)
			return dev_err_probe(dev, ret, "IRQ %d request\n",
					     spi->irq);
		mesa->irq_requested = true;
	}

	mutex_init(&mesa->bio.lock);
	INIT_WORK(&mesa->bio.work, mesa_bio_work);
	mesa->bio.queue = alloc_ordered_workqueue("mesa-a9-bio", 0);
	if (!mesa->bio.queue)
		return -ENOMEM;
	ret = apple_sep_a9_bio_register(&mesa_bio_ops, mesa, &mesa->bio.wq);
	if (ret) {
		destroy_workqueue(mesa->bio.queue);
		return ret;
	}
	mesa_a9_debugfs_init(mesa);

	dev_info(dev,
		 "probe: inert (no rail, no transfer); mode=%u supported=%u bus_hz=%u xfer_hz=%u power_off_ms=%u irq=%d\n",
		 spi->mode, (unsigned int)mesa->mode_supported, mesa->bus_hz,
		 mesa->xfer_hz, mesa->power_off_ms, spi->irq);

	return 0;
}

/*
 * Removal and shutdown both end with both rails off. A failed
 * regulator_disable() is retried exactly once; there is no other retry.
 */
static void mesa_a9_remove(struct spi_device *spi)
{
	struct mesa_a9 *mesa = spi_get_drvdata(spi);

	apple_sep_a9_bio_unregister(mesa);
	destroy_workqueue(mesa->bio.queue);
	debugfs_remove_recursive(mesa->dbg);
	mutex_lock(&mesa->lock);
	if (mesa->sbio_raw_reply) {
		kvfree_sensitive(mesa->sbio_raw_reply,
				 12 + MESA_A9_SBIO_RAW_MAX);
		mesa->sbio_raw_reply = NULL;
		mesa->sbio_raw_len = 0;
	}
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_calibration_clear_locked(mesa);
	mesa_a9_irq_disable_locked(mesa);
	mesa->armed = false;
	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		mesa_a9_power_off_locked(mesa);
	mutex_unlock(&mesa->lock);
}

static void mesa_a9_shutdown(struct spi_device *spi)
{
	struct mesa_a9 *mesa = spi_get_drvdata(spi);

	apple_sep_a9_bio_unregister(mesa);
	mutex_lock(&mesa->lock);
	if (mesa->sbio_raw_reply) {
		kvfree_sensitive(mesa->sbio_raw_reply,
				 12 + MESA_A9_SBIO_RAW_MAX);
		mesa->sbio_raw_reply = NULL;
		mesa->sbio_raw_len = 0;
	}
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_calibration_clear_locked(mesa);
	mesa_a9_irq_disable_locked(mesa);
	mesa->armed = false;
	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		mesa_a9_power_off_locked(mesa);
	mutex_unlock(&mesa->lock);
}

static const struct of_device_id mesa_a9_of_match[] = {
	{ .compatible = "apple,t7000-mesa", .data = &mesa_t7000 },
	{ .compatible = "apple,s8000-mesa", .data = &mesa_s8000 },
	{ .compatible = "apple,t8010-mesa", .data = &mesa_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(of, mesa_a9_of_match);

static const struct spi_device_id mesa_a9_spi_id[] = {
	{ "t7000-mesa", (kernel_ulong_t)&mesa_t7000 },
	{ "s8000-mesa", (kernel_ulong_t)&mesa_s8000 },
	{ "t8010-mesa", (kernel_ulong_t)&mesa_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(spi, mesa_a9_spi_id);

static struct spi_driver mesa_a9_driver = {
	.probe = mesa_a9_probe,
	.remove = mesa_a9_remove,
	.shutdown = mesa_a9_shutdown,
	.id_table = mesa_a9_spi_id,
	.driver = {
		.name = "mesa-a9",
		.dev_groups = mesa_a9_groups,
		.of_match_table = mesa_a9_of_match,
	},
};

static bool mesa_a9_registered;

/*
 * Off by default: nothing may power or address the sensor without an explicit
 * opt-in.
 * Enable explicitly with mesa_a9.enable=1 on the kernel command line or on
 * modprobe.
 */
static bool enable;
module_param(enable, bool, 0444);
module_param(capture_poll_ms, uint, 0644);
MODULE_PARM_DESC(capture_poll_ms, "Status poll interval while waiting for a frame");
module_param(capture_wait_ms, uint, 0644);
MODULE_PARM_DESC(capture_wait_ms, "How long one capture waits for a frame");
MODULE_PARM_DESC(enable, "Probe the A9 Mesa sensor transport (default: off)");

static int __init mesa_a9_init(void)
{
	int ret;

	if (!enable) {
		pr_info("mesa-a9: disabled; pass mesa_a9.enable=1 to probe\n");
		return 0;
	}

	ret = spi_register_driver(&mesa_a9_driver);
	if (ret)
		return ret;

	mesa_a9_registered = true;
	return 0;
}

static void __exit mesa_a9_exit(void)
{
	if (mesa_a9_registered)
		spi_unregister_driver(&mesa_a9_driver);
}

module_init(mesa_a9_init);
module_exit(mesa_a9_exit);

MODULE_DESCRIPTION("Apple A9 Mesa sensor AP-side patch and capture transport");
MODULE_LICENSE("GPL");
