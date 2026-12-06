/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple Always-On Processor (AOP) services
 */
#ifndef _LINUX_SOC_APPLE_AOP_H_
#define _LINUX_SOC_APPLE_AOP_H_

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct device;

struct apple_aop;

/*
 * An EPIC service announced by the AOP firmware. The AOP driver registers a
 * child platform device for each service that has a device tree child node
 * of the same name and passes this as its platform data.
 */
struct apple_aop_service {
	struct apple_aop *aop;
	u8 endpoint;
	u32 channel;
	char name[21];
};

/*
 * Called from the AOP's message work, in process context, for each report of
 * the service; @subtype is its EPIC report subtype (e.g. 0xc2 for motion
 * samples, 0xc4 for fake-HID reports).
 */
typedef void (*apple_aop_report_fn)(void *cookie, u16 subtype, const void *data, size_t len);

int apple_aop_listen(const struct apple_aop_service *service,
		     apple_aop_report_fn report, void *cookie);
void apple_aop_unlisten(const struct apple_aop_service *service);

/*
 * Send a notification to a service and wait for its reply. Returns the
 * service's return code (>= 0) and copies up to @reply_len bytes of the
 * reply's payload, or a negative error.
 */
int apple_aop_call(const struct apple_aop_service *service, u16 subtype,
		   const void *data, size_t len, void *reply, size_t reply_len);

/*
 * As apple_aop_call(), but returns 0 once the service replied, whatever its
 * return code, which goes to @status (an IOReturn, such as 0xe00002d5 for a
 * request the service accepted and still works on).
 */
int apple_aop_call_status(const struct apple_aop_service *service, u16 subtype,
			  const void *data, size_t len, void *reply, size_t reply_len,
			  u32 *status);

/* The EPIC notification subtype that sets a service property */
#define APPLE_AOP_SET_PROPERTY		0x4

/* Set property @key of a service to @len (at most 64) bytes at @value. */
int apple_aop_set_property(const struct apple_aop_service *service, u32 key,
			   const void *value, size_t len);

/*
 * A factory calibration blob of a sensor: the bootloader copies it from the
 * Apple device tree into the sensor's node as @property, and the firmware
 * takes it as property @key. The calibration is complete once a blob of each
 * @group (1 to 31) was applied; group 0 blobs are not needed for that.
 */
struct apple_aop_calibration {
	const char *property;
	u32 key;
	u8 group;
};

/*
 * Send the factory calibration found in @dev's node, then tell the firmware
 * whether it is complete. Some firmware (S8000) sends no reports before.
 */
int apple_aop_calibrate(const struct apple_aop_service *service, struct device *dev,
			const struct apple_aop_calibration *cal, unsigned int count);

/*
 * On-demand report streaming state shared by the AOP IIO sensor drivers.
 * The sensor stays silent until a sysfs read or an enabled IIO buffer asks
 * for samples, and stops again once the buffer is disabled or idle.
 */
struct apple_aop_stream {
	const struct apple_aop_service *service;
	bool raw_stream;

	struct mutex lock; /* interval_us, streaming, buffer_active, waiters, idle_deadline */
	u32 interval_us;
	bool streaming;
	bool buffer_active;
	unsigned int waiters;
	unsigned long idle_deadline;
	struct delayed_work idle_work;

	struct mutex push_lock; /* serializes push_enabled with IIO buffer delivery */
	bool push_enabled;

	spinlock_t sample_lock; /* have_sample, plus driver's sample fields */
	bool have_sample;
	struct completion sample_ready;
};

void apple_aop_stream_init(struct apple_aop_stream *stream,
			   const struct apple_aop_service *service,
			   u32 default_interval_us, bool raw_stream);
void apple_aop_stream_stop(struct apple_aop_stream *stream);
void apple_aop_stream_suspend(struct apple_aop_stream *stream);
void apple_aop_stream_resume(struct apple_aop_stream *stream);
int apple_aop_stream_sample_get(struct apple_aop_stream *stream);
void apple_aop_stream_sample_put(struct apple_aop_stream *stream);
int apple_aop_stream_buffer_enable(struct apple_aop_stream *stream);
void apple_aop_stream_buffer_disable(struct apple_aop_stream *stream);
u32 apple_aop_stream_get_interval(struct apple_aop_stream *stream);
int apple_aop_stream_set_interval(struct apple_aop_stream *stream, u32 interval_us);

/* Caller holds stream->sample_lock after updating its sample fields. */
static inline void apple_aop_stream_sample_ready(struct apple_aop_stream *stream)
{
	stream->have_sample = true;
	complete_all(&stream->sample_ready);
}

static inline bool apple_aop_stream_push_begin(struct apple_aop_stream *stream)
{
	mutex_lock(&stream->push_lock);
	if (stream->push_enabled)
		return true;
	mutex_unlock(&stream->push_lock);
	return false;
}

static inline void apple_aop_stream_push_end(struct apple_aop_stream *stream)
{
	mutex_unlock(&stream->push_lock);
}

#endif /* _LINUX_SOC_APPLE_AOP_H_ */
