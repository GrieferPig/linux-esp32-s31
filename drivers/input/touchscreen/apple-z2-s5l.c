/*
 * Driver for multi-touch panels found on S5L8940X (Apple A5) SoC-base mobile devices.
 *
 * Copyright (C) 2020 Corellium LLC
 *
 * Based on: surface3_spi.c
 *   Copyright (c) 2016 Red Hat Inc.
 */

#include <linux/kernel.h>

#include <linux/base64.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/completion.h>
#include <linux/clk.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/math64.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

struct hxt_metrics {
    int left, right;
    int top, bottom;
};

#define HXT_IOC_MAGIC           'h'
#define HXT_IOC_SET_CS          _IOW(HXT_IOC_MAGIC, 1, __u32)
#define HXT_IOC_RESET           _IO(HXT_IOC_MAGIC, 2)
#define HXT_IOC_READY           _IO(HXT_IOC_MAGIC, 3)
#define HXT_IOC_SETUP_IRQ       _IO(HXT_IOC_MAGIC, 4)
#define HXT_IOC_WAIT_IRQ        _IOW(HXT_IOC_MAGIC, 5, __u32)
#define HXT_IOC_METRICS         _IOW(HXT_IOC_MAGIC, 6, struct hxt_metrics)
#define HXT_IOC_SET_DL          _IOW(HXT_IOC_MAGIC, 7, __u32)

#define MAX_DATA_CHUNK          16384
#define HXT_CALIBRATION_FW      "mtcal.bin"
#define HXT_HBPP_CAL_CHUNK       0x3f0
#define HXT_HBPP_DATA_ACK        0x4bc1
#define HXT_HBPP_WRITE_ACK       0x4ad1

/* Tracing for the bring-up: every command sent after the firmware upload and
 * the digitizer's answer, every ATTN with the phase it arrived in, every frame
 * read and every touch in it, until the budget runs out.  Off now that it all
 * works; on demand:
 *     echo 300 > /sys/module/apple_z2/parameters/debug */
static int hxt_dbg;
module_param_named(debug, hxt_dbg, int, 0644);
MODULE_PARM_DESC(debug, "lines of boot/report tracing left to print");

static struct dentry *hx_touch_debugfs_root;

#define HXT_ABS_MAX_LEGACY	4096
#define HXT_ABS_MAX_Z2		16383

#define hxt_trace(hxt, fmt, ...) do {                                   \
        if(hxt_dbg > 0) {                                               \
            hxt_dbg--;                                                  \
            dev_info(&(hxt)->spi->dev, fmt, ##__VA_ARGS__);             \
        }                                                               \
    } while(0)

/*
 * The boards whose controller the kernel boots.  raw_packet: the
 * firmware file is the HBPP DATA packet itself and the proximity and panel
 * calibration are separate blobs (N41/N42); otherwise the packet is taken
 * from an mtprops file and the calibration is one blob (P105).
 * n1spi_reads: frames are read the way AppleMultitouchN1SPI reads them
 * (N41/N42) rather than AppleMultitouchZ2SPI: an empty answer advances the
 * sequence too, and a failed exchange is retried up to five times, each
 * primed with a second length query.
 * z2_bootloader: the controller is a plain Z2 (the iPad 2's Z2F13), booted
 * the way AppleMultitouchZ2SPI's MTSPIBootloader_Z2 does it rather than the
 * N1 way: enable_download held from before the reset until EXECUTE, the Z2
 * calibration sequence, and no wake command after EXECUTE.
 * n94_calib: performCalibSeq of an N1 bootloader over a Z2 (the iPhone 4S's
 * N1F56): the FLL M value goes to 0x1000300c rather than 0x10003060 and
 * clk32 is not enabled at 0x10003518.
 * cs_delay_us: once the controller runs, the wait either side of a
 * transfer when the device tree gives no cs-setup/cs-hold; 0 keeps the
 * 1 ms the boot needs.
 */
struct hx_touch_variant {
    bool raw_packet;
    bool n1spi_reads;
    bool z2_bootloader;
    bool n94_calib;
    unsigned int cs_delay_us;
};

/*
 * A stalled controller the kernel boots is restarted HXT_RESTART_DELAY_MS
 * later, at most HXT_RESTARTS times within HXT_RESTART_WINDOW; past that it
 * is left off, so a controller that never recovers is not power-cycled
 * forever.
 */
#define HXT_RESTARTS            6
#define HXT_RESTART_WINDOW      (60 * HZ)
#define HXT_RESTART_DELAY_MS    1000

struct hx_touch_data {
    struct mutex mutex;
    struct rw_semaphore misc_sem;
    struct kref ref;
    struct clk *clk;
    struct spi_device *spi;
    struct miscdevice misc_dev;
    struct gpio_desc *gpiod_reset;
    struct gpio_desc *gpiod_cs;
    struct gpio_desc *gpiod_irq;
    struct gpio_desc *gpiod_dl;
    struct input_dev *input_dev;
    struct regulator *regu_hv;
    struct regulator *regu_core;
    struct regulator *regu_pmuclk;
    struct completion irq_done;
    struct delayed_work boot_work;
    struct delayed_work lost_work;
    unsigned lost_frame;
    struct work_struct drain_work;
    bool recovering;
    unsigned long restart_times[HXT_RESTARTS];
    unsigned restart_next, restart_count;
    const char *firmware_name;
    bool raw_packet;
    bool n1spi_reads;
    bool z2_bootloader;
    bool n94_calib;
    unsigned int cs_delay_us;
    u32 ref_clk_div;
    u32 execute_addr;
    u32 cal_addr;
    u32 fll_mval;
    u8 scan_start[4];
    bool powered;
    bool removed;
    bool suspended;
    bool z2_gen1;		/* in-kernel Z2 (GEN_1) boot from firmware-name */
    u32 generation;
    int misc_dev_inuse;
    int ready;
    int virq;
    u8 tx_data[MAX_DATA_CHUNK];
    u8 rx_data[MAX_DATA_CHUNK];
    unsigned rx_size, rx_rdptr;
    struct hxt_metrics metrics;
    struct touchscreen_properties prop;
    unsigned read_tag;
    unsigned nirq, nxfer, nbytes, nframes, nretries;
};

#define miscdev_to_hxt(md) container_of(md, struct hx_touch_data, misc_dev)

#define HXT_MAX_SLOTS           10
#define HXT_LOST_FRAME_MS       200

static void hx_touch_free(struct kref *ref)
{
	kfree(container_of(ref, struct hx_touch_data, ref));
}

static void hx_touch_put(void *data)
{
	struct hx_touch_data *hxt = data;

	kref_put(&hxt->ref, hx_touch_free);
}

/* A frame's payload, as P105's digitizer sends it and iOS 8.4.1 reads it
 * (logs/ios-mtlog1.txt; docs/research/p105-z2-boot.md): [16] is the number
 * of touches, and from [24] each touch is 30 bytes -- [0] id, [1] state,
 * [4..5] x, [6..7] y (signed, the units of report d9's surface), [12..13]
 * and [14..15] the major and minor width, [16..17] the angle.  States are
 * Apple's path stages: 3 make-touch and 4 touching mean a finger on the
 * glass, anything else is on its way off.  There are no frames without a
 * finger: the last one of a touch carries its lift.
 *
 * The iPad 2's Z2F13 (family 0x13) sends 28 bytes a touch: frames of
 * 24 + 28 n bytes, seen on the K93 2026-11-09, which the 30-byte stride
 * rejected outright.  The record is taken to be the same one without its
 * last field, so the stride comes from the frame and the offsets stay (iOS
 * 8.4.1's Z2F13 firmware sends the 30-byte one again); the first frames with
 * touches are dumped once, with dynamic debug on, so that can be checked. */
static void hx_touch_process_report(struct hx_touch_data *hxt, u8 *data, unsigned len)
{
    static unsigned dumped;
    unsigned ntouch, i, finger, state, down, stride;
    u8 *touch;
    long long posx, posy;
    unsigned widthm, widthu;
    s16 angle;
    int slot;

    if(len < 24) {
        input_mt_sync_frame(hxt->input_dev);
        input_sync(hxt->input_dev);
        return;
    }

    ntouch = data[16];
    stride = ntouch ? (len - 24) / ntouch : 30;
    stride = stride >= 30 ? 30 : 28;
    if(len < 24 + ntouch * stride) {
        dev_warn_ratelimited(&hxt->spi->dev, "frame too short for %u touches (%u bytes)\n", ntouch, len);
        return;
    }
    if(ntouch && dumped < 6) {
        dumped++;
        dev_dbg(&hxt->spi->dev, "frame, %u touch(es) of %u bytes: %*ph\n",
                ntouch, stride, min(len, 24u), data);
        for(i = 0; i < ntouch && i < 2; i++)
            dev_dbg(&hxt->spi->dev, "  touch %u: %*ph\n", i, stride, data + 24 + stride * i);
    }

    for(i=0; i<ntouch; i++) {
        touch = data + 24 + stride * i;
        finger = touch[0];
        state = touch[1];
        down = state == 3 || state == 4;
        posx = (s16)(touch[4] | ((unsigned)touch[5] << 8));
        posy = (s16)(touch[6] | ((unsigned)touch[7] << 8));
        widthm = touch[12] | ((unsigned)touch[13] << 8);
        widthu = touch[14] | ((unsigned)touch[15] << 8);
        angle = touch[16] | ((unsigned)touch[17] << 8);

        hxt_trace(hxt, "touch id %u state %u x %lld y %lld w %u/%u\n",
                  finger, state, posx, posy, widthm, widthu);

        {
            const s64 spanx = (s64)hxt->metrics.right - hxt->metrics.left;
            const s64 spany = (s64)hxt->metrics.bottom - hxt->metrics.top;

            if (spanx <= 0 || spany <= 0)
                continue;
            if (hxt->z2_bootloader) {
                s64 numx = (s64)HXT_ABS_MAX_Z2 * (posx - hxt->metrics.left);
                s64 numy = (s64)HXT_ABS_MAX_Z2 * (posy - hxt->metrics.top);

                posx = div64_s64(numx >= 0 ? numx + spanx / 2 : numx - spanx / 2, spanx);
                posy = div64_s64(numy >= 0 ? numy + spany / 2 : numy - spany / 2, spany);
                posx = clamp_val(posx, 0, HXT_ABS_MAX_Z2);
                posy = clamp_val(posy, 0, HXT_ABS_MAX_Z2);
            } else {
                posx = div64_s64((s64)HXT_ABS_MAX_LEGACY * (posx - hxt->metrics.left), spanx);
                posy = div64_s64((s64)HXT_ABS_MAX_LEGACY * (posy - hxt->metrics.top), spany);
                posx = clamp_val(posx, 0, HXT_ABS_MAX_LEGACY);
                posy = clamp_val(posy, 0, HXT_ABS_MAX_LEGACY);
            }
        }
        angle = 0x4000 - angle;

        slot = input_mt_get_slot_by_key(hxt->input_dev, finger);
        if(slot < 0)
            continue;
        input_mt_slot(hxt->input_dev, slot);
        input_mt_report_slot_state(hxt->input_dev, MT_TOOL_FINGER, down);
        if(down) {
            /* the panel's y grows bottom to top -- touchscreen-inverted-y */
            touchscreen_report_pos(hxt->input_dev, &hxt->prop, posx, posy, true);
            input_report_abs(hxt->input_dev, ABS_MT_WIDTH_MAJOR, widthm);
            input_report_abs(hxt->input_dev, ABS_MT_WIDTH_MINOR, widthu);
            input_report_abs(hxt->input_dev, ABS_MT_ORIENTATION, angle);
        }
    }

    input_mt_sync_frame(hxt->input_dev);
    input_sync(hxt->input_dev);
}

static u16 hx_touch_sum16(const u8 *p, unsigned n)
{
    u16 s = 0;

    while(n--)
        s += *p++;
    return s;
}

static void hx_touch_cs_delay(struct hx_touch_data *hxt)
{
	unsigned int d = hxt->cs_delay_us;

	if (d && READ_ONCE(hxt->ready)) {
		if (d <= 50)
			udelay(d);
		else
			usleep_range(d, d + 20);
	} else {
		usleep_range(1000, 1200);
	}
}

/* One chip-select window, n bytes each way -- z2-boot's xfer(), whose
 * 1 ms either side of the transfer the chip has been happy with while it
 * boots. */
static int hx_touch_xfer(struct hx_touch_data *hxt, const u8 *tx, u8 *rx, unsigned n)
{
    struct spi_transfer xfer = { .tx_buf = tx, .rx_buf = rx, .len = n };
    int ret, cs_ret;

    ret = gpiod_direction_output(hxt->gpiod_cs, 0);
    if (ret)
        return ret;
    if (hxt->spi->cs_setup.value)
        spi_delay_exec(&hxt->spi->cs_setup, &xfer);
    else
        hx_touch_cs_delay(hxt);
    ret = spi_sync_transfer(hxt->spi, &xfer, 1);
    if (hxt->spi->cs_hold.value)
        spi_delay_exec(&hxt->spi->cs_hold, &xfer);
    cs_ret = gpiod_direction_output(hxt->gpiod_cs, 1);
    if (!hxt->spi->cs_hold.value)
        hx_touch_cs_delay(hxt);
    return ret ?: cs_ret;
}

#define Z2_MAX_PACKET   1944    /* device info e2: 0x798 */

/* A frame, the way AppleMultitouchZ2SPI reads one (12H321: result length
 * 0x80605be0, result data 0x80605d5c), which the old read -- a 16-byte
 * header, then the rest with no command and no checksum, frames capped at
 * 326 bytes -- was not:
 *   eb seq 00.. csum16([0..13]) at [14..15]    -> eX LL.. csum at [14..15]
 *   eb seq 01 00.. csum16([0..13]) at the end, LL + 5 bytes
 *                                              -> ea seq LL hcsum payload csum
 * the first five answer bytes sum to 0, the payload's sum16 is in the last
 * two; seq goes 1, 2, 1, ... after each good read.  -ENOENT: nothing to read. */
static int hx_touch_read_report(struct hx_touch_data *hxt)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    unsigned seq = 1 + hxt->read_tag, len, n, plen, tries;
    u16 s;
    int ret;

    /* A query answered with a length, then the data answered with the
     * status again (e1 38 00 eb 01 ..: the chip still on the query) is a
     * frame not ready yet -- ask for the length again and read again, as
     * AppleMultitouchZ2SPI does after a failed read (its +0x823). */
    for(tries = 0; tries < 4; tries++) {
        memset(q, 0, 16);
        q[0] = 0xeb;
        q[1] = seq;
        s = hx_touch_sum16(q, 14);
        q[14] = s;
        q[15] = s >> 8;
        ret = hx_touch_xfer(hxt, q, r, 16);
        if(ret)
            return ret;
        hxt_trace(hxt, "q %u: %16ph\n", seq, r);
        if((r[0] & 0xf0) != 0xe0 || (r[14] | r[15] << 8) != hx_touch_sum16(r, 14))
            continue;
        len = r[1] | r[2] << 8;
        if(!len)
            return -ENOENT;
        if(len > Z2_MAX_PACKET) {
            dev_warn_ratelimited(&hxt->spi->dev, "result length %u, more than %u\n", len, Z2_MAX_PACKET);
            return -EIO;
        }

        n = len + 5;
        memset(q, 0, n);
        q[0] = 0xeb;
        q[1] = seq;
        q[2] = 1;
        s = hx_touch_sum16(q, 14);
        q[n - 2] = s;
        q[n - 1] = s >> 8;
        ret = hx_touch_xfer(hxt, q, r, n);
        if(ret)
            return ret;
        hxt_trace(hxt, "d %u: %16ph (%u)\n", seq, r, n);
        if(r[0] == 0xea || r[0] == 0xeb) {
            /* A good header longer than what was asked for: the frame grew
             * between the length and the read, a finger arriving (ea 02 b0
             * 00 64 when 61 bytes were asked, iPad3,3 2026-12-02).  Ask for
             * the length again rather than drop the frame. */
            plen = r[2] | r[3] << 8;
            if(tries < 3 && r[1] == seq && plen + 5 > n &&
               !((r[0] + r[1] + r[2] + r[3] + r[4]) & 0xff)) {
                hxt->nretries++;
                continue;
            }
            break;
        }
        hxt->nretries++;
    }
    if(tries == 4) {
        dev_warn_ratelimited(&hxt->spi->dev, "no frame after 4 tries: %5ph\n", r);
        return -EIO;
    }

    plen = r[2] | r[3] << 8;
    if(r[1] != seq || ((r[0] + r[1] + r[2] + r[3] + r[4]) & 0xff) || plen < 2 || plen + 5 > n) {
        dev_warn_ratelimited(&hxt->spi->dev, "bad frame header %5ph (asked %u)\n", r, n);
        return -EIO;
    }
    if(hx_touch_sum16(r + 5, plen - 2) != (r[plen + 3] | r[plen + 4] << 8)) {
        dev_warn_ratelimited(&hxt->spi->dev, "bad frame checksum (%u bytes)\n", plen);
        return -EIO;
    }
    hxt->read_tag = !hxt->read_tag;
    hxt->nframes++;
    hx_touch_process_report(hxt, r + 5, plen - 2);
    return 0;
}

static int hx_touch_query_length(struct hx_touch_data *hxt, u8 seq)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    int ret;

    memset(q, 0, 16);
    q[0] = 0xeb;
    q[1] = seq;
    put_unaligned_le16(hx_touch_sum16(q, 14), q + 14);
    ret = hx_touch_xfer(hxt, q, r, 16);
    if(ret)
        return ret;
    if((r[0] & 0xf0) != 0xe0 || get_unaligned_le16(r + 14) != hx_touch_sum16(r, 14))
        return -EBADMSG;
    return get_unaligned_le16(r + 1);
}

static int hx_touch_n1spi_read_report(struct hx_touch_data *hxt, u8 seq, bool retry)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data, query[16];
    unsigned n, plen;
    int len, ret;

    /* After a failed exchange iOS primes the pipeline with a second
     * same-sequence length command (0x80717c10). */
    if(retry) {
        len = hx_touch_query_length(hxt, seq);
        if(len < 0)
            return len;
    }
    len = hx_touch_query_length(hxt, seq);
    if(len <= 0 || len > Z2_MAX_PACKET) {
        hxt_trace(hxt, "q %u: %16ph (length %d)\n", seq, r, len);
        if(len > Z2_MAX_PACKET)
            return -EMSGSIZE;
        return len;     /* zero is a successful, empty exchange */
    }

    /* A normal N1 read goes straight from the length to the payload: the
     * iOS handler sleeps here only when a host command asks for a delay.
     * hx_touch_xfer still waits 1 ms on boards without CS timings. */
    memcpy(query, r, sizeof(query));

    n = len + 5;
    memset(q, 0, n);
    q[0] = 0xeb;
    q[1] = seq;
    q[2] = 1;
    put_unaligned_le16(hx_touch_sum16(q, 3), q + n - 2);
    ret = hx_touch_xfer(hxt, q, r, n);
    if(ret)
        return ret;

    /* Keep printk outside the query-to-data interval. */
    hxt_trace(hxt, "q %u: %16ph d: %*ph (%u)\n", seq, query, min(n, 16u), r, n);
    plen = get_unaligned_le16(r + 2);
    if((r[0] != 0xea && r[0] != 0xeb) || r[1] != seq ||
       (hx_touch_sum16(r, 5) & 0xff) || plen < 2 || plen + 5 > n)
        return -EBADMSG;
    if(hx_touch_sum16(r + 5, plen - 2) != get_unaligned_le16(r + plen + 3))
        return -EBADMSG;

    hx_touch_process_report(hxt, r + 5, plen - 2);
    hxt->nframes++;
    return 1;
}

static int hx_touch_n1spi_next_report(struct hx_touch_data *hxt)
{
    int ret, attempt;

    /* Host IRQ 0x807172f4 supplies five retries. 0x80717cfa waits 1 ms
     * before retrying. A valid zero length also advances the sequence. */
    for(attempt = 0; attempt <= 5; attempt++) {
        if(attempt) {
            hxt->nretries++;
            usleep_range(1000, 1200);
        }
        ret = hx_touch_n1spi_read_report(hxt, 1 + hxt->read_tag, attempt != 0);
        if(ret >= 0) {
            hxt->read_tag = !hxt->read_tag;
            break;
        }
    }
    return ret;
}

/* One frame: 1 a frame, 0 nothing to read, < 0 a failed read. */
static int hx_touch_read_one(struct hx_touch_data *hxt)
{
    int ret;

    if(hxt->n1spi_reads)
        return hx_touch_n1spi_next_report(hxt);
    ret = hx_touch_read_report(hxt);
    if(ret == -ENOENT)
        return 0;
    return ret ?: 1;
}

/* Lift every contact: a finger down when the frames stopped stays down. */
static void hx_touch_lift_all(struct hx_touch_data *hxt)
{
    int slot;

    for(slot = 0; slot < HXT_MAX_SLOTS; slot++) {
        input_mt_slot(hxt->input_dev, slot);
        input_mt_report_slot_inactive(hxt->input_dev);
    }
    input_mt_sync_frame(hxt->input_dev);
    input_sync(hxt->input_dev);
}

/* Whether one more restart fits in the budget. */
static bool hx_touch_restart_admit(struct hx_touch_data *hxt)
{
    unsigned long now = jiffies;

    if(hxt->restart_count == HXT_RESTARTS &&
       time_before(now, hxt->restart_times[hxt->restart_next] + HXT_RESTART_WINDOW))
        return false;
    hxt->restart_times[hxt->restart_next] = now;
    hxt->restart_next = (hxt->restart_next + 1) % HXT_RESTARTS;
    if(hxt->restart_count < HXT_RESTARTS)
        hxt->restart_count++;
    return true;
}

/* Called with the mutex held: boot the controller again, within the budget. */
static void hx_touch_schedule_restart(struct hx_touch_data *hxt, int ret)
{
    if(READ_ONCE(hxt->removed))
        return;
    if(!hx_touch_restart_admit(hxt)) {
        hxt->recovering = false;
        dev_err(&hxt->spi->dev,
                "touch controller stalled again (%d): %u restarts within %u s, leaving it off\n",
                ret, HXT_RESTARTS, HXT_RESTART_WINDOW / HZ);
        return;
    }
    hxt->recovering = true;
    schedule_delayed_work(&hxt->boot_work, msecs_to_jiffies(HXT_RESTART_DELAY_MS));
}

/*
 * Called with the mutex held when ATTN is still asserted after a batch of
 * failed or empty reads.  The interrupt is on ATTN's falling edge, so no
 * frame would ever be read again: lift every contact and, on a board whose
 * controller the kernel boots, restart it.  A controller that user space
 * boots (no firmware-name) is left to it.
 */
static void hx_touch_stalled(struct hx_touch_data *hxt, int ret)
{
    hx_touch_lift_all(hxt);
    if(!hxt->firmware_name || READ_ONCE(hxt->suspended)) {
        dev_warn_ratelimited(&hxt->spi->dev, "frame stalled (%d, %5ph)\n",
                             ret, hxt->rx_data);
        return;
    }
    if(!hxt->recovering)
        dev_warn(&hxt->spi->dev, "frame stalled (%d, %5ph), restarting the controller\n",
                 ret, hxt->rx_data);
    hxt->ready = 0;
    hx_touch_schedule_restart(hxt, ret);
}

/* Read while ATTN stays asserted: the interrupt is on its falling edge, and
 * a frame left unread leaves the line low with no edge to come -- which is
 * also why a failed read does not end the loop while the line is down.
 * Called with the mutex held. */
static void hx_touch_read_all_reports(struct hx_touch_data *hxt)
{
    int i, ret = 0;

    for(i = 0; i < 16; i++) {
        ret = hx_touch_read_one(hxt);
        if(ret < 0) {
            hxt->lost_frame = hxt->nframes;
            mod_delayed_work(system_wq, &hxt->lost_work, msecs_to_jiffies(HXT_LOST_FRAME_MS));
        }
        if(gpiod_get_value(hxt->gpiod_irq) <= 0)
            return;
        if(ret <= 0)
            usleep_range(1000, 2000);
    }

    if(READ_ONCE(hxt->removed))
        return;
    if(ret > 0) {
        /* A full batch of good frames: go on from work, as a still
         * asserted ATTN brings no new edge. */
        schedule_work(&hxt->drain_work);
        return;
    }
    hx_touch_stalled(hxt, ret);
}

static void hx_touch_drain_work(struct work_struct *work)
{
    struct hx_touch_data *hxt = container_of(work, struct hx_touch_data, drain_work);

    guard(mutex)(&hxt->mutex);
    if(!READ_ONCE(hxt->removed) && !READ_ONCE(hxt->suspended) && hxt->ready && gpiod_get_value(hxt->gpiod_irq) > 0)
        hx_touch_read_all_reports(hxt);
}

/* A frame lost on the bus may have been a touch's last, the one that
 * carries its lift, and no frame follows once every finger is off: its
 * contact would stay down, and a shell waiting for it to end ignores every
 * touch after.  If no good frame came within HXT_LOST_FRAME_MS of a failed
 * read, lift them all; a finger still down comes back with the next frame. */
static void hx_touch_lost_work(struct work_struct *work)
{
    struct hx_touch_data *hxt = container_of(to_delayed_work(work),
                                             struct hx_touch_data, lost_work);

    mutex_lock(&hxt->mutex);
    if(hxt->nframes == hxt->lost_frame) {
        hx_touch_lift_all(hxt);
        dev_dbg(&hxt->spi->dev, "frame lost, contacts lifted\n");
    }
    mutex_unlock(&hxt->mutex);
}

static void hx_touch_cancel_lost(void *data)
{
    struct hx_touch_data *hxt = data;

    cancel_delayed_work_sync(&hxt->lost_work);
}

static irqreturn_t hx_touch_irq_handler(int irq, void *dev_id)
{
    struct hx_touch_data *hxt = dev_id;

    mutex_lock(&hxt->mutex);

    hxt->nirq++;
    hxt_trace(hxt, "ATTN #%u, %s\n", hxt->nirq, hxt->ready ? "reading reports" : "boot phase");
    if(hxt->ready) {
        if(!READ_ONCE(hxt->suspended))
            hx_touch_read_all_reports(hxt);
    } else
        complete(&hxt->irq_done);

    mutex_unlock(&hxt->mutex);

    return IRQ_HANDLED;
}

static int hx_touch_power_on(struct hx_touch_data *hxt)
{
	int ret;

	/* ADT function-clock_enable-pmu, on boards that use the PMU clock. */
	if (hxt->regu_pmuclk) {
		ret = regulator_enable(hxt->regu_pmuclk);
		if (ret)
			return ret;
		usleep_range(5000, 6000);
	}

	ret = regulator_enable(hxt->regu_hv);
	if (ret)
		goto disable_pmuclk;
	usleep_range(5000, 6000);

	ret = regulator_enable(hxt->regu_core);
	if (ret)
		goto disable_hv;
	usleep_range(5000, 6000);

	ret = gpiod_direction_output(hxt->gpiod_reset, 0);
	if (ret)
		goto disable_core;
	ret = gpiod_direction_output(hxt->gpiod_cs, 1);
	if (ret)
		goto disable_core;
	ret = clk_prepare_enable(hxt->clk);
	if (ret)
		goto disable_core;
	usleep_range(2000, 2500);

	mutex_lock(&hxt->mutex);
	hxt->read_tag = 0;
	hxt->nirq = hxt->nxfer = hxt->nbytes = hxt->nframes = hxt->nretries = 0;
	hxt->powered = true;
	mutex_unlock(&hxt->mutex);
	enable_irq(hxt->virq);
	return 0;

disable_core:
	regulator_disable(hxt->regu_core);
disable_hv:
	regulator_disable(hxt->regu_hv);
disable_pmuclk:
	if (hxt->regu_pmuclk)
		regulator_disable(hxt->regu_pmuclk);
	return ret;
}

static void hx_touch_power_off(struct hx_touch_data *hxt)
{
	disable_irq(hxt->virq);
	if (hxt->gpiod_dl)
		gpiod_direction_output(hxt->gpiod_dl, 0);
	gpiod_direction_output(hxt->gpiod_reset, 0);
	usleep_range(2000, 2500);
	gpiod_direction_output(hxt->gpiod_cs, 0);

	clk_disable_unprepare(hxt->clk);

	usleep_range(2000, 2500);
	regulator_disable(hxt->regu_core);
	usleep_range(2000, 2500);
	regulator_disable(hxt->regu_hv);
	if (hxt->regu_pmuclk) {
		usleep_range(2000, 2500);
		regulator_disable(hxt->regu_pmuclk);
	}

	hxt->rx_size = hxt->rx_rdptr = 0;
	hxt->ready = 0;
	hxt->powered = false;
}

static int hx_touch_reset(struct hx_touch_data *hxt)
{
	int ret;

	ret = gpiod_direction_output(hxt->gpiod_cs, 1);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = gpiod_direction_output(hxt->gpiod_reset, 0);
	if (ret)
		return ret;
	usleep_range(2000, 2500);
	return gpiod_direction_output(hxt->gpiod_reset, 1);
}

static int hx_touch_misc_dev_open(struct inode *inode, struct file *filp)
{
	struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
	int ret;

	guard(rwsem_write)(&hxt->misc_sem);
	if (hxt->misc_dev_inuse)
		return -EBUSY;

	ret = hx_touch_power_on(hxt);
	if (ret)
		return ret;
	hxt->misc_dev_inuse = 1;
	kref_get(&hxt->ref);
	return 0;
}

static int hx_touch_misc_dev_release(struct inode *inode, struct file *filp)
{
	struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);

	down_write(&hxt->misc_sem);
	if (!READ_ONCE(hxt->removed))
		hx_touch_power_off(hxt);
	hxt->misc_dev_inuse = 0;
	up_write(&hxt->misc_sem);
	hx_touch_put(hxt);
	return 0;
}

static ssize_t hx_touch_misc_dev_write(struct file *filp, const char __user *udata, size_t sz, loff_t *offp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    struct spi_transfer xfer = { 0 };
    unsigned long retsz;
    int ret;

    guard(rwsem_read)(&hxt->misc_sem);
    if (READ_ONCE(hxt->removed))
        return -ENODEV;

    mutex_lock(&hxt->mutex);
    if(hxt->ready) {
        mutex_unlock(&hxt->mutex);
        return -EINVAL;
    }

    if(sz > MAX_DATA_CHUNK || sz + hxt->rx_size > MAX_DATA_CHUNK) {
        mutex_unlock(&hxt->mutex);
        return -ENOSPC;
    }

    retsz = copy_from_user(hxt->tx_data, udata, sz);
    if(retsz) {
        mutex_unlock(&hxt->mutex);
        return -EFAULT;
    }

    xfer.tx_buf = hxt->tx_data;
    xfer.rx_buf = hxt->rx_data + hxt->rx_size;
    xfer.len = sz;
    ret = spi_sync_transfer(hxt->spi, &xfer, 1);
    if(ret < 0) {
        dev_warn(&hxt->spi->dev, "spi_sync_transfer returned %d.\n", ret);
        mutex_unlock(&hxt->mutex);
        return ret;
    }

    /* The commands hx-touchd sends once the firmware is in (0xE1..0xEE, 16
     * bytes each) and what comes back; the upload itself is only counted. */
    if(sz == 16 && hxt->tx_data[0] >= 0xE0)
        hxt_trace(hxt, "cmd %16ph -> %16ph\n", hxt->tx_data, hxt->rx_data + hxt->rx_size);
    else {
        hxt->nxfer++;
        hxt->nbytes += sz;
    }

    hxt->rx_size += sz;
    mutex_unlock(&hxt->mutex);
    return sz;
}

static ssize_t hx_touch_misc_dev_read(struct file *filp, char __user *udata, size_t sz, loff_t *offp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    unsigned long ret;

    guard(rwsem_read)(&hxt->misc_sem);
    if (READ_ONCE(hxt->removed))
        return -ENODEV;

    mutex_lock(&hxt->mutex);
    if(hxt->ready) {
        mutex_unlock(&hxt->mutex);
        return -EINVAL;
    }

    if(sz > hxt->rx_size - hxt->rx_rdptr)
        sz = hxt->rx_size - hxt->rx_rdptr;
    if(!sz) {
        mutex_unlock(&hxt->mutex);
        return 0;
    }

    ret = copy_to_user(udata, hxt->rx_data + hxt->rx_rdptr, sz);
    if(ret) {
        mutex_unlock(&hxt->mutex);
        return -EFAULT;
    }

    hxt->rx_rdptr += sz;
    if(hxt->rx_rdptr >= hxt->rx_size)
        hxt->rx_size = hxt->rx_rdptr = 0;
    mutex_unlock(&hxt->mutex);
    return sz;
}

static long hx_touch_misc_dev_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    unsigned long timeout;
    int ret;

    guard(rwsem_read)(&hxt->misc_sem);
    if (READ_ONCE(hxt->removed))
        return -ENODEV;

    switch(cmd) {
    case HXT_IOC_SET_CS:
        if(hxt->ready)
            return -EINVAL;
        gpiod_direction_output(hxt->gpiod_cs, !arg);
        return 0;
    case HXT_IOC_SET_DL:
        /* 1 asserts enable_download, like SET_CS; the line's polarity
         * is the DT's (active-low on J1). */
        if(hxt->ready)
            return -EINVAL;
        if(!hxt->gpiod_dl)
            return -ENODEV;
        gpiod_direction_output(hxt->gpiod_dl, !!arg);
        return 0;
    case HXT_IOC_RESET:
        mutex_lock(&hxt->mutex);
        hxt->ready = 0;
        ret = hx_touch_reset(hxt);
        mutex_unlock(&hxt->mutex);
        return ret;
    case HXT_IOC_READY:
        if(hxt->ready)
            return -EINVAL;
        gpiod_direction_output(hxt->gpiod_cs, 1);
        if(hxt->gpiod_dl)
            gpiod_direction_output(hxt->gpiod_dl, 0);

        mutex_lock(&hxt->mutex);
        hxt_trace(hxt, "READY after %u ATTN, %u other transfers (%u bytes); metrics x %d..%d y %d..%d\n",
                  hxt->nirq, hxt->nxfer, hxt->nbytes, hxt->metrics.left, hxt->metrics.right,
                  hxt->metrics.top, hxt->metrics.bottom);
        hxt->ready = 1;
        hx_touch_read_all_reports(hxt);
        mutex_unlock(&hxt->mutex);
        return 0;
    case HXT_IOC_SETUP_IRQ: {
        guard(mutex)(&hxt->mutex);
        if (READ_ONCE(hxt->removed))
            return -ENODEV;
        if (hxt->ready)
            return -EINVAL;
        reinit_completion(&hxt->irq_done);
        return 0;
    }
    case HXT_IOC_WAIT_IRQ:
        if(hxt->ready)
            return -EINVAL;
        timeout = msecs_to_jiffies(arg);
        timeout = wait_for_completion_timeout(&hxt->irq_done, timeout);
        if (READ_ONCE(hxt->removed))
            return -ENODEV;
        return timeout ? 0 : -EAGAIN;
    case HXT_IOC_METRICS:
        mutex_lock(&hxt->mutex);
        if(hxt->ready) {
            mutex_unlock(&hxt->mutex);
            return -EINVAL;
        }
        if(copy_from_user(&hxt->metrics, (void __user *)arg, sizeof(hxt->metrics))) {
            mutex_unlock(&hxt->mutex);
            return -EFAULT;
        }
        if(hxt->metrics.left == hxt->metrics.right) {
            hxt->metrics.left = 0;
            hxt->metrics.right = 10000;
        }
        if(hxt->metrics.top == hxt->metrics.bottom) {
            hxt->metrics.top = 0;
            hxt->metrics.bottom = 10000;
        }
        mutex_unlock(&hxt->mutex);
        return 0;
    }
    return -ENOTTY;
}

static const struct file_operations hx_touch_misc_dev_fops = {
    .owner = THIS_MODULE,
    .open = hx_touch_misc_dev_open,
    .release = hx_touch_misc_dev_release,
    .read = hx_touch_misc_dev_read,
    .write = hx_touch_misc_dev_write,
    .unlocked_ioctl = hx_touch_misc_dev_ioctl,
};

/*
 * N1 bring-up adapted from rzxvx's z2-boot (Project Cascadia, GPL-2.0),
 * which follows the AppleMultitouchN1SPI trace from iOS 8.4.1 on P105, and
 * its MTSPIBootloader_Z2 options for the iPad 2's Z2F13 (z2_bootloader).
 * Load the preconstructed HBPP packet and the optional per-panel MtCl,
 * calibrate and start the firmware, then hand ATTN to the report reader.
 */
static int hx_touch_decode_mtprops(const struct firmware *fw, u8 **packet)
{
	static const char key[] = "<key>Constructed Firmware</key>";
	static const char data[] = "<data>";
	const char *p = (const char *)fw->data, *end = p + fw->size;
	const char *close;
	char *encoded;
	u8 *decoded;
	int len = 0;

	if (fw->size > SZ_128K)
		return -EFBIG;

	p = strnstr(p, key, fw->size);
	if (!p)
		return -EINVAL;
	p += sizeof(key) - 1;
	while (p < end && isspace(*p))
		p++;
	if (end - p < sizeof(data) - 1 || memcmp(p, data, sizeof(data) - 1))
		return -EINVAL;
	p += sizeof(data) - 1;
	close = strnstr(p, "</data>", end - p);
	if (!close || close == p)
		return -EINVAL;

	encoded = kvmalloc(close - p, GFP_KERNEL);
	if (!encoded)
		return -ENOMEM;
	decoded = kvmalloc(close - p, GFP_KERNEL);
	if (!decoded) {
		kvfree(encoded);
		return -ENOMEM;
	}
	for (; p < close; p++)
		if (!isspace(*p))
			encoded[len++] = *p;
	len = base64_decode(encoded, len, decoded, true, BASE64_STD);
	kvfree(encoded);
	if (len < 16 || memcmp(decoded, "\x18\xe1\x30\x01", 4)) {
		kvfree(decoded);
		return -EINVAL;
	}

	*packet = decoded;
	return len;
}

/* HBPP puts the low halfword first, and bytes within each halfword MSB first. */
static void hx_touch_hbpp_put32(u8 *p, u32 val)
{
	put_unaligned_be16(val, p);
	put_unaligned_be16(val >> 16, p + 2);
}

static int hx_touch_boot_cmd(struct hx_touch_data *hxt, const u8 *cmd, size_t len)
{
	memcpy(hxt->tx_data, cmd, len);
	return hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, len);
}

static void hx_touch_wait_attn(struct hx_touch_data *hxt, unsigned int ms)
{
	/* The reply is valid even if its ATTN edge was missed. */
	if (!wait_for_completion_timeout(&hxt->irq_done, msecs_to_jiffies(ms)))
		dev_dbg(&hxt->spi->dev, "no boot ATTN within %u ms\n", ms);
}

static int hx_touch_hbpp_ack(struct hx_touch_data *hxt)
{
	const u8 cmd[] = { 0x1a, 0xa1 };
	int ret;

	ret = hx_touch_boot_cmd(hxt, cmd, sizeof(cmd));
	if (ret)
		return ret;

	return get_unaligned_be16(hxt->rx_data);
}

static int hx_touch_hbpp_upload(struct hx_touch_data *hxt, const u8 *packet,
			       size_t len)
{
	size_t chunk;
	int ret, cs_ret;

	reinit_completion(&hxt->irq_done);

	/* Match z2-boot: keep GPIO CS asserted across the entire packet. */
	ret = gpiod_direction_output(hxt->gpiod_cs, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1200);
	while (len) {
		chunk = min_t(size_t, len, MAX_DATA_CHUNK);
		memcpy(hxt->tx_data, packet, chunk);
		ret = spi_write(hxt->spi, hxt->tx_data, chunk);
		if (ret)
			break;
		packet += chunk;
		len -= chunk;
	}
	cs_ret = gpiod_direction_output(hxt->gpiod_cs, 1);
	usleep_range(1000, 1200);
	if (ret || cs_ret)
		return ret ?: cs_ret;

	hx_touch_wait_attn(hxt, 200);
	ret = hx_touch_hbpp_ack(hxt);
	if (ret >= 0 && ret != HXT_HBPP_DATA_ACK) {
		dev_err(&hxt->spi->dev, "firmware DATA ack 0x%04x\n", ret);
		return -EIO;
	}
	return ret < 0 ? ret : 0;
}

static int hx_touch_hbpp_cal_data(struct hx_touch_data *hxt,
				 const struct firmware *cal, u32 addr)
{
	const u8 ack[] = { 0x1a, 0xa1 };
	u8 *pkt = hxt->tx_data;
	size_t off = 0, len, padded, i;
	u32 sum;
	int try, ret;

	while (off < cal->size) {
		len = min_t(size_t, cal->size - off, HXT_HBPP_CAL_CHUNK);
		padded = ALIGN(len, 4);
		put_unaligned_be32(0x18e13001, pkt);
		put_unaligned_be16(padded / 4, pkt + 4);
		hx_touch_hbpp_put32(pkt + 6, addr + off);
		put_unaligned_be16(hx_touch_sum16(pkt + 4, 6), pkt + 10);

		sum = 0;
		for (i = 0; i < padded; i += 2) {
			u8 lo = i < len ? cal->data[off + i] : 0;
			u8 hi = i + 1 < len ? cal->data[off + i + 1] : 0;

			pkt[12 + i] = hi;
			pkt[13 + i] = lo;
			sum += hi + lo;
		}
		hx_touch_hbpp_put32(pkt + 12 + padded, sum);
		/* Keep the DATA packet in tx_data in case of retry. */
		memcpy(pkt + padded + 16, ack, sizeof(ack));

		for (try = 0; try < 5; try++) {
			reinit_completion(&hxt->irq_done);
			ret = hx_touch_xfer(hxt, pkt, hxt->rx_data, padded + 16);
			if (ret)
				return ret;
			hx_touch_wait_attn(hxt, 200);
			ret = hx_touch_xfer(hxt, pkt + padded + 16, hxt->rx_data,
					    sizeof(ack));
			if (ret)
				return ret;
			ret = get_unaligned_be16(hxt->rx_data);
			if (ret == HXT_HBPP_DATA_ACK)
				break;
		}
		if (ret != HXT_HBPP_DATA_ACK) {
			dev_err(&hxt->spi->dev, "calibration DATA ack 0x%04x at offset %zu\n",
				ret, off);
			return -EIO;
		}
		off += len;
	}
	return 0;
}

static int hx_touch_hbpp_read(struct hx_touch_data *hxt, u32 addr, u32 *val)
{
	u8 cmd[8] = { 0x1c, 0x73 };
	const u8 ack[] = { 0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1 };
	int ret;

	hx_touch_hbpp_put32(cmd + 2, addr);
	put_unaligned_be16(hx_touch_sum16(cmd + 2, 4), cmd + 6);
	reinit_completion(&hxt->irq_done);
	ret = hx_touch_boot_cmd(hxt, cmd, sizeof(cmd));
	if (ret)
		return ret;
	hx_touch_wait_attn(hxt, 20);
	ret = hx_touch_boot_cmd(hxt, ack, sizeof(ack));
	if (ret)
		return ret;

	*val = (u32)get_unaligned_be16(hxt->rx_data + 4) << 16 |
	       get_unaligned_be16(hxt->rx_data + 2);
	dev_dbg(&hxt->spi->dev, "HBPP read 0x%08x: 0x%08x\n", addr, *val);
	return 0;
}

static int hx_touch_hbpp_write_masked(struct hx_touch_data *hxt, u32 addr,
				      u32 mask, u32 val)
{
	u8 cmd[16] = { 0x1e, 0x33 };
	int ret;

	hx_touch_hbpp_put32(cmd + 2, addr);
	hx_touch_hbpp_put32(cmd + 6, mask);
	hx_touch_hbpp_put32(cmd + 10, val);
	put_unaligned_be16(hx_touch_sum16(cmd + 2, 12), cmd + 14);
	reinit_completion(&hxt->irq_done);
	ret = hx_touch_boot_cmd(hxt, cmd, sizeof(cmd));
	if (ret)
		return ret;
	hx_touch_wait_attn(hxt, 20);
	ret = hx_touch_hbpp_ack(hxt);
	if (ret >= 0 && ret != HXT_HBPP_WRITE_ACK) {
		dev_err(&hxt->spi->dev, "HBPP write 0x%08x ack 0x%04x\n", addr, ret);
		return -EIO;
	}
	return ret < 0 ? ret : 0;
}

static int hx_touch_hbpp_write(struct hx_touch_data *hxt, u32 addr, u32 val)
{
	return hx_touch_hbpp_write_masked(hxt, addr, U32_MAX, val);
}

/* The calibration request that ends both bootloaders' performCalibSeq. */
static int hx_touch_hbpp_calibrate(struct hx_touch_data *hxt)
{
	const u8 calibrate[] = { 0x1f, 0x01 };
	int ret;

	reinit_completion(&hxt->irq_done);
	ret = hx_touch_boot_cmd(hxt, calibrate, sizeof(calibrate));
	if (ret)
		return ret;
	msleep(65);
	hx_touch_wait_attn(hxt, 100);
	ret = hx_touch_hbpp_ack(hxt);
	if (ret < 0)
		return ret;
	dev_dbg(&hxt->spi->dev, "calibration ack 0x%04x\n", ret);
	return 0;
}

/*
 * MTSPIBootloader_Z2::performCalibSeq (iOS 8.4.1, 12H321): unless the
 * controller reads back version 0x5a020028, the FLL M value and three fixed
 * fields, each a masked write; then the calibration request.
 */
static int hx_touch_z2_calibrate(struct hx_touch_data *hxt)
{
	u32 version;
	int i, ret;
	const struct {
		u32 addr, mask, value;
	} regs[] = {
		{ 0x10001c04, 0x1fff, hxt->fll_mval },	/* FLL M value */
		{ 0x10001c08, 0xff0000, 0x840000 },
		{ 0x1000300c, 0x85, 5 },
		{ 0x1000304c, U32_MAX, 0x20 },
	};

	ret = hx_touch_hbpp_read(hxt, 0x10008ffc, &version);
	if (ret)
		return ret;
	if (version != 0x5a020028) {
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			ret = hx_touch_hbpp_write_masked(hxt, regs[i].addr,
							 regs[i].mask,
							 regs[i].value);
			if (ret)
				return ret;
		}
	}
	return hx_touch_hbpp_calibrate(hxt);
}

static int hx_touch_n1_calibrate(struct hx_touch_data *hxt)
{
	u32 version, apu_en;
	int i, n, ret;
	struct {
		u32 addr, value;
	} regs[] = {
		{ hxt->n94_calib ? 0x1000300c : 0x10003060,
		  hxt->fll_mval },		/* FLL M value */
		{ 0x1000305c, hxt->ref_clk_div },		/* reference clock divider */
		{ 0x10003058, 6 },
		{ 0x10003000, 3 },		/* constant calibration */
		{ 0x10003518, 1 },		/* clk32 enable, not on N94 */
	};

	n = ARRAY_SIZE(regs) - (hxt->n94_calib ? 1 : 0);

	ret = hx_touch_hbpp_read(hxt, 0x10008ffc, &version);
	if (ret)
		return ret;
	if (version == 0x434d11a0)
		regs[3].value = 2;
	for (i = 0; i < n; i++) {
		ret = hx_touch_hbpp_write(hxt, regs[i].addr, regs[i].value);
		if (ret)
			return ret;
	}
	ret = hx_touch_hbpp_read(hxt, 0x10003800, &apu_en); /* SPI_APU_EN */
	if (ret)
		return ret;

	return hx_touch_hbpp_calibrate(hxt);
}

static int hx_touch_n1_execute(struct hx_touch_data *hxt)
{
	u8 cmd[12] = { 0x1d, 0x53 };
	int ret;

	hx_touch_hbpp_put32(cmd + 2, hxt->execute_addr);
	hx_touch_hbpp_put32(cmd + 6, 1);
	put_unaligned_be16(hx_touch_sum16(cmd + 2, 8), cmd + 10);
	reinit_completion(&hxt->irq_done);
	ret = hx_touch_boot_cmd(hxt, cmd, sizeof(cmd));
	if (ret)
		return ret;
	/* Held past EXECUTE, a Z2F13 runs its firmware for a moment and falls
	 * back into HBPP: iOS lets enable_download go with the command. */
	if (hxt->z2_bootloader)
		gpiod_direction_output(hxt->gpiod_dl, 0);
	msleep(40);
	hx_touch_wait_attn(hxt, 200);
	return 0;
}

static int hx_touch_n1_get_report(struct hx_touch_data *hxt, u8 opcode,
				  u8 id, u8 len)
{
	u8 cmd[21] = { opcode, id, 0, len };
	unsigned int size = opcode == 0xe7 ? len + 5 : 16;
	u16 sum = opcode + id + len;
	int ret;

	put_unaligned_le16(sum, cmd + 14);
	ret = hx_touch_boot_cmd(hxt, cmd, 16);
	if (ret)
		return ret;

	/* The stage byte is not part of the checksum. */
	cmd[2] = 1;
	cmd[14] = cmd[15] = 0;
	put_unaligned_le16(sum, cmd + size - 2);
	return hx_touch_boot_cmd(hxt, cmd, size);
}

static int hx_touch_n1_set_report(struct hx_touch_data *hxt, u8 id,
				  const u8 *data, u8 len)
{
	u8 cmd[16] = { 0xe4, id, len };
	const u8 status[16] = { [0] = 0xe1, [14] = 0xe1 };
	int ret;

	memcpy(cmd + 3, data, len);
	put_unaligned_le16(hx_touch_sum16(cmd, 14), cmd + 14);
	ret = hx_touch_boot_cmd(hxt, cmd, sizeof(cmd));
	if (ret)
		return ret;
	return hx_touch_boot_cmd(hxt, status, sizeof(status));
}

static void hx_touch_n1_get_bounds(struct hx_touch_data *hxt)
{
	const u8 *r = hxt->rx_data;
	int left, top, right, bottom, width, height;

	if (r[0] != 0xe7 || r[1] != 0xd9 || r[2])
		return;

	width = get_unaligned_le16(r + 3);
	height = get_unaligned_le16(r + 7);
	left = (s16)get_unaligned_le16(r + 11);
	top = (s16)get_unaligned_le16(r + 13);
	right = (s16)get_unaligned_le16(r + 15);
	bottom = (s16)get_unaligned_le16(r + 17);
	if (width <= 0 || height <= 0)
		return;
	if (right <= left || bottom <= top || left <= -width / 4 ||
	    right >= width + width / 4 || top <= -height / 4 ||
	    bottom >= height + height / 4) {
		left = top = 0;
		right = width;
		bottom = height;
	}
	hxt->metrics = (struct hxt_metrics) { left, right, top, bottom };
}

static int hx_touch_n1_start_scan(struct hx_touch_data *hxt)
{
	const u8 wake[16] = { [0] = 0xee, [14] = 0xee };
	const u8 info[16] = { [0] = 0xe2, [14] = 0xe2 };
	const u8 af = 0;
	static const u8 reports[][3] = {
		{ 0xe6, 0xd1, 1 }, { 0xe7, 0xd3, 12 }, { 0xe6, 0xd0, 8 },
		{ 0xe6, 0xa1, 6 }, { 0xe7, 0xd9, 16 },
	};
	int i, ret;

	/* MT_SPI_Z2_WAKE_CMD is the N1's; a Z2 starts with device info. */
	if (!hxt->z2_bootloader) {
		ret = hx_touch_boot_cmd(hxt, wake, sizeof(wake));
		if (ret)
			return ret;
		usleep_range(2000, 2500);
	}
	for (i = 0; i < 2; i++) {
		ret = hx_touch_boot_cmd(hxt, info, sizeof(info));
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(reports); i++) {
		ret = hx_touch_n1_get_report(hxt, reports[i][0], reports[i][1],
					     reports[i][2]);
		if (ret)
			return ret;
	}
	hx_touch_n1_get_bounds(hxt);
	for (i = 0; i < 2; i++) {
		ret = hx_touch_n1_set_report(hxt, 0xbf, hxt->scan_start,
					     sizeof(hxt->scan_start));
		if (ret)
			return ret;
		ret = hx_touch_n1_set_report(hxt, 0xaf, &af, sizeof(af));
		if (ret)
			return ret;
	}
	return 0;
}

/* The bootloader can supply per-unit calibration directly in the DT. */
static int hx_touch_n42_cal(struct hx_touch_data *hxt, const char *prop,
			    const char *name, u32 addr, size_t limit)
{
	struct device *dev = &hxt->spi->dev;
	const struct firmware *file = NULL;
	struct firmware blob = {};
	int len, ret;

	blob.data = of_get_property(dev->of_node, prop, &len);
	if (blob.data && len > 0 && memchr_inv(blob.data, 0, len)) {
		blob.size = len;
	} else {
		ret = firmware_request_nowarn(&file, name, dev);
		if (ret)
			return ret == -ENOENT ? 0 : ret;
		blob = *file;
	}
	if (!blob.size || blob.size > limit)
		ret = -EINVAL;
	else
		ret = hx_touch_hbpp_cal_data(hxt, &blob, addr);
	release_firmware(file);
	return ret;
}

static int hx_touch_n1_boot(struct hx_touch_data *hxt, const u8 *packet,
			    size_t len, const struct firmware *cal)
{
	const u8 hbpp_check[] = {
		0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1,
		0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1,
	};
	int ret;

	/* A Z2F13 enters HBPP only with enable_download asserted through the
	 * reset; it stays asserted until EXECUTE. */
	if (hxt->z2_bootloader) {
		ret = gpiod_direction_output(hxt->gpiod_dl, 1);
		if (ret)
			return ret;
	}

	/* Reset, drive SCLK idle with CS deasserted, then reset again. */
	ret = hx_touch_reset(hxt);
	if (ret)
		return ret;
	memset(hxt->tx_data, 0, 4);
	ret = spi_write(hxt->spi, hxt->tx_data, 4);
	if (ret)
		return ret;
	usleep_range(1000, 1200);

	reinit_completion(&hxt->irq_done);
	ret = hx_touch_reset(hxt);
	if (ret)
		return ret;
	hx_touch_wait_attn(hxt, 500);
	ret = hx_touch_boot_cmd(hxt, hbpp_check, sizeof(hbpp_check));
	if (ret)
		return ret;
	dev_dbg(&hxt->spi->dev, "HBPP check: %16ph\n", hxt->rx_data);
	ret = hx_touch_hbpp_upload(hxt, packet, len);
	if (ret)
		return ret;
	if (hxt->raw_packet) {
		ret = hx_touch_n42_cal(hxt, "apple,z2-prox-cal-blob",
				       "apple/z2-prox-cal.bin", 0x10009600, 128);
		if (ret)
			return ret;
		ret = hx_touch_n42_cal(hxt, "apple,z2-cal-blob", "apple/z2-cal.bin",
				       hxt->cal_addr, 0x600);
		if (ret)
			return ret;
	} else if (cal) {
		ret = hx_touch_hbpp_cal_data(hxt, cal, hxt->cal_addr);
		if (ret)
			return ret;
	}
	if (hxt->z2_bootloader)
		ret = hx_touch_z2_calibrate(hxt);
	else
		ret = hx_touch_n1_calibrate(hxt);
	if (ret)
		return ret;
	ret = hx_touch_n1_execute(hxt);
	if (ret)
		return ret;
	return hx_touch_n1_start_scan(hxt);
}

/*
 * Z2 "GEN_1" boot in the kernel: the Z2 digitizers whose .mtprops carries one
 * "Constructed Firmware" data blob (the iPad 3's J1 and the iPad 4's P103).
 * Ported from Corellium's hx-touchd (projectsandcastle, hx-touchd/hx-touchd.c
 * bootload(), read_report(), write_report(), and hx-touchd/mtfw/mtfw.c's
 * GEN_1 list; GPL-2.0-or-later, Copyright (C) 2020 Corellium LLC), which runs
 * the same sequence from userspace through /dev/hx-touch.
 */
#define Z2_CMD_LAST		0xe1
#define Z2_REP_INFO		0xe3
#define Z2_CTRL_WRITE_SHORT	0xe4
#define Z2_CTRL_READ_SHORT	0xe6
#define Z2_CTRL_READ_LONG	0xe7
#define Z2_WAKE_CMD		0xee
#define Z2_GEN1_CAL_LEN		0x400	/* ADT multi-touch-calibration: syscfg/MtCl/0x400 */

static u32 hx_z2_sum(const u8 *p, size_t n)
{
	u32 sum = 0;

	while (n--)
		sum += *p++;
	return sum;
}

/* One chip-select window that may exceed the buffers: hx-touchd's write()s
 * of up to MAX_DATA_CHUNK, CS held across them. */
static int hx_z2_send(struct hx_touch_data *hxt, const u8 *data, size_t len)
{
	struct spi_transfer xfer = { };
	size_t chunk;
	int ret, cs_ret;

	ret = gpiod_direction_output(hxt->gpiod_cs, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1200);
	while (len) {
		chunk = min_t(size_t, len, MAX_DATA_CHUNK);
		memcpy(hxt->tx_data, data, chunk);
		xfer.tx_buf = hxt->tx_data;
		xfer.rx_buf = hxt->rx_data;
		xfer.len = chunk;
		ret = spi_sync_transfer(hxt->spi, &xfer, 1);
		if (ret)
			break;
		data += chunk;
		len -= chunk;
	}
	cs_ret = gpiod_direction_output(hxt->gpiod_cs, 1);
	return ret ?: cs_ret;
}

/* MTFW_WRITE, and MTFW_WRITE_ACK with its 1a a1 window. */
static int hx_z2_write(struct hx_touch_data *hxt, const u8 *data, size_t len, bool ack)
{
	static const u8 ack_cmd[] = { 0x1a, 0xa1 };
	int ret;

	ret = hx_z2_send(hxt, data, len);
	if (ret || !ack)
		return ret;
	return hx_touch_boot_cmd(hxt, ack_cmd, sizeof(ack_cmd));
}

/* mtfw_item_add_regwr(): 1e 33, address, mask, value, sum. */
static int hx_z2_regwr(struct hx_touch_data *hxt, u32 addr, u32 mask, u32 val)
{
	u8 buf[16];

	put_unaligned_be16(0x1e33, buf);
	hx_touch_hbpp_put32(buf + 2, addr);
	hx_touch_hbpp_put32(buf + 6, mask);
	hx_touch_hbpp_put32(buf + 10, val);
	put_unaligned_be16(hx_z2_sum(buf + 2, 12), buf + 14);
	return hx_z2_write(hxt, buf, sizeof(buf), true);
}

/* mtfw_item_add_calload(): header, halfword-swapped data, sum. */
static int hx_z2_calload(struct hx_touch_data *hxt, u32 addr, const u8 *data, size_t len)
{
	size_t padded = (len + 3) & ~3, i;
	u8 *buf;
	int ret;

	buf = kzalloc(16 + padded, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	hx_touch_hbpp_put32(buf, 0x300118e1);
	put_unaligned_be16((len + 3) >> 2, buf + 4);
	hx_touch_hbpp_put32(buf + 6, addr);
	put_unaligned_be16(hx_z2_sum(buf + 4, 6), buf + 10);
	for (i = 0; i < len; i++)
		buf[12 + (i ^ 1)] = data[i];
	hx_touch_hbpp_put32(buf + 12 + padded, hx_z2_sum(data, len));
	ret = hx_z2_write(hxt, buf, 16 + padded, true);
	kfree(buf);
	return ret;
}

/* send_z2(): a 16-byte command with its little-endian sum in [14..15]. */
static int hx_z2_cmd(struct hx_touch_data *hxt, u8 *cmd, u8 *rsp)
{
	int ret;

	put_unaligned_le16(hx_z2_sum(cmd, 14), cmd + 14);
	memcpy(hxt->tx_data, cmd, 16);
	ret = hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, 16);
	if (!ret && rsp)
		memcpy(rsp, hxt->rx_data, 16);
	return ret;
}

static int hx_z2_read_report(struct hx_touch_data *hxt, u8 rpt, u8 *out, unsigned int *plen)
{
	u8 cmd[16] = { Z2_REP_INFO, rpt }, rsp[16];
	unsigned int len, rlen;
	u8 *pbuf;
	int ret;

	ret = hx_z2_cmd(hxt, cmd, NULL);
	if (!ret)
		ret = hx_z2_cmd(hxt, cmd, rsp);
	if (ret)
		return ret;
	if (rsp[2])
		return -EOPNOTSUPP;
	len = get_unaligned_le16(rsp + 3);
	rlen = min(len, *plen);
	*plen = len;
	if (rlen <= 11) {
		cmd[0] = Z2_CTRL_READ_SHORT;
		ret = hx_z2_cmd(hxt, cmd, NULL);
		if (ret)
			return ret;
		memset(cmd, 0, sizeof(cmd));
		cmd[0] = Z2_CMD_LAST;
		ret = hx_z2_cmd(hxt, cmd, rsp);
		if (!ret)
			memcpy(out, rsp + 3, rlen);
		return ret;
	}
	cmd[0] = Z2_CTRL_READ_LONG;
	put_unaligned_le16(rlen, cmd + 3);
	ret = hx_z2_cmd(hxt, cmd, NULL);
	if (ret)
		return ret;
	pbuf = kzalloc(rlen + 5, GFP_KERNEL);
	if (!pbuf)
		return -ENOMEM;
	/* GEN_1 */
	pbuf[0] = Z2_CTRL_READ_LONG;
	pbuf[1] = rpt;
	pbuf[2] = 1;
	put_unaligned_le16(rlen, pbuf + 3);
	put_unaligned_le16(hx_z2_sum(pbuf, rlen + 3), pbuf + rlen + 3);
	memcpy(hxt->tx_data, pbuf, rlen + 5);
	ret = hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, rlen + 5);
	if (!ret)
		memcpy(out, hxt->rx_data + 3, rlen);
	kfree(pbuf);
	return ret;
}

static int hx_z2_write_report(struct hx_touch_data *hxt, u8 rpt, const u8 *data, unsigned int len)
{
	u8 cmd[16] = { Z2_CTRL_WRITE_SHORT, rpt, len };
	int ret;

	/* 16-byte short command: 3-byte header, up to 11 data bytes, 2-byte sum. */
	if (len > sizeof(cmd) - 3 - 2)
		return -EINVAL;
	memcpy(cmd + 3, data, len);
	ret = hx_z2_cmd(hxt, cmd, NULL);
	if (ret)
		return ret;
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = Z2_CMD_LAST;
	return hx_z2_cmd(hxt, cmd, NULL);
}

/* MTSPIBootloader_Z2 register read: 1c 73, address, sum; the value comes
 * back in the reply to a long ATN_ACK, 1a a1 18 e1 18 e1 18 e1, bytes 2..5. */
static int hx_z2_regrd(struct hx_touch_data *hxt, u32 addr, u32 *val)
{
	static const u8 ack_long[] = { 0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1 };
	u8 buf[8];
	int ret;

	put_unaligned_be16(0x1c73, buf);
	hx_touch_hbpp_put32(buf + 2, addr);
	put_unaligned_be16(hx_z2_sum(buf + 2, 4), buf + 6);
	ret = hx_touch_boot_cmd(hxt, buf, sizeof(buf));
	if (!ret)
		ret = hx_touch_boot_cmd(hxt, ack_long, sizeof(ack_long));
	if (ret)
		return ret;
	*val = get_unaligned_be16(hxt->rx_data + 2) |
	       get_unaligned_be16(hxt->rx_data + 4) << 16;
	return 0;
}

#define Z2_GEN1_VERSION_REG	0x10008ffc
#define Z2_GEN1_VERSION_NOCAL	0x5a020028	/* iOS skips the register writes */
#define Z2_GEN1_FLL_MVAL_ADDR	0x10001c04
#define Z2_GEN1_FLL_MVAL	0x189c		/* "multi-touch,j1" personality */
#define Z2_GEN1_EXECUTE_ADDR	0x10001800

/* iOS 10.2.1 MTSPIBootloader_Z2::bootloadDevice() for multi-touch,j1:
 * calibration, firmware, performCalibSeq(), execute; download mode is
 * dropped after execute, then 40 ms. */
static int hx_z2_gen1_bootload(struct hx_touch_data *hxt, const u8 *packet, size_t len,
			       const u8 *cal, size_t cal_len)
{
	static const u8 hbpp_check[] = {
		0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1,
		0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1,
	};
	static const u8 enter[] = { 0x19, 0xc1 };
	static const u8 start[] = { 0x1f, 0x01 };
	static const u8 ack_cmd[] = { 0x1a, 0xa1 };
	u8 go[12] = { 0x1d, 0x53 };
	u32 version = 0;
	int i, ret;

	/* The Z2F13 bootloader (iPad 3, iPad 4) only enters HBPP with
	 * enable_download asserted around reset and held through the load
	 * (Project Cascadia, j1-a5x.md: driven high or left alone, it never
	 * does).  hx-touchd's devices did not need it. */
	if (hxt->gpiod_dl)
		gpiod_direction_output(hxt->gpiod_dl, 1);

	/* bootload(): reset, 4 idle bytes, reset again and wait for ATTN, 4 bytes
	 * in a CS window. */
	ret = hx_touch_reset(hxt);
	if (ret)
		return ret;
	memset(hxt->tx_data, 0, 4);
	ret = spi_write(hxt->spi, hxt->tx_data, 4);
	if (ret)
		return ret;
	usleep_range(1000, 1200);
	reinit_completion(&hxt->irq_done);
	ret = hx_touch_reset(hxt);
	if (ret)
		return ret;
	hx_touch_wait_attn(hxt, 500);
	memset(hxt->tx_data, 0, 4);
	ret = hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, 4);
	if (ret)
		return ret;

	/* mtfw.c GEN_1 */
	ret = hx_z2_write(hxt, enter, sizeof(enter), false);
	for (i = 0; !ret && i < 3; i++)
		ret = hx_z2_write(hxt, hbpp_check, sizeof(hbpp_check), false);
	if (!ret)
		ret = hx_z2_calload(hxt, hxt->cal_addr ? hxt->cal_addr : 0x10009000, cal, cal_len);
	if (!ret)
		ret = hx_z2_write(hxt, packet, len, true);
	if (ret)
		return ret;

	/* performCalibSeq() */
	ret = hx_z2_regrd(hxt, Z2_GEN1_VERSION_REG, &version);
	if (ret)
		return ret;
	dev_info(&hxt->spi->dev, "Z2: version %08x\n", version);
	if (version != Z2_GEN1_VERSION_NOCAL) {
		ret = hx_z2_regwr(hxt, Z2_GEN1_FLL_MVAL_ADDR, 0x1fff, Z2_GEN1_FLL_MVAL);
		if (!ret)
			ret = hx_z2_regwr(hxt, 0x10001c08, 0x00ff0000, 0x00840000);
		if (!ret)
			ret = hx_z2_regwr(hxt, 0x1000300c, 0x85, 0x05);
		if (!ret)
			ret = hx_z2_regwr(hxt, 0x1000304c, ~0u, 0x20);
		if (ret)
			return ret;
	}
	ret = hx_z2_write(hxt, start, sizeof(start), false);
	if (ret)
		return ret;
	msleep(65);
	ret = hx_touch_boot_cmd(hxt, ack_cmd, sizeof(ack_cmd));
	if (ret)
		return ret;
	dev_info(&hxt->spi->dev, "Z2: start ack %02x %02x\n", hxt->rx_data[0], hxt->rx_data[1]);

	/* execute: 1d 53, address, 00 01 00 00, sum */
	hx_touch_hbpp_put32(go + 2, Z2_GEN1_EXECUTE_ADDR);
	go[7] = 0x01;
	put_unaligned_be16(hx_z2_sum(go + 2, 8), go + 10);
	ret = hx_z2_write(hxt, go, sizeof(go), false);
	if (ret)
		return ret;
	if (hxt->gpiod_dl)
		gpiod_direction_output(hxt->gpiod_dl, 0);
	msleep(40);
	return 0;
}

static int hx_z2_gen1_boot(struct hx_touch_data *hxt, const u8 *packet, size_t len,
			   const u8 *cal, size_t cal_len)
{
	u8 wake[16] = { Z2_WAKE_CMD }, d9[16] = { };
	unsigned int dlen;
	int tries, ret = -EIO;

	for (tries = 0; tries < 4; tries++) {
		ret = hx_z2_gen1_bootload(hxt, packet, len, cal, cal_len);
		if (ret)
			return ret;
		hx_z2_cmd(hxt, wake, NULL);
		dlen = sizeof(d9);
		ret = hx_z2_read_report(hxt, 0xd9, d9, &dlen);
		if (!ret)
			break;
		dev_warn(&hxt->spi->dev, "Z2: no report d9 (%pe), try %d\n", ERR_PTR(ret), tries + 1);
		msleep(1000);
	}
	if (ret)
		return ret;

	mutex_lock(&hxt->mutex);
	if (dlen == 8) {
		/* Z2F13 (iPad 4): the panel size in 0.01 mm, x at [0], y at [4]
		 * (99 39 00 00 cc 4c 00 00 = 147.45 x 196.60 mm); touches come in
		 * the same units from 0. */
		hxt->metrics.left = 0;
		hxt->metrics.right = get_unaligned_le16(d9);
		hxt->metrics.top = 0;
		hxt->metrics.bottom = get_unaligned_le16(d9 + 4);
	} else if (dlen >= 16) {
		hxt->metrics.left = (s16)get_unaligned_le16(d9 + 8);
		hxt->metrics.right = (s16)get_unaligned_le16(d9 + 12);
		hxt->metrics.top = (s16)get_unaligned_le16(d9 + 14);
		hxt->metrics.bottom = (s16)get_unaligned_le16(d9 + 10);
	} else {
		dev_warn(&hxt->spi->dev,
			 "Z2: short report d9 (%u bytes), keeping default metrics\n",
			 dlen);
	}
	if (hxt->metrics.left == hxt->metrics.right) {
		hxt->metrics.left = 0;
		hxt->metrics.right = 10000;
	}
	if (hxt->metrics.top == hxt->metrics.bottom) {
		hxt->metrics.top = 0;
		hxt->metrics.bottom = 10000;
	}
	mutex_unlock(&hxt->mutex);
	dev_info(&hxt->spi->dev, "Z2: report d9 %16ph: x %d..%d y %d..%d\n", d9,
		 hxt->metrics.left, hxt->metrics.right, hxt->metrics.top, hxt->metrics.bottom);

	/* Scan start as iOS does it on the iPad 3's Z2F13 (Cascadia's mtlog trace):
	 * report bf 9f 0b 0b 02, then af 00.  hx-touchd's 9d / bf 9d 81 09 00 is
	 * another family's. */
	ret = hx_z2_write_report(hxt, 0xbf, (const u8 *)"\x9f\x0b\x0b\x02", 4);
	if (!ret)
		ret = hx_z2_write_report(hxt, 0xaf, (const u8 *)"\x00", 1);
	if (ret)
		return ret;

	/* HXT_IOC_READY */
	gpiod_direction_output(hxt->gpiod_cs, 1);
	if (hxt->gpiod_dl)
		gpiod_direction_output(hxt->gpiod_dl, 0);
	return 0;
}

static void hx_touch_boot_work(struct work_struct *work)
{
	struct hx_touch_data *hxt = container_of(to_delayed_work(work), struct hx_touch_data, boot_work);
	struct device *dev = &hxt->spi->dev;
	const struct firmware *fw, *cal = NULL, *cal_data = NULL;
	struct firmware dt_cal = {};
	u8 *packet;
	int len, cal_len, ret;

	if (READ_ONCE(hxt->removed) || READ_ONCE(hxt->suspended))
		return;

	/* A restart after a stall: power-cycle the controller. */
	if (hxt->powered)
		hx_touch_power_off(hxt);
	ret = request_firmware(&fw, hxt->firmware_name, dev);
	if (ret)
		goto failed;
	if (hxt->raw_packet) {
		ret = -EINVAL;
		if (fw->size >= 20 && fw->size <= SZ_128K &&
		    !memcmp(fw->data, "\x18\xe1\x30\x01", 4)) {
			ret = hx_touch_power_on(hxt);
			if (!ret) {
				ret = hx_touch_n1_boot(hxt, fw->data, fw->size, NULL);
				if (ret)
					hx_touch_power_off(hxt);
			}
		}
		release_firmware(fw);
		if (ret)
			goto failed;
		packet = NULL;
		goto ready;
	}
	len = hx_touch_decode_mtprops(fw, &packet);
	release_firmware(fw);
	if (len < 0) {
		dev_err(dev, "invalid %s: %pe\n", hxt->firmware_name, ERR_PTR(len));
		return;
	}

	if (hxt->z2_gen1) {
		const struct firmware *mtcal = NULL;
		const u8 *dtcal;
		u8 *blank = NULL;
		int dtlen = 0;

		/* The unit's MtCl: from the boot loader (m1n1 copies the ADT's
		 * multi-touch-calibration), else a file, else zeros: the firmware
		 * starts, the touches may be weak or off. */
		dtcal = of_get_property(dev->of_node, "apple,z2-cal-blob", &dtlen);
		if (dtcal && dtlen != Z2_GEN1_CAL_LEN) {
			dev_err(dev, "Z2: apple,z2-cal-blob is %d bytes, not %u\n",
				dtlen, Z2_GEN1_CAL_LEN);
			dtcal = NULL;
		}
		if (dtcal)
			dev_info(dev, "Z2: calibration from the boot loader\n");
		else
			firmware_request_nowarn(&mtcal, HXT_CALIBRATION_FW, dev);
		if (mtcal && mtcal->size != Z2_GEN1_CAL_LEN) {
			dev_err(dev, "%s is %zu bytes, not %u\n", HXT_CALIBRATION_FW,
				mtcal->size, Z2_GEN1_CAL_LEN);
			release_firmware(mtcal);
			mtcal = NULL;
		}
		if (!dtcal && !mtcal) {
			blank = kzalloc(Z2_GEN1_CAL_LEN, GFP_KERNEL);
			if (!blank) {
				ret = -ENOMEM;
				goto free_packet;
			}
			dev_warn(dev, "Z2: no %s; booting with a blank calibration\n",
				 HXT_CALIBRATION_FW);
		}
		ret = hx_touch_power_on(hxt);
		if (!ret) {
			ret = hx_z2_gen1_boot(hxt, packet, len,
					      dtcal ?: mtcal ? mtcal->data : blank,
					      Z2_GEN1_CAL_LEN);
			if (ret)
				hx_touch_power_off(hxt);
		}
		release_firmware(mtcal);
		kfree(blank);
		if (!ret) {
			mutex_lock(&hxt->mutex);
			hxt->read_tag = 0;
			hxt->ready = 1;
			hx_touch_read_all_reports(hxt);
			if (hxt->ready)
				hxt->recovering = false;
			mutex_unlock(&hxt->mutex);
			dev_info(dev, "touch controller ready\n");
		}
		goto free_packet;
	}

	/*
	 * Prefer per-unit calibration transplanted from the ADT by m1n1
	 * (apple,z2-cal-blob on touchscreen0), falling back to mtcal.bin.
	 */
	dt_cal.data = of_get_property(dev->of_node, "apple,z2-cal-blob", &cal_len);
	if (dt_cal.data && cal_len > 0 && memchr_inv(dt_cal.data, 0, cal_len)) {
		dt_cal.size = cal_len;
		cal_data = &dt_cal;
		dev_info(dev, "using %zu-byte panel calibration from DT\n",
			 dt_cal.size);
	} else {
		ret = firmware_request_nowarn(&cal, HXT_CALIBRATION_FW, dev);
		if (ret && ret != -ENOENT)
			goto free_packet;
		cal_data = cal;
	}
	/* The N1 calibration area ends at the proximity slot, 0x600 later;
	 * the Z2's has no such neighbour. */
	if (cal_data && (!cal_data->size ||
			 cal_data->size > (hxt->z2_bootloader ? SZ_64K : 0x600))) {
		ret = -EINVAL;
		dev_err(dev, "invalid %s size: %zu\n",
			cal ? HXT_CALIBRATION_FW : "apple,z2-cal-blob",
			cal_data->size);
		goto release_cal;
	}
	if (!cal_data)
		dev_warn(dev, "no apple,z2-cal-blob or %s; starting without panel calibration\n",
			 HXT_CALIBRATION_FW);

	ret = hx_touch_power_on(hxt);
	if (ret)
		goto release_cal;
	ret = hx_touch_n1_boot(hxt, packet, len, cal_data);
	if (ret) {
		hx_touch_power_off(hxt);
		goto release_cal;
	}

ready:
	mutex_lock(&hxt->mutex);
	hxt->read_tag = 0;
	hxt->ready = 1;
	hx_touch_read_all_reports(hxt);
	if (hxt->ready)
		hxt->recovering = false;
	mutex_unlock(&hxt->mutex);
	dev_info(dev, "touch controller ready (metrics x=%d..%d y=%d..%d abs=%d cs_delay_us=%u)\n",
		 hxt->metrics.left, hxt->metrics.right,
		 hxt->metrics.top, hxt->metrics.bottom,
		 hxt->z2_bootloader ? HXT_ABS_MAX_Z2 : HXT_ABS_MAX_LEGACY,
		 hxt->cs_delay_us ?: 1000u);

release_cal:
	release_firmware(cal);
free_packet:
	kvfree(packet);
failed:
	if (ret) {
		dev_err_ratelimited(dev, "touch controller boot failed: %pe\n", ERR_PTR(ret));
		mutex_lock(&hxt->mutex);
		if (hxt->recovering)
			hx_touch_schedule_restart(hxt, ret);
		mutex_unlock(&hxt->mutex);
	}
}

/* Stop the controller and take its power away.  Under input_dev->mutex. */
static void hx_touch_stop(struct hx_touch_data *hxt)
{
	mutex_lock(&hxt->mutex);
	WRITE_ONCE(hxt->suspended, true);
	hx_touch_lift_all(hxt);
	mutex_unlock(&hxt->mutex);

	cancel_delayed_work_sync(&hxt->boot_work);
	if (hxt->powered)
		hx_touch_power_off(hxt);
	cancel_delayed_work_sync(&hxt->lost_work);
	cancel_work_sync(&hxt->drain_work);
	cancel_delayed_work_sync(&hxt->boot_work);
}

/* Power and boot it again, from work: that takes about a second. */
static void hx_touch_start(struct hx_touch_data *hxt)
{
	mutex_lock(&hxt->mutex);
	WRITE_ONCE(hxt->suspended, false);
	hxt->recovering = false;
	mutex_unlock(&hxt->mutex);

	if (!READ_ONCE(hxt->removed))
		schedule_delayed_work(&hxt->boot_work, 0);
}

/*
 * The controller is on only while something listens: from the first open to the
 * last close, and not while the device is inhibited (its sysfs "inhibited"),
 * which is how userspace turns it off along with the screen.
 */
static int hx_touch_open(struct input_dev *input)
{
	hx_touch_start(input_get_drvdata(input));
	return 0;
}

static void hx_touch_close(struct input_dev *input)
{
	hx_touch_stop(input_get_drvdata(input));
}

static int hx_touch_spi_create_touch_input(struct hx_touch_data *hxt)
{
    struct device *dev = &hxt->spi->dev;
    struct input_dev *input;
    u32 x_mm, y_mm;
    int abs_max, ret;

    input = devm_input_allocate_device(dev);
    if(!input)
        return -ENOMEM;

    hxt->input_dev = input;

    abs_max = hxt->z2_bootloader ? HXT_ABS_MAX_Z2 : HXT_ABS_MAX_LEGACY;
    input_set_abs_params(input, ABS_MT_POSITION_X, 0, abs_max, 0, 0);
    input_set_abs_params(input, ABS_MT_POSITION_Y, 0, abs_max, 0, 0);
    /* the panel's size, before any touchscreen-swapped-x-y, gives units/mm */
    if (!device_property_read_u32(dev, "touchscreen-x-mm", &x_mm) &&
        !device_property_read_u32(dev, "touchscreen-y-mm", &y_mm) &&
        x_mm && y_mm) {
        input_abs_set_res(input, ABS_MT_POSITION_X, DIV_ROUND_CLOSEST(abs_max, x_mm));
        input_abs_set_res(input, ABS_MT_POSITION_Y, DIV_ROUND_CLOSEST(abs_max, y_mm));
    } else {
        input_abs_set_res(input, ABS_MT_POSITION_X, 1);
        input_abs_set_res(input, ABS_MT_POSITION_Y, 1);
    }
    input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 65535, 0, 0);
    input_set_abs_params(input, ABS_MT_WIDTH_MINOR, 0, 65535, 0, 0);
    input_set_abs_params(input, ABS_MT_ORIENTATION, -32768, 32767, 0, 0);
    touchscreen_parse_properties(input, true, &hxt->prop);
    /* every frame lists every touch, so a slot a frame leaves out is lifted */
    input_mt_init_slots(input, HXT_MAX_SLOTS, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);

    input->name = "S5L8940X Capacitive TouchScreen";
    input->phys = "input/ts";
    input->id.bustype = BUS_SPI;
    input->id.vendor = 0x05ac;
    input->id.product = 0x0001;
    input->id.version = 0x0000;
    input_set_drvdata(input, hxt);
    if (hxt->firmware_name) {
        input->open = hx_touch_open;
        input->close = hx_touch_close;
    }

    ret = input_register_device(input);
    if(ret) {
        dev_err(&hxt->spi->dev, "failed to register input device: %d.", ret);
        return ret;
    }

    return 0;
}

static int hx_touch_stats_show(struct seq_file *s, void *data)
{
	struct hx_touch_data *hxt = s->private;
	unsigned int nirq, nframes, nretries, cs_us;

	mutex_lock(&hxt->mutex);
	nirq = hxt->nirq;
	nframes = hxt->nframes;
	nretries = hxt->nretries;
	mutex_unlock(&hxt->mutex);

	cs_us = hxt->cs_delay_us ?: 1000u;
	seq_printf(s, "nirq=%u nframes=%u nretries=%u cs_delay_us=%u abs_max=%d\n",
		   nirq, nframes, nretries, cs_us,
		   hxt->z2_bootloader ? HXT_ABS_MAX_Z2 : HXT_ABS_MAX_LEGACY);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hx_touch_stats);

static void hx_touch_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

/* <debugfs>/apple-z2/<device>/stats: the counters, to check for SPI retries */
static int hx_touch_debugfs_init(struct hx_touch_data *hxt)
{
	struct device *dev = &hxt->spi->dev;
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(dev), hx_touch_debugfs_root);
	debugfs_create_file("stats", 0444, dir, hxt, &hx_touch_stats_fops);
	return devm_add_action_or_reset(dev, hx_touch_debugfs_remove, dir);
}

static int hx_touch_spi_probe(struct spi_device *spi)
{
    struct hx_touch_data *hxt;
    const struct hx_touch_variant *variant;
    struct miscdevice *misc_dev;
    int ret;

    spi->bits_per_word = 8;
    spi->mode = SPI_MODE_0;
    ret = spi_setup(spi);
    if(ret)
        return ret;

    hxt = kzalloc(sizeof(*hxt), GFP_KERNEL);
    if(!hxt)
        return -ENOMEM;

    kref_init(&hxt->ref);
    ret = devm_add_action_or_reset(&spi->dev, hx_touch_put, hxt);
    if (ret)
        return ret;

    mutex_init(&hxt->mutex);
    init_rwsem(&hxt->misc_sem);
    init_completion(&hxt->irq_done);

    hxt->spi = spi;
    spi_set_drvdata(spi, hxt);

    variant = device_get_match_data(&spi->dev);
    if (variant) {
        struct device_node *np = spi->dev.of_node;

        hxt->raw_packet = variant->raw_packet;
        hxt->n1spi_reads = variant->n1spi_reads;
        hxt->z2_bootloader = variant->z2_bootloader;
        hxt->n94_calib = variant->n94_calib;
        hxt->cs_delay_us = variant->cs_delay_us;
        hxt->ref_clk_div = 0x20;
        of_property_read_u32(np, "apple,ref-clk-div-val", &hxt->ref_clk_div);
        if (of_property_read_string(np, "firmware-name", &hxt->firmware_name) ||
            of_property_read_u32(np, "apple,firmware-execute-address", &hxt->execute_addr) ||
            of_property_read_u32(np, "apple,calibration-address", &hxt->cal_addr) ||
            of_property_read_u32(np, "apple,fll-mval", &hxt->fll_mval) ||
            of_property_read_u8_array(np, "apple,scan-start-report", hxt->scan_start,
                                      sizeof(hxt->scan_start)))
            return dev_err_probe(&spi->dev, -EINVAL, "missing boot parameters\n");
    } else if (!of_property_read_string(spi->dev.of_node, "firmware-name",
                                        &hxt->firmware_name)) {
        /* A Z2 GEN_1 digitizer the kernel boots itself (no hx-touchd). */
        hxt->z2_gen1 = true;
        of_property_read_u32(spi->dev.of_node, "apple,calibration-address", &hxt->cal_addr);
    }

    hxt->regu_hv = devm_regulator_get(&spi->dev, "hv");
    if (IS_ERR(hxt->regu_hv))
        return dev_err_probe(&spi->dev, PTR_ERR(hxt->regu_hv), "failed to get hv supply\n");

    hxt->regu_core = devm_regulator_get(&spi->dev, "core");
    if (IS_ERR(hxt->regu_core))
        return dev_err_probe(&spi->dev, PTR_ERR(hxt->regu_core), "failed to get core supply\n");

    hxt->regu_pmuclk = devm_regulator_get_optional(&spi->dev, "pmuclk");
    if (IS_ERR(hxt->regu_pmuclk)) {
        ret = PTR_ERR(hxt->regu_pmuclk);
        if (ret != -ENODEV)
            return dev_err_probe(&spi->dev, ret, "failed to get pmuclk supply\n");
        hxt->regu_pmuclk = NULL;
    }

    hxt->gpiod_reset = devm_gpiod_get_index(&spi->dev, "reset", 0, 0);
    if(IS_ERR(hxt->gpiod_reset)) {
        if(PTR_ERR(hxt->gpiod_reset) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'reset-gpios': %ld\n", PTR_ERR(hxt->gpiod_reset));
        return PTR_ERR(hxt->gpiod_reset);
    }

    hxt->gpiod_cs = devm_gpiod_get_index(&spi->dev, "cs", 0, 0);
    if(IS_ERR(hxt->gpiod_cs)) {
        if(PTR_ERR(hxt->gpiod_cs) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'cs-gpios': %ld\n", PTR_ERR(hxt->gpiod_cs));
        return PTR_ERR(hxt->gpiod_cs);
    }

    hxt->gpiod_irq = devm_gpiod_get_index(&spi->dev, "irq", 0, 0);
    if(IS_ERR(hxt->gpiod_irq)) {
        if(PTR_ERR(hxt->gpiod_irq) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'irq-gpios': %ld\n", PTR_ERR(hxt->gpiod_irq));
        return PTR_ERR(hxt->gpiod_irq);
    }

    hxt->gpiod_dl = devm_gpiod_get_optional(&spi->dev, "download", GPIOD_OUT_LOW);
    if(IS_ERR(hxt->gpiod_dl)) {
        if(PTR_ERR(hxt->gpiod_dl) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'download-gpios': %ld\n", PTR_ERR(hxt->gpiod_dl));
        return PTR_ERR(hxt->gpiod_dl);
    }
    if (hxt->z2_bootloader && !hxt->gpiod_dl)
        return dev_err_probe(&spi->dev, -EINVAL, "the Z2 bootloader needs download-gpios\n");

    hxt->clk = devm_clk_get(&spi->dev, NULL);
    if(IS_ERR(hxt->clk))
        return PTR_ERR(hxt->clk);

    hxt->virq = gpiod_to_irq(hxt->gpiod_irq);
    if(hxt->virq < 0) {
        dev_err(&spi->dev, "IRQ GPIO is not usable as an IRQ: %d.\n", hxt->virq);
        return hxt->virq;
    }

    if(of_property_read_u32_index(spi->dev.of_node, "generation", 0, &hxt->generation))
        hxt->generation = 2;

    hxt->metrics.left = 0;
    hxt->metrics.right = 10000;
    hxt->metrics.top = 0;
    hxt->metrics.bottom = 10000;

    gpiod_direction_output(hxt->gpiod_reset, 0);
    gpiod_direction_output(hxt->gpiod_cs, 0);

    INIT_DELAYED_WORK(&hxt->lost_work, hx_touch_lost_work);
    INIT_WORK(&hxt->drain_work, hx_touch_drain_work);
    INIT_DELAYED_WORK(&hxt->boot_work, hx_touch_boot_work);

    ret = devm_request_threaded_irq(&spi->dev, hxt->virq, NULL, hx_touch_irq_handler,
                                    IRQF_TRIGGER_FALLING | IRQF_ONESHOT | IRQF_NO_AUTOEN,
                                    "apple-z2", hxt);
    if(ret)
        return ret;

    /* Off until the first open, which may come as soon as it is registered. */
    if (hxt->firmware_name)
        hxt->suspended = true;
    ret = hx_touch_spi_create_touch_input(hxt);
    if(ret)
        return ret;

    ret = devm_add_action_or_reset(&spi->dev, hx_touch_cancel_lost, hxt);
    if(ret)
        return ret;

    ret = hx_touch_debugfs_init(hxt);
    if(ret)
        return ret;

    if (hxt->firmware_name) {
        return 0;
    }

    misc_dev = &hxt->misc_dev;
    misc_dev->minor = MISC_DYNAMIC_MINOR;
    misc_dev->name = "hx-touch";
    misc_dev->fops = &hx_touch_misc_dev_fops;
    ret = misc_register(misc_dev);
    if(ret) {
        dev_err(&spi->dev, "failed to register control device: %d.\n", ret);
        return ret;
    }

    return 0;
}

static void hx_touch_spi_remove(struct spi_device *spi)
{
	struct hx_touch_data *hxt = spi_get_drvdata(spi);

	if (hxt->firmware_name) {
		mutex_lock(&hxt->mutex);
		WRITE_ONCE(hxt->removed, true);
		mutex_unlock(&hxt->mutex);
		cancel_delayed_work_sync(&hxt->boot_work);
		cancel_work_sync(&hxt->drain_work);
		if (hxt->powered)
			hx_touch_power_off(hxt);
		return;
	}

	misc_deregister(&hxt->misc_dev);
	mutex_lock(&hxt->mutex);
	WRITE_ONCE(hxt->removed, true);
	complete_all(&hxt->irq_done);
	mutex_unlock(&hxt->mutex);
	cancel_work_sync(&hxt->drain_work);

	down_write(&hxt->misc_sem);
	if (hxt->powered)
		hx_touch_power_off(hxt);
	up_write(&hxt->misc_sem);
}

static const struct hx_touch_variant hx_touch_p105 = { };
static const struct hx_touch_variant hx_touch_k93 = {
    .z2_bootloader = true,
    /* 10 us gave retries after resume; 50 us none */
    .cs_delay_us = 50,
};
static const struct hx_touch_variant hx_touch_n42 = {
    .raw_packet = true,
    .n1spi_reads = true,
};

static const struct hx_touch_variant hx_touch_n94 = {
    .n94_calib = true,
};

static const struct of_device_id hx_touch_of_match[] = {
    { .compatible = "apple,k93-z2-multitouch", .data = &hx_touch_k93 },
    { .compatible = "apple,n42-z2-multitouch", .data = &hx_touch_n42 },
    { .compatible = "apple,n94-z2-multitouch", .data = &hx_touch_n94 },
    { .compatible = "apple,p105-z2-multitouch", .data = &hx_touch_p105 },
    { .compatible = "apple,z2-multitouch" },
    { },
};
MODULE_DEVICE_TABLE(of, hx_touch_of_match);

static const struct spi_device_id hx_touch_spi_ids[] = {
	{ "k93-z2-multitouch" },
	{ "n42-z2-multitouch" },
	{ "n94-z2-multitouch" },
	{ "p105-z2-multitouch" },
	{ "z2-multitouch" },
	{ }
};
MODULE_DEVICE_TABLE(spi, hx_touch_spi_ids);

static int hx_touch_suspend(struct device *dev)
{
	struct hx_touch_data *hxt = dev_get_drvdata(dev);

	if (!hxt->firmware_name)
		return 0;

	guard(mutex)(&hxt->input_dev->mutex);
	if (input_device_enabled(hxt->input_dev))
		hx_touch_stop(hxt);
	return 0;
}

static int hx_touch_resume(struct device *dev)
{
	struct hx_touch_data *hxt = dev_get_drvdata(dev);

	if (!hxt->firmware_name)
		return 0;

	guard(mutex)(&hxt->input_dev->mutex);
	if (input_device_enabled(hxt->input_dev))
		hx_touch_start(hxt);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hx_touch_pm_ops, hx_touch_suspend, hx_touch_resume);

static struct spi_driver hx_touch_spi_driver = {
    .driver = {
        .name = "apple-z2-s5l",
        .of_match_table = of_match_ptr(hx_touch_of_match),
        .pm = pm_sleep_ptr(&hx_touch_pm_ops),
    },
    .probe = hx_touch_spi_probe,
    .remove = hx_touch_spi_remove,
    .id_table = hx_touch_spi_ids,
};

static int __init hx_touch_init(void)
{
	int ret;

	hx_touch_debugfs_root = debugfs_create_dir("apple-z2", NULL);
	ret = spi_register_driver(&hx_touch_spi_driver);
	if (ret)
		debugfs_remove_recursive(hx_touch_debugfs_root);
	return ret;
}
module_init(hx_touch_init);

static void __exit hx_touch_exit(void)
{
	spi_unregister_driver(&hx_touch_spi_driver);
	debugfs_remove_recursive(hx_touch_debugfs_root);
}
module_exit(hx_touch_exit);

MODULE_DESCRIPTION("S5L8940X multi-touch driver");
MODULE_AUTHOR("Corellium LLC");
MODULE_FIRMWARE("K93.mtprops");
MODULE_FIRMWARE("K93a.mtprops");
MODULE_FIRMWARE("N94.mtprops");
MODULE_FIRMWARE("P105.mtprops");
MODULE_LICENSE("GPL v2");
