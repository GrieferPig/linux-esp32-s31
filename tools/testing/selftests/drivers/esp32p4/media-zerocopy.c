// SPDX-License-Identifier: GPL-2.0-only
/* ESP32-P4 RGB565 CSI -> PPA -> DSI hardware test.
 * Usage: media-zerocopy /dev/videoCSI /dev/videoPPA /dev/dri/card0
 */
#define _GNU_SOURCE
#include <drm/drm.h>
#include <drm/drm_mode.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

enum { CW = 800, CH = 640, DW = 720, DH = 1280, FRAMES = 60, BUFS = 2 };
enum { OUTPUT = V4L2_BUF_TYPE_VIDEO_OUTPUT, CAPTURE = V4L2_BUF_TYPE_VIDEO_CAPTURE };

struct renderer {
	struct drm_mode_modeinfo mode;
	uint32_t connector, crtc, plane, fb_prop;
	struct drm_mode_crtc initial;
	struct {
		uint32_t handle, fb, pitch, length;
		int fd;
	} canvas[BUFS];
};

static uint64_t usec(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000000ULL + t.tv_nsec / 1000;
}

static int io(int fd, unsigned long request, void *arg)
{
	int ret;
	do {
		ret = ioctl(fd, request, arg);
	} while (ret < 0 && errno == EINTR);
	return ret;
}

static uint32_t get_prop(int fd, uint32_t id, uint32_t type, const char *name,
			 uint64_t *value)
{
	uint32_t props[48];
	uint64_t values[48];
	struct drm_mode_obj_get_properties p = {
		.obj_id = id, .obj_type = type,
		.props_ptr = (uintptr_t)props, .prop_values_ptr = (uintptr_t)values,
		.count_props = 48,
	};
	if (io(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &p) || p.count_props > 48)
		return 0;
	for (unsigned int i = 0; i < p.count_props; i++) {
		struct drm_mode_get_property prop = { .prop_id = props[i] };
		if (!io(fd, DRM_IOCTL_MODE_GETPROPERTY, &prop) &&
		    !strcmp(prop.name, name)) {
			if (value)
				*value = values[i];
			return props[i];
		}
	}
	return 0;
}

static int drm_init(int fd, struct renderer *m)
{
	uint32_t connectors[16], crtcs[16], planes[16];
	struct drm_mode_modeinfo modes[16];
	struct drm_mode_card_res rs = {
		.connector_id_ptr = (uintptr_t)connectors, .crtc_id_ptr = (uintptr_t)crtcs,
		.count_connectors = 16, .count_crtcs = 16,
	};
	struct drm_mode_get_plane_res ps = {
		.plane_id_ptr = (uintptr_t)planes, .count_planes = 16,
	};
	struct drm_set_client_cap cap = { .capability = DRM_CLIENT_CAP_ATOMIC, .value = 1 };
	if (io(fd, DRM_IOCTL_SET_CLIENT_CAP, &cap) ||
	    io(fd, DRM_IOCTL_MODE_GETRESOURCES, &rs) || rs.count_crtcs != 1 ||
	    io(fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &ps) || !ps.count_planes ||
	    ps.count_planes > 16 || !rs.count_connectors || rs.count_connectors > 16)
		return -1;
	m->crtc = crtcs[0];
	for (unsigned int i = 0; i < rs.count_connectors && !m->connector; i++) {
		struct drm_mode_get_connector c = {
			.connector_id = connectors[i], .count_modes = 16,
			.modes_ptr = (uintptr_t)modes,
		};
		if (io(fd, DRM_IOCTL_MODE_GETCONNECTOR, &c) || c.count_modes > 16 ||
		    c.connector_type != DRM_MODE_CONNECTOR_DSI)
			continue;
		for (unsigned int j = 0; j < c.count_modes; j++) {
			if (modes[j].hdisplay == DW && modes[j].vdisplay == DH) {
				m->connector = c.connector_id;
				m->mode = modes[j];
				break;
			}
		}
	}
	for (unsigned int i = 0; i < ps.count_planes && !m->plane; i++) {
		uint64_t type;
		if (get_prop(fd, planes[i], DRM_MODE_OBJECT_PLANE, "type", &type) &&
		    type == 1) {
			m->plane = planes[i];
			m->fb_prop = get_prop(fd, m->plane, DRM_MODE_OBJECT_PLANE,
					      "FB_ID", NULL);
		}
	}
	if (!m->connector || !m->plane || !m->fb_prop) {
		errno = ENODEV;
		return -1;
	}
	m->initial.crtc_id = m->crtc;
	if (io(fd, DRM_IOCTL_MODE_GETCRTC, &m->initial))
		return -1;

	for (unsigned int i = 0; i < BUFS; i++) {
		struct drm_mode_create_dumb d = { .width = DW, .height = DH, .bpp = 16 };
		struct drm_mode_fb_cmd2 fb = { .width = DW, .height = DH,
			.pixel_format = 'R' | ('G' << 8) | ('1' << 16) | ('6' << 24) };
		struct drm_prime_handle p = { .flags = DRM_CLOEXEC | DRM_RDWR };
		if (io(fd, DRM_IOCTL_MODE_CREATE_DUMB, &d))
			return -1;
		m->canvas[i].handle = fb.handles[0] = p.handle = d.handle;
		m->canvas[i].pitch = fb.pitches[0] = d.pitch;
		m->canvas[i].length = d.size;
		if (io(fd, DRM_IOCTL_MODE_ADDFB2, &fb))
			return -1;
		m->canvas[i].fb = fb.fb_id;
		if (io(fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &p))
			return -1;
		m->canvas[i].fd = p.fd;
	}
	return 0;
}

static int drm_start(int fd, struct renderer *m)
{
	struct drm_mode_crtc c = {
		.crtc_id = m->crtc, .fb_id = m->canvas[0].fb, .mode = m->mode,
		.set_connectors_ptr = (uintptr_t)&m->connector, .count_connectors = 1,
		.mode_valid = 1,
	};
	return io(fd, DRM_IOCTL_MODE_SETCRTC, &c);
}

static void drm_end(int fd, struct renderer *m, int started)
{
	if (started) {
		struct drm_mode_crtc c = { .crtc_id = m->crtc };
		if (m->initial.mode_valid) {
			c = m->initial;
			c.set_connectors_ptr = (uintptr_t)&m->connector;
			c.count_connectors = 1;
			if (!io(fd, DRM_IOCTL_MODE_SETCRTC, &c))
				started = 0;
		}
		if (started) {
			c = (struct drm_mode_crtc){ .crtc_id = m->crtc };
			io(fd, DRM_IOCTL_MODE_SETCRTC, &c);
		}
	}
	for (unsigned int i = 0; i < BUFS; i++) {
		struct drm_mode_destroy_dumb d = { .handle = m->canvas[i].handle };
		if (m->canvas[i].fd >= 0)
			close(m->canvas[i].fd);
		if (m->canvas[i].fb)
			io(fd, DRM_IOCTL_MODE_RMFB, &m->canvas[i].fb);
		if (d.handle)
			io(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &d);
	}
	if (fd >= 0)
		close(fd);
}

static int waitfor(int fd, short events)
{
	struct pollfd p = { .fd = fd, .events = events };
	int ret;
	do {
		ret = poll(&p, 1, 5000);
	} while (ret < 0 && errno == EINTR);
	if (ret > 0 && (p.revents & events))
		return 0;
	if (ret >= 0)
		errno = ret ? EIO : ETIMEDOUT;
	return -1;
}

static int flip(int fd, struct renderer *m, unsigned int i, uint64_t token,
		uint32_t *seq)
{
	uint32_t count = 1;
	uint64_t val = m->canvas[i].fb;
	struct drm_mode_atomic a = {
		.flags = DRM_MODE_ATOMIC_NONBLOCK | DRM_MODE_PAGE_FLIP_EVENT,
		.count_objs = 1, .objs_ptr = (uintptr_t)&m->plane,
		.count_props_ptr = (uintptr_t)&count, .props_ptr = (uintptr_t)&m->fb_prop,
		.prop_values_ptr = (uintptr_t)&val, .user_data = token,
	};
	union {
		struct drm_event base;
		struct drm_event_vblank v;
		char bytes[256];
	} event;
	ssize_t n;

	if (io(fd, DRM_IOCTL_MODE_ATOMIC, &a) || waitfor(fd, POLLIN))
		return -1;
	n = read(fd, event.bytes, sizeof(event.bytes));
	if (n < (ssize_t)sizeof(event.v) || event.base.type != DRM_EVENT_FLIP_COMPLETE ||
	    event.v.user_data != token || (token > 1 && event.v.sequence <= *seq)) {
		errno = EPROTO;
		return -1;
	}
	*seq = event.v.sequence;
	return 0;
}

static int vformat(int fd, unsigned int type, unsigned int w, unsigned int h,
		   unsigned int pitch, int set, unsigned int *size)
{
	struct v4l2_format f = { .type = type, .fmt.pix = {
		.width = w, .height = h, .bytesperline = pitch, .field = V4L2_FIELD_NONE,
		.pixelformat = V4L2_PIX_FMT_RGB565,
	} };
	if (io(fd, set ? VIDIOC_S_FMT : VIDIOC_G_FMT, &f) ||
	    f.fmt.pix.width != w || f.fmt.pix.height != h ||
	    f.fmt.pix.bytesperline != pitch || f.fmt.pix.pixelformat != V4L2_PIX_FMT_RGB565)
		return -1;
	*size = f.fmt.pix.sizeimage;
	return 0;
}

static int req(int fd, unsigned int type, unsigned int mem)
{
	struct v4l2_requestbuffers r = { .type = type, .memory = mem, .count = BUFS };
	if (io(fd, VIDIOC_REQBUFS, &r) || r.count != BUFS)
		return -1;
	return 0;
}

static int dq(int fd, struct v4l2_buffer *b, short events)
{
	for (unsigned int i = 0; i < 5; i++) {
		if (!io(fd, VIDIOC_DQBUF, b)) {
			if (!(b->flags & V4L2_BUF_FLAG_ERROR))
				return 0;
			errno = EIO;
			return -1;
		}
		if (errno != EAGAIN || waitfor(fd, events))
			return -1;
	}
	errno = ETIMEDOUT;
	return -1;
}

int main(int argc, char **argv)
{
	struct renderer m = { .canvas = {{ .fd = -1 }, { .fd = -1 }} };
	const unsigned int cap = CAPTURE, out = OUTPUT;
	const unsigned int mem = V4L2_MEMORY_DMABUF, mmap_mem = V4L2_MEMORY_MMAP;
	struct v4l2_selection sel = { .type = CAPTURE, .target = V4L2_SEL_TGT_COMPOSE,
				      .r = { .left = 10, .top = 360, .width = 700, .height = 560 } };
	int cam = -1, ppa = -1, drm = -1, exp[BUFS] = {-1,-1}, rc = 1, ds = 0, cs = 0;
	unsigned int cin, pin, pout;
	uint32_t fseq = 0;
	uint64_t begin = 0, scale = 0, latch = 0;
	const char *stage = "open";

	setvbuf(stdout, NULL, _IONBF, 0);
	if (argc != 4)
		return 2;
	cam = open(argv[1], O_RDWR | O_NONBLOCK | O_CLOEXEC);
	ppa = open(argv[2], O_RDWR | O_NONBLOCK | O_CLOEXEC);
	drm = open(argv[3], O_RDWR | O_CLOEXEC);
	if (cam < 0 || ppa < 0 || drm < 0)
		goto done;
	stage = "DRM resources and PRIME";
	if (drm_init(drm, &m))
		goto done;
	stage = "formats/compose";
	if (vformat(cam, cap, CW, CH, CW * 2, 0, &cin) ||
	    vformat(ppa, out, CW, CH, CW * 2, 1, &pin) ||
	    vformat(ppa, cap, DW, DH, m.canvas[0].pitch, 1, &pout) ||
	    io(ppa, VIDIOC_S_SELECTION, &sel) || sel.r.left != 10 || sel.r.top != 360 ||
	    sel.r.width != 700 || sel.r.height != 560 || pin != cin || pout != DW * DH * 2)
		goto done;
	stage = "queues";
	if (req(cam, cap, mmap_mem) || req(ppa, out, mem) || req(ppa, cap, mem))
		goto done;
	for (unsigned int i = 0; i < BUFS; i++) {
		struct v4l2_exportbuffer e = { .type = cap, .index = i, .flags = O_CLOEXEC };
		struct v4l2_buffer b = { .type = cap, .memory = mmap_mem, .index = i };
		stage = "CSI export";
		if (io(cam, VIDIOC_EXPBUF, &e))
			goto done;
		exp[i] = e.fd;
		stage = "CSI initial queue";
		if (io(cam, VIDIOC_QBUF, &b))
			goto done;
	}
	stage = "DRM initial scanout";
	if (drm_start(drm, &m))
		goto done;
	ds = 1;
	stage = "CSI stream";
	if (io(cam, VIDIOC_STREAMON, (void *)&cap))
		goto done;
	cs = 1;
	stage = "PPA streams";
	if (io(ppa, VIDIOC_STREAMON, (void *)&out) || io(ppa, VIDIOC_STREAMON, (void *)&cap))
		goto done;
	begin = usec();
	for (unsigned int i = 0; i < FRAMES; i++) {
		unsigned int back = (i + 1) % BUFS;
		struct v4l2_buffer cb = { .type = cap, .memory = mmap_mem };
		struct v4l2_buffer ib = { .type = out, .memory = mem, .index = 0,
					  .length = pin, .bytesused = pin };
		struct v4l2_buffer ob = { .type = cap, .memory = mem, .index = 0,
					  .length = m.canvas[back].length,
					  .m.fd = m.canvas[back].fd };
		stage = "CSI DQBUF";
		if (dq(cam, &cb, POLLIN) || cb.index >= BUFS || cb.bytesused != cin)
			goto done;
		ib.m.fd = exp[cb.index];
		uint64_t t = usec();
		stage = "PPA import/QBUF";
		if (io(ppa, VIDIOC_QBUF, &ob) || io(ppa, VIDIOC_QBUF, &ib))
			goto done;
		stage = "PPA completion";
		if (dq(ppa, &ob, POLLIN) || dq(ppa, &ib, POLLOUT) || ob.bytesused != pout)
			goto done;
		scale += usec() - t;
		stage = "CSI release";
		if (io(cam, VIDIOC_QBUF, &cb))
			goto done;
		t = usec();
		stage = "DRM atomic flip";
		if (flip(drm, &m, back, i + 1, &fseq))
			goto done;
		latch += usec() - t;
	}
	printf("MEDIA_ZEROCOPY_PASS frames=%u elapsed_us=%llu mean_ppa_us=%llu mean_flip_us=%llu drm_sequence=%u\n",
	       FRAMES, (unsigned long long)(usec() - begin),
	       (unsigned long long)(scale / FRAMES), (unsigned long long)(latch / FRAMES), fseq);
	rc = 0;
done:
	if (rc)
		fprintf(stderr, "MEDIA_ZEROCOPY_FAIL stage=%s errno=%d (%s)\n",
			stage, errno, strerror(errno));
	if (ppa >= 0)
		close(ppa);
	if (cs)
		io(cam, VIDIOC_STREAMOFF, (void *)&cap);
	for (unsigned int i = 0; i < BUFS; i++)
		if (exp[i] >= 0)
			close(exp[i]);
	if (cam >= 0)
		close(cam);
	drm_end(drm, &m, ds);
	return rc;
}
