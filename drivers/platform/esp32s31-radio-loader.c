// SPDX-License-Identifier: GPL-2.0-only
/* Validate and attach S31P role extents from the read-only CramFS root. */
#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/esp32s31-radio.h>
#include <linux/rcupdate.h>
#include <linux/string.h>
#include <asm/cacheflush.h>
#include "esp32s31-radio-internal.h"
#include "esp32s31-radio-xip.h"
extern u8 esp32s31_radio_xip_ram[S31_XIP_RAM_SIZE];
extern void *esp32s31_radio_wifi_iram_get(void);

struct s31_fw_import {
	const char *name;
	unsigned long address;
};

struct s31_radio_fw_exports {
	int (*common_prepare)(void);
	int (*common_coex)(void);
	int (*wifi_prepare)(void);
	int (*wifi_start)(uintptr_t features);
	int (*wifi_deinit)(void);
	int (*bt_init)(void);
	int (*bt_deinit)(void);
	void (*bt_enable_task)(void *arg);
	void (*bt_disable_task)(void *arg);

	int (*vhci_try_send)(u8 *frame, u16 length);
	int (*coex_status)(u8 type, u8 op, u8 status);
	void (*wifi_scan_task)(void *arg);
	void (*wifi_connect_task)(void *arg);
	void (*wifi_disconnect_task)(void *arg);
	void (*wifi_control_task)(void *arg);
	void (*wpan_control_task)(void *arg);
	int (*wpan_transmit)(const u8 *frame, bool cca);
	void (*security_control_task)(void *arg);
	int (*wifi_try_send_interface)(u8 interface, u8 *frame, u16 length);
	int (*wifi_read_mac)(u8 *mac);
	void (*wifi_clock_enable)(void);
	void (*wifi_clock_disable)(void);
	int (*wifi_try_send)(u8 *frame, u16 length);
	void (*rtos_init)(void);
	void (*rtos_tick)(void);
	u64 (*timer_next_deadline_ns)(void);
	void (*rtos_hard_tick)(void);
	void (*rtos_free)(void *ptr);
	void (*rtos_task_release)(void *cookie);
	int (*task_create_pinned)(void (*task)(void *), const char *name,
				  u32 stack_size, void *arg, u32 priority,
				  void *task_handle, int core_id);
	u32 *rtos_isr_depth;
	const u32 *abi_version;
	int (*sha256_compress)(__be32 state[8], const u32 block[16]);
};

extern const struct s31_fw_import s31_fw_import_table[];
extern const u32 s31_fw_import_count;

struct s31_sha256_ops {
	int (*compress)(__be32 state[8], const u32 block[16]);
};

static struct s31_radio_fw_exports s31_fw;
static struct s31_sha256_ops s31_sha256_ops_inst;
static struct s31_sha256_ops __rcu *s31_sha256_ops;
static DEFINE_PER_CPU(bool, s31_sha256_call);

bool s31_radio_fw_sha256_in_call(void)
{
	return irqs_disabled() && this_cpu_read(s31_sha256_call);
}


bool s31_radio_fw_sha256_enable(void)
{
	if (!s31_fw.sha256_compress)
		return false;
	s31_sha256_ops_inst.compress = s31_fw.sha256_compress;
	rcu_assign_pointer(s31_sha256_ops, &s31_sha256_ops_inst);
	return true;
}

void s31_radio_fw_sha256_disable(void)
{
	rcu_assign_pointer(s31_sha256_ops, NULL);
	synchronize_rcu();
}

int s31_radio_fw_sha256_block(__be32 state[8], const u32 block[16])
{
	struct s31_sha256_ops *ops;
	unsigned long flags;
	int ret = -ENODEV;

	rcu_read_lock();
	ops = rcu_dereference(s31_sha256_ops);
	if (ops && ops->compress && !in_nmi()) {
		local_irq_save(flags);
		ret = -EBUSY;
		if (!this_cpu_read(s31_sha256_call)) {
			/*
			 * The leaf SHA call may use the IDF RCC portMUX.
			 * Its Linux caller has no schedulable radio identity.
			 */
			this_cpu_write(s31_sha256_call, true);
			ret = ops->compress(state, block);
			this_cpu_write(s31_sha256_call, false);
		}
		local_irq_restore(flags);
	}
	rcu_read_unlock();
	return ret;
}

static unsigned long s31_fw_import_lookup(const char *name, bool weak)
{
	u32 index;

	for (index = 0; index < s31_fw_import_count; index++)
		if (!strcmp(name, s31_fw_import_table[index].name))
			return s31_fw_import_table[index].address;
	return weak ? 0 : ULONG_MAX;
}

struct s31_fw_section {
	u32 offset, addr, size;
};

struct s31_fw_role {
	struct s31_fw_section sections[S31P_SEGMENTS];
	struct s31p_header *header;
	u32 flash_offset, flash_span;
};

enum s31_fw_symbol_type { S31_FN, S31_RO, S31_RW };
struct s31_fw_export_desc {
	const char *name;
	unsigned int role;
	enum s31_fw_symbol_type type;
	size_t offset;
};

#define S31_EXPORT(role, type, field, symbol) \
	{ #symbol, ESP32S31_RADIO_##role, S31_##type, \
	  offsetof(struct s31_radio_fw_exports, field) }
static const struct s31_fw_export_desc s31_role_exports[] = {
	S31_EXPORT(COMMON, RO, abi_version, s31_radio_fw_abi_version),
	S31_EXPORT(COMMON, FN, common_prepare, s31_radio_common_prepare),
	S31_EXPORT(COMMON, FN, common_coex, s31_radio_common_coex_init),
	S31_EXPORT(COMMON, FN, coex_status, s31_radio_coex_status),
	S31_EXPORT(COMMON, FN, security_control_task, s31_radio_security_feature_control_task),
	S31_EXPORT(COMMON, FN, sha256_compress, s31_radio_sha256_compress),
	S31_EXPORT(COMMON, FN, rtos_init, s31_rtos_init),
	S31_EXPORT(COMMON, FN, rtos_tick, s31_rtos_tick),
	S31_EXPORT(COMMON, FN, timer_next_deadline_ns, s31_linux_timer_next_deadline_ns),
	S31_EXPORT(COMMON, FN, rtos_hard_tick, s31_rtos_hard_tick),
	S31_EXPORT(COMMON, FN, rtos_free, s31_rtos_free),
	S31_EXPORT(COMMON, FN, rtos_task_release, s31_rtos_task_release),
	S31_EXPORT(COMMON, FN, task_create_pinned, xTaskCreatePinnedToCore),
	S31_EXPORT(COMMON, RW, rtos_isr_depth, s31_rtos_isr_depth),
	S31_EXPORT(WIFI, FN, wifi_prepare, s31_radio_wifi_feature_prepare),
	S31_EXPORT(WIFI, FN, wifi_start, s31_radio_wifi_feature_start),
	S31_EXPORT(WIFI, FN, wifi_deinit, s31_radio_wifi_feature_deinit),
	S31_EXPORT(WIFI, FN, wifi_control_task, s31_radio_wifi_feature_control_task),
	S31_EXPORT(WIFI, FN, wifi_scan_task, s31_radio_wifi_scan_task),
	S31_EXPORT(WIFI, FN, wifi_connect_task, s31_radio_wifi_connect_task),
	S31_EXPORT(WIFI, FN, wifi_disconnect_task, s31_radio_wifi_disconnect_task),
	S31_EXPORT(WIFI, FN, wifi_try_send_interface, s31_radio_wifi_try_send_interface),
	S31_EXPORT(WIFI, FN, wifi_read_mac, s31_radio_wifi_read_mac),
	S31_EXPORT(WIFI, FN, wifi_clock_enable, s31_radio_wifi_clock_enable),
	S31_EXPORT(WIFI, FN, wifi_clock_disable, s31_radio_wifi_clock_disable),
	S31_EXPORT(WIFI, FN, wifi_try_send, s31_radio_wifi_try_send),
	S31_EXPORT(BT, FN, bt_init, s31_radio_bt_feature_init),
	S31_EXPORT(BT, FN, bt_deinit, s31_radio_bt_feature_deinit),
	S31_EXPORT(BT, FN, bt_enable_task, s31_radio_bt_enable_task),
	S31_EXPORT(BT, FN, bt_disable_task, s31_radio_bt_disable_task),
	S31_EXPORT(BT, FN, vhci_try_send, s31_radio_vhci_try_send),
	S31_EXPORT(WPAN, FN, wpan_control_task, s31_radio_wpan_feature_control_task),
	S31_EXPORT(WPAN, FN, wpan_transmit, esp_ieee802154_transmit),
};
#undef S31_EXPORT

static const u32 s31_role_boundaries[ESP32S31_RADIO_ROLES + 1] = {
	0xbe000000, 0xbe100000, 0xbe220000, 0xbe380000, 0xbe400000,
};

static struct s31_fw_role s31_roles[ESP32S31_RADIO_ROLES];
static struct mtd_info *s31_radio_rootfs;
static u64 s31_radio_root_offset;

static bool s31_fw_in_range(u32 address, u32 length, u32 base, u32 span)
{
	return address >= base && length <= span && address - base <= span - length;
}

static bool s31_fw_in_section(const struct s31_fw_section *sec, u32 address,
			      u32 length)
{
	return s31_fw_in_range(address, length, sec->addr, sec->size);
}

static bool s31_fw_overlaps(u32 a, u32 alen, u32 b, u32 blen)
{
	return alen && blen && a < (u64)b + blen && b < (u64)a + alen;
}

static int s31_fw_read(const struct s31_fw_role *image, u32 offset,
		       size_t size, void *dest)
{
	size_t read;
	int ret;

	if (!s31_fw_in_range(offset, size, 0, image->flash_span))
		return -EINVAL;
	ret = mtd_read(s31_radio_rootfs, image->flash_offset - s31_radio_root_offset +
		       offset, size, &read, dest);
	if (mtd_is_bitflip(ret))
		ret = 0;
	return ret ?: (read == size ? 0 : -EIO);
}

static int s31_fw_validate_segments(struct s31_fw_role *image,
				    const struct s31p_header *header,
				    unsigned int role, u32 image_size)
{
	unsigned int i, j, k;
	u32 arena = (u32)(uintptr_t)esp32s31_radio_xip_ram;
	const u32 va = s31_role_boundaries[role];
	const u32 space = s31_role_boundaries[role + 1] - va;

	for (i = 0; i < S31P_SEGMENTS; i++) {
		const struct s31p_segment *disk = &header->segments[i];
		struct s31_fw_section *sec = &image->sections[i];
		u32 file_size;

		sec->offset = le32_to_cpu(disk->file_offset);
		sec->addr = le32_to_cpu(disk->vaddr);
		sec->size = le32_to_cpu(disk->size);
		if (!sec->size || i == S31P_BSS) {
			if (sec->offset)
				return -EINVAL;
			if (!sec->size)
				continue;
		}
		if (i <= S31P_RODATA) {
			if (!IS_ALIGNED(sec->offset, PAGE_SIZE) ||
			    !IS_ALIGNED(sec->addr, PAGE_SIZE) ||
			    sec->size > space ||
			    !s31_fw_in_range(sec->addr, PAGE_ALIGN(sec->size), va, space))
				return -EINVAL;
		} else if (i == S31P_IRAM) {
			if (!s31_fw_in_range(sec->addr, sec->size, S31_XIP_WIFI_IRAM_BASE,
					     S31_XIP_WIFI_IRAM_CAPACITY))
				return -EINVAL;
		} else if (role == ESP32S31_RADIO_WPAN) {
			/* ZB MAC DMA uses raw addresses and requires identity-mapped HP SRAM. */
			if (!s31_fw_in_range(sec->addr, sec->size,
					     S31_XIP_WPAN_RAM_BASE, S31_XIP_WPAN_RAM_SIZE))
				return -EINVAL;
		} else if (!s31_fw_in_range(sec->addr, sec->size, arena, S31_XIP_RAM_SIZE)) {
			return -EINVAL;
		}

		if (i != S31P_BSS) {
			file_size = i <= S31P_RODATA ? PAGE_ALIGN(sec->size) : sec->size;
			if (sec->offset < S31P_HEADER_SIZE ||
			    !s31_fw_in_range(sec->offset, file_size, 0, image_size))
				return -EINVAL;
			for (j = 0; j < i; j++) {
				const struct s31_fw_section *prev = &image->sections[j];
				u32 prev_size = j <= S31P_RODATA ? PAGE_ALIGN(prev->size) : prev->size;

				if (s31_fw_overlaps(sec->offset, file_size, prev->offset, prev_size))
					return -EINVAL;
			}
		}
		for (j = 0; j < i; j++) {
			const struct s31_fw_section *prev = &image->sections[j];
			u32 length = i <= S31P_RODATA ? PAGE_ALIGN(sec->size) : sec->size;
			u32 prev_length = j <= S31P_RODATA ? PAGE_ALIGN(prev->size) : prev->size;

			if (s31_fw_overlaps(sec->addr, length, prev->addr, prev_length))
				return -EINVAL;
		}
		for (k = 0; k < ESP32S31_RADIO_ROLES; k++) {
			const struct s31_fw_role *other = &s31_roles[k];

			if (!other->header || k == role || i < S31P_IRAM)
				continue;
			for (j = S31P_IRAM; j < S31P_SEGMENTS; j++)
				if (s31_fw_overlaps(sec->addr, sec->size,
						    other->sections[j].addr,
						    other->sections[j].size))
					return -EINVAL;
		}
	}
	return image->sections[S31P_TEXT].size ? 0 : -ENOEXEC;
}

static bool s31_fw_export_addr_ok(const struct s31_fw_role *image,
				  enum s31_fw_symbol_type type, u32 addr)
{
	const struct s31_fw_section *sec = image->sections;

	switch (type) {
	case S31_FN:
		return !(addr & 1) && (s31_fw_in_section(&sec[S31P_TEXT], addr, 2) ||
				     s31_fw_in_section(&sec[S31P_IRAM], addr, 2));
	case S31_RO:
		return IS_ALIGNED(addr, sizeof(u32)) &&
		       s31_fw_in_section(&sec[S31P_RODATA], addr, sizeof(u32));
	case S31_RW:
		return IS_ALIGNED(addr, sizeof(u32)) &&
		       (s31_fw_in_section(&sec[S31P_DATA], addr, sizeof(u32)) ||
			s31_fw_in_section(&sec[S31P_BSS], addr, sizeof(u32)));
	}
	return false;
}

static int s31_fw_validate_symbols(const struct s31_fw_role *image,
				   const struct s31p_header *header,
				   unsigned int role,
				   struct s31_radio_fw_exports *exports)
{
	u32 n = le32_to_cpu(header->export_count);
	u32 m = le32_to_cpu(header->import_count);
	u32 vectors = le32_to_cpu(header->vectors_va);
	u32 limit = (S31P_HEADER_SIZE - sizeof(*header)) / sizeof(struct s31p_symbol);
	unsigned int i, j, need = 0;
	bool common = role == ESP32S31_RADIO_COMMON;

	if (n > limit || m > limit - n || (!common && (m || vectors)) ||
	    (common && (!IS_ALIGNED(vectors, sizeof(u32)) ||
			!s31_fw_in_section(&image->sections[S31P_DATA], vectors, 192))))
		return -EINVAL;

	for (i = 0; i < n + m; i++) {
		const struct s31p_symbol *sym = &header->symbols[i];
		u32 addr = le32_to_cpu(sym->addr);

		if (!sym->name[0] || !memchr(sym->name, 0, sizeof(sym->name)))
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (!strcmp(sym->name, header->symbols[j].name) ||
			    (i >= n && j >= n && sym->addr == header->symbols[j].addr))
				return -EINVAL;
		if (i >= n) {
			unsigned long target = s31_fw_import_lookup(sym->name, false);

			if (!IS_ALIGNED(addr, sizeof(u32)) ||
			    !s31_fw_in_section(&image->sections[S31P_DATA], addr, sizeof(u32)) ||
			    s31_fw_overlaps(addr, sizeof(u32), vectors, 192) ||
			    !target || target == ULONG_MAX)
				return -ENOENT;
			continue;
		}

		for (j = 0; j < ARRAY_SIZE(s31_role_exports); j++) {
			const struct s31_fw_export_desc *desc = &s31_role_exports[j];

			if (desc->role != role || strcmp(desc->name, sym->name))
				continue;
			if (!s31_fw_export_addr_ok(image, desc->type, addr))
				return -ENOEXEC;
			*(unsigned long *)((u8 *)exports + desc->offset) = addr;
			break;
		}
		if (j == ARRAY_SIZE(s31_role_exports))
			return -ENOEXEC;
	}
	for (i = 0; i < ARRAY_SIZE(s31_role_exports); i++)
		need += s31_role_exports[i].role == role;
	return need == n ? 0 : -ENOEXEC;
}

static int s31_fw_check_crc(const struct s31_fw_role *image,
			     struct s31p_header *header, u32 image_size)
{
	__le32 expected = header->header_crc;
	u32 crc = ~0U, offset;
	void *buffer;
	int ret = 0;

	header->header_crc = 0;
	if ((crc32_le(~0U, (u8 *)header, S31P_HEADER_SIZE) ^ ~0U) != le32_to_cpu(expected))
		ret = -EBADMSG;
	header->header_crc = expected;
	if (ret)
		return ret;

	buffer = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;
	for (offset = S31P_HEADER_SIZE; offset < image_size; ) {
		u32 length = min_t(u32, image_size - offset, PAGE_SIZE);

		ret = s31_fw_read(image, offset, length, buffer);
		if (ret)
			break;
		crc = crc32_le(crc, buffer, length);
		offset += length;
	}
	kfree(buffer);
	if (ret)
		return ret;
	return (crc ^ ~0U) == le32_to_cpu(header->body_crc) ? 0 : -EBADMSG;
}

static int s31_fw_apply_templates(const struct s31_fw_role *image,
				    const struct s31p_header *header)
{
	unsigned int i;
	u32 exports = le32_to_cpu(header->export_count);
	u32 imports = le32_to_cpu(header->import_count);
	u32 vectors = le32_to_cpu(header->vectors_va);

	for (i = S31P_IRAM; i <= S31P_DATA; i++) {
		const struct s31_fw_section *sec = &image->sections[i];
		int ret;

		if (!sec->size)
			continue;
		ret = s31_fw_read(image, sec->offset, sec->size, (void *)(uintptr_t)sec->addr);
		if (ret)
			return ret;
		if (i == S31P_IRAM)
			flush_icache_range(sec->addr, sec->addr + sec->size);
	}
	if (image->sections[S31P_BSS].size)
		memset((void *)(uintptr_t)image->sections[S31P_BSS].addr, 0,
		       image->sections[S31P_BSS].size);
	for (i = exports; i < exports + imports; i++) {
		const struct s31p_symbol *symbol = &header->symbols[i];

		*(u32 *)(uintptr_t)le32_to_cpu(symbol->addr) =
			s31_fw_import_lookup(symbol->name, false);
	}
	if (vectors)
		memcpy((void *)(uintptr_t)vectors, _mtvt_table, 192);
	return 0;
}

bool s31_radio_fw_present(unsigned int role)
{
	return role < ESP32S31_RADIO_ROLES && s31_roles[role].flash_span;
}

int s31_radio_fw_attach(unsigned int role)
{
	struct s31_radio_fw_exports exports = s31_fw;
	struct s31_fw_role *image;
	struct s31p_header *header;
	unsigned int i;
	u32 size;
	int ret;

	static_assert(sizeof(struct s31p_header) == 128);
	static_assert(sizeof(struct s31p_symbol) == 52);
	static_assert(sizeof(unsigned long) == 4);
	if (role >= ESP32S31_RADIO_ROLES || !s31_radio_rootfs)
		return -ENODEV;
	image = &s31_roles[role];
	if (image->header)
		return 0;
	if (!image->flash_span)
		return -ENOENT;

	header = kmalloc(S31P_HEADER_SIZE, GFP_KERNEL);
	if (!header)
		return -ENOMEM;
	ret = s31_fw_read(image, 0, S31P_HEADER_SIZE, header);
	if (ret)
		goto free;
	size = le32_to_cpu(header->image_size);
	if (le32_to_cpu(header->magic) != S31P_MAGIC ||
	    le32_to_cpu(header->version) != S31P_VERSION ||
	    le32_to_cpu(header->role) != role ||
	    size <= S31P_HEADER_SIZE || size > image->flash_span ||
	    (role && (!s31_roles[ESP32S31_RADIO_COMMON].header ||
		      memcmp(header->generation, s31_roles[ESP32S31_RADIO_COMMON].header->generation,
			     S31P_GENERATION_SIZE)))) {
		ret = -ENOEXEC;
		goto free;
	}
	ret = s31_fw_check_crc(image, header, size);
	if (ret)
		goto free;
	ret = s31_fw_validate_segments(image, header, role, size);
	if (ret)
		goto free;
	ret = s31_fw_validate_symbols(image, header, role, &exports);
	if (ret)
		goto free;
	ret = s31_fw_apply_templates(image, header);
	if (ret)
		goto free;
	for (i = S31P_TEXT; i <= S31P_RODATA; i++) {
		const struct s31_fw_section *sec = &image->sections[i];

		if (!sec->size)
			continue;
		ret = esp32s31_radio_xip_map(sec->addr, image->flash_offset + sec->offset,
					    PAGE_ALIGN(sec->size), i == S31P_TEXT);
		if (ret)
			goto unmap;
	}
	if (role == ESP32S31_RADIO_COMMON && READ_ONCE(*exports.abi_version) != S31P_VERSION + 1) {
		ret = -EPROTONOSUPPORT;
		goto unmap;
	}
	/* Only this role's pointers changed; publish each independently.
	 * Other roles remain live while optional WPAN is attached. */
	for (i = 0; i < ARRAY_SIZE(s31_role_exports); i++) {
		const struct s31_fw_export_desc *desc = &s31_role_exports[i];
		unsigned long *dest = (void *)((u8 *)&s31_fw + desc->offset);
		const unsigned long *src = (void *)((u8 *)&exports + desc->offset);

		if (desc->role == role)
			WRITE_ONCE(*dest, *src);
	}
	smp_store_release(&image->header, header);
	pr_info("esp32s31-radio: S31P role %u attached from rootfs NOR offset %#x (%u bytes)\n",
		role, image->flash_offset, size);
	return 0;
unmap:
	while (i--) {
		const struct s31_fw_section *sec = &image->sections[i];

		if (sec->size)
			esp32s31_radio_xip_unmap(sec->addr, PAGE_ALIGN(sec->size));
	}
free:
	kfree(header);
	memset(image->sections, 0, sizeof(image->sections));
	return ret;
}

size_t s31_radio_fw_wifi_iram_size(void)
{
	unsigned int role;
	u32 end = S31_XIP_WIFI_IRAM_BASE;

	for (role = 0; role < ESP32S31_RADIO_ROLES; role++) {
		const struct s31_fw_role *image = &s31_roles[role];
		const struct s31_fw_section *sec = &image->sections[S31P_IRAM];

		if (image->header && sec->size)
			end = max(end, sec->addr + sec->size);
	}
	return end - S31_XIP_WIFI_IRAM_BASE;
}

bool s31_radio_fw_errno_slot_valid(const int *slot)
{
	const u32 address = (u32)(uintptr_t)slot;
	unsigned int role;

	if (!IS_ALIGNED(address, sizeof(*slot)))
		return false;
	for (role = 0; role < ESP32S31_RADIO_ROLES; role++) {
		const struct s31_fw_role *image = &s31_roles[role];

		if (image->header && (s31_fw_in_section(&image->sections[S31P_DATA], address, sizeof(*slot)) ||
				     s31_fw_in_section(&image->sections[S31P_BSS], address, sizeof(*slot))))
			return true;
	}
	return false;
}

int s31_radio_fw_reset(void)
{
	unsigned int role;

	for (role = 0; role < ESP32S31_RADIO_ROLES; role++) {
		const struct s31_fw_role *image = &s31_roles[role];
		int ret;

		if (!image->header)
			continue;
		ret = s31_fw_apply_templates(image, image->header);
		if (ret)
			return ret;
	}
	return 0;
}

static int s31_fw_register_extent_locked(unsigned int role, u32 offset, u32 span)
{
	unsigned int j;

	if (role >= ESP32S31_RADIO_ROLES || !s31_radio_rootfs)
		return -EINVAL;
	if (s31_roles[role].flash_span) {
		if (s31_roles[role].flash_offset == offset &&
		    s31_roles[role].flash_span == span)
			return 0;
		return -EINVAL;
	}
	if (!IS_ALIGNED(offset, PAGE_SIZE) || !IS_ALIGNED(span, PAGE_SIZE) ||
	    span < 2 * PAGE_SIZE ||
	    !s31_fw_in_range(offset, span, s31_radio_root_offset, s31_radio_rootfs->size))
		return -EINVAL;
	for (j = 0; j < ESP32S31_RADIO_ROLES; j++)
		if (s31_fw_overlaps(offset, span, s31_roles[j].flash_offset, s31_roles[j].flash_span))
			return -EINVAL;
	s31_roles[role].flash_offset = offset;
	s31_roles[role].flash_span = span;
	return 0;
}

int s31_radio_fw_register_extent(enum esp32s31_radio_role role, struct device_node *np)
{
	u32 extent[2];
	int ret;

	if (role >= ESP32S31_RADIO_ROLES)
		return -EINVAL;
	if (!np)
		return s31_roles[role].flash_span ? 0 : -ENOENT;
	ret = of_property_read_u32_array(np, "espressif,xip-extent", extent, 2);
	if (ret == -EINVAL)
		return s31_roles[role].flash_span ? 0 : -ENOENT;
	if (ret)
		return ret;
	return s31_fw_register_extent_locked(role, extent[0], extent[1]);
}

static int s31_fw_open_mtd_for_extent(u32 hint_offset, u32 hint_span)
{
	static const char *const candidates[] = { "radio-bundle", "rootfs" };
	bool any_found = false;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(candidates); i++) {
		struct mtd_info *mtd = get_mtd_device_nm(candidates[i]);
		u64 ofs;

		if (IS_ERR(mtd))
			continue;
		any_found = true;
		ofs = mtd_get_master_ofs(mtd, 0);
		if (!(mtd->flags & MTD_WRITEABLE) &&
		    ofs < S31_XIP_FLASH_MAP_SIZE &&
		    mtd->size <= S31_XIP_FLASH_MAP_SIZE - ofs &&
		    s31_fw_in_range(hint_offset, hint_span, ofs, mtd->size)) {
			s31_radio_rootfs = mtd;
			s31_radio_root_offset = ofs;
			return 0;
		}
		put_mtd_device(mtd);
	}
	return any_found ? -EINVAL : -EPROBE_DEFER;
}

int s31_radio_fw_load(struct device *device)
{
	u32 records[ESP32S31_RADIO_ROLES * 3];
	u32 extent[2];
	bool has_single = false;
	int count, i, ret;

	if (esp32s31_radio_wifi_iram_get() != (void *)S31_XIP_WIFI_IRAM_BASE)
		return -ENODEV;

	ret = of_property_read_u32_array(device->of_node, "espressif,xip-extent", extent, 2);
	if (!ret) {
		has_single = true;
	} else if (ret != -EINVAL) {
		return dev_err_probe(device, ret, "invalid espressif,xip-extent\n");
	}

	count = of_property_count_u32_elems(device->of_node, "espressif,cramfs-xip-extents");
	if (count > 0) {
		if (count % 3 || count > ARRAY_SIZE(records))
			return dev_err_probe(device, -EINVAL, "invalid espressif,cramfs-xip-extents\n");
		ret = of_property_read_u32_array(device->of_node, "espressif,cramfs-xip-extents",
						 records, count);
		if (ret)
			return dev_err_probe(device, ret, "failed to read espressif,cramfs-xip-extents\n");
	} else {
		count = 0;
	}

	if (!has_single && !count)
		return dev_err_probe(device, -EINVAL, "missing S31P XIP extent\n");

	ret = s31_fw_open_mtd_for_extent(has_single ? extent[0] : records[1],
					 has_single ? extent[1] : records[2]);
	if (ret)
		return dev_err_probe(device, ret, "no immutable MTD partition for S31P XIP firmware\n");

	if (has_single) {
		ret = s31_fw_register_extent_locked(ESP32S31_RADIO_COMMON, extent[0], extent[1]);
		if (ret)
			goto fail;
	}

	for (i = 0; i < count; i += 3) {
		ret = s31_fw_register_extent_locked(records[i], records[i + 1], records[i + 2]);
		if (ret)
			goto fail;
	}

	ret = s31_radio_fw_attach(ESP32S31_RADIO_COMMON);
	if (!ret)
		return 0;
fail:
	s31_radio_fw_unload();
	return dev_err_probe(device, ret, "invalid S31P XIP firmware\n");
}

void s31_radio_fw_unload(void)
{
	unsigned int role, i;

	/* The platform owner has stopped all native tasks and IRQ callbacks. */
	for (role = ESP32S31_RADIO_ROLES; role-- > 0; ) {
		struct s31_fw_role *image = &s31_roles[role];

		if (!image->header)
			continue;
		for (i = S31P_TEXT; i <= S31P_RODATA; i++) {
			const struct s31_fw_section *sec = &image->sections[i];

			if (sec->size)
				esp32s31_radio_xip_unmap(sec->addr, PAGE_ALIGN(sec->size));
		}
		kfree(image->header);
	}
	memset(s31_roles, 0, sizeof(s31_roles));
	memset(&s31_fw, 0, sizeof(s31_fw));
	if (s31_radio_rootfs) {
		put_mtd_device(s31_radio_rootfs);
		s31_radio_rootfs = NULL;
	}
}

/* These dispatchers run in the existing native-RTOS task context. */
void s31_radio_stack_task(void *arg)
{
	uintptr_t features = (uintptr_t)arg;
	bool wifi = features & S31_RADIO_FEATURE_WIFI;
	bool bt = features & S31_RADIO_FEATURE_BLUETOOTH;
	int rc;

	rc = s31_fw.common_prepare();
	if (!rc && wifi)
		rc = s31_fw.wifi_prepare();
	if (!rc)
		rc = s31_fw.common_coex();
	if (!rc && wifi)
		rc = s31_fw.wifi_start(features);
	s31_radio_report_wifi_init(rc);
	s31_radio_report_bt_init(rc ?: (bt ? s31_fw.bt_init() : 0));
}

void s31_radio_shutdown_task(void *arg)
{
	uintptr_t features = (uintptr_t)arg;
	int bt = 0, wifi = 0;

	if (features & S31_RADIO_FEATURE_BLUETOOTH)
		bt = s31_fw.bt_deinit();
	if (features & S31_RADIO_FEATURE_WIFI)
		wifi = s31_fw.wifi_deinit();
	s31_radio_report_shutdown(bt ?: wifi);
}

void s31_radio_bt_enable_task(void *arg) { s31_fw.bt_enable_task(arg); }
void s31_radio_bt_disable_task(void *arg) { s31_fw.bt_disable_task(arg); }
int s31_radio_vhci_try_send(u8 *frame, u16 length)
{
	return s31_fw.vhci_try_send(frame, length);
}
int s31_radio_coex_status(u8 type, u8 op, u8 status)
{
	if (!s31_fw.coex_status)
		return -EOPNOTSUPP;
	return s31_fw.coex_status(type, op, status);
}
void s31_radio_wifi_scan_task(void *arg) { s31_fw.wifi_scan_task(arg); }
void s31_radio_wifi_control_task(void *arg)
{
	struct s31_wifi_control *request = arg;

	if (request->operation >= S31_RADIO_SECURITY_CAP &&
	    request->operation <= S31_RADIO_DS_SIGN)
		s31_fw.security_control_task(arg);
	else if (request->operation >= S31_RADIO_WPAN_CAP &&
		 request->operation <= S31_RADIO_WPAN_ED) {
		if (!smp_load_acquire(&s31_roles[ESP32S31_RADIO_WPAN].header))
			s31_radio_wifi_control_complete(-ENODEV);
		else
			s31_fw.wpan_control_task(arg);
	} else if (!s31_fw.wifi_control_task) {
		s31_radio_wifi_control_complete(-ENODEV);
	} else {
		s31_fw.wifi_control_task(arg);
	}
}
int s31_radio_wpan_hw_transmit(const u8 *frame, bool cca)
{
	if (!smp_load_acquire(&s31_roles[ESP32S31_RADIO_WPAN].header) ||
	    !s31_fw.wpan_transmit)
		return -ENODEV;
	return s31_fw.wpan_transmit(frame, cca);
}
int s31_radio_wifi_try_send_interface(u8 interface, u8 *frame, u16 length)
{
	return s31_fw.wifi_try_send_interface(interface, frame, length);
}
void s31_radio_wifi_connect_task(void *arg) { s31_fw.wifi_connect_task(arg); }
void s31_radio_wifi_disconnect_task(void *arg)
{
	s31_fw.wifi_disconnect_task(arg);
}
int s31_radio_wifi_read_mac(u8 *mac) { return s31_fw.wifi_read_mac(mac); }
void s31_radio_wifi_clock_enable(void) { s31_fw.wifi_clock_enable(); }
void s31_radio_wifi_clock_disable(void) { s31_fw.wifi_clock_disable(); }
int s31_radio_wifi_try_send(u8 *frame, u16 length)
{
	return s31_fw.wifi_try_send(frame, length);
}
void s31_rtos_init(void) { s31_fw.rtos_init(); }
void s31_rtos_tick(void) { s31_fw.rtos_tick(); }
u64 s31_linux_timer_next_deadline_ns(void) { return s31_fw.timer_next_deadline_ns(); }
void s31_rtos_free(void *ptr) { s31_fw.rtos_free(ptr); }
void s31_rtos_task_release(void *cookie) { s31_fw.rtos_task_release(cookie); }
int xTaskCreatePinnedToCore(void (*task)(void *), const char *name,
			  u32 stack_size, void *arg, u32 priority,
			  void *task_handle, int core_id)
{
	return s31_fw.task_create_pinned(task, name, stack_size, arg, priority,
					 task_handle, core_id);
}
u32 *s31_radio_fw_isr_depth(void) { return s31_fw.rtos_isr_depth; }
