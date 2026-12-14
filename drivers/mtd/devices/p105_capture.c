// SPDX-License-Identifier: GPL-2.0-only
/* Read both P105 flash views through the bound driver's canonical page reader. */
#include <linux/capability.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

static unsigned int bus = UINT_MAX, cau = UINT_MAX, block = UINT_MAX;
module_param(bus, uint, 0444);
module_param(cau, uint, 0444);
module_param(block, uint, 0444);
static bool vfl;
module_param(vfl, bool, 0444);
MODULE_PARM_DESC(vfl, "Capture both 16 GB VFL banks in SLC view on every lane");

static bool all;
module_param(all, bool, 0444);
MODULE_PARM_DESC(all, "Read every block, lane and page of one view (needs view=)");
static char *view;
module_param(view, charp, 0444);
MODULE_PARM_DESC(view, "all=1 view: mlc (256 pages/block) or slc (128 pages/block)");
static unsigned int first, count = UINT_MAX;
module_param(first, uint, 0444);
MODULE_PARM_DESC(first, "all=1: first block (default 0)");
module_param(count, uint, 0444);
MODULE_PARM_DESC(count, "all=1: number of blocks (default: through the last block)");

static struct device *parent, *child;
static u32 buses, caus, blocks, normal_pages, slc_pages, lanes;
static u32 pages_per_group, record_count;
static bool legacy, ranged, range_slc;
static u32 first_block;

struct ppns_record {
	u8 magic[4];
	u8 version, bus, cau, status;
	__le32 row, length;
	u8 raw[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
};

struct capture {
	struct mutex lock;
	u32 next, size;
	loff_t offset;
	int error;
	struct ppns_record record;
	u8 data[APPLE_PPN_PAGE_SIZE], oob[APPLE_PPN_OOB_SIZE];
};

static int match_controller(struct device *dev, const void *unused)
{
	return of_device_is_compatible(dev->of_node, "apple,s5l8940x-fmi");
}

static int match_sftl(struct device *dev, const void *controller)
{
	return !strcmp(to_platform_device(dev)->name, "apple-sftl") &&
	       dev->parent == controller;
}

/* Only a provider whose parent is bound to the apple-h2fmi driver (the only
 * driver that registers a page reader) is read from here.
 * The parent owns the provider and unregisters the child before freeing it.
 * Call with both devices locked in driver-core order.
 */
static const struct apple_ppn *bound_provider(void)
{
	const struct apple_ppn *ppn = dev_get_platdata(child);

	if (!device_is_registered(child) || !device_is_bound(parent) ||
	    strcmp(dev_driver_string(parent), "apple-h2fmi") ||
	    !device_is_bound(child) || strcmp(dev_driver_string(child), "apple-sftl") ||
	    !ppn || ppn->dev != parent || !ppn->ops || !ppn->ops->read_page)
		return NULL;
	return ppn;
}

static int capture_geometry(void)
{
	const struct apple_ppn *ppn = bound_provider();

	if (!ppn)
		return -ENODEV;
	/* Match the same provider tuples as apple_sftl_load(). */
	if (ppn->buses != 2)
		return -EOPNOTSUPP;
	if (ppn->caus == 8 && ppn->blocks == 2088 && ppn->pages == 128)
		legacy = true;
	else if (ppn->caus != 2 || ppn->blocks != 1064 || ppn->pages != 256)
		return -EOPNOTSUPP;

	buses = ppn->buses;
	caus = ppn->caus;
	blocks = ppn->blocks;
	normal_pages = ppn->pages;
	slc_pages = normal_pages / 2;
	lanes = buses * caus;
	if (vfl || all) {
		u32 nblocks;

		if (legacy || (vfl && all))
			return -EOPNOTSUPP;
		if (bus != UINT_MAX || cau != UINT_MAX || block != UINT_MAX)
			return -EINVAL;
		ranged = true;
		if (vfl) {
			range_slc = true;
			first_block = blocks - 2;
			nblocks = 2;
		} else {
			if (!view || (strcmp(view, "mlc") && strcmp(view, "slc")))
				return -EINVAL;
			range_slc = !strcmp(view, "slc");
			if (first >= blocks)
				return -EINVAL;
			nblocks = min(count, blocks - first);
			if (!nblocks)
				return -EINVAL;
			first_block = first;
		}
		pages_per_group = range_slc ? slc_pages : normal_pages;
		record_count = nblocks * lanes * pages_per_group;
	} else {
		if (bus >= buses || cau >= caus || block >= blocks)
			return -EINVAL;
		pages_per_group = normal_pages + slc_pages;
		record_count = (lanes + (block > 0) + (block + 1 < blocks)) *
			       pages_per_group;
	}
	return 0;
}

static int read_record(struct capture *s)
{
	struct ppns_record *r = &s->record;
	const struct apple_ppn *ppn;
	u32 index = s->next / pages_per_group;
	u32 page = s->next % pages_per_group;
	u32 physical = block;
	bool slc = ranged ? range_slc : page >= normal_pages;
	bool no_data;
	int ret, i;

	if (ranged) {
		physical = first_block + index / lanes;
		index %= lanes;
	}
	if (index < lanes) {
		/* Preserve the v1 stream order. Use SFTL lane order in v2. */
		r->bus = legacy ? index / caus : index % buses;
		r->cau = legacy ? index % caus : index / buses;
	} else {
		r->bus = bus;
		r->cau = cau;
		physical = index == lanes && block ? block - 1 : block + 1;
	}
	if (slc && !ranged)
		page -= normal_pages;

	r->status = 0;
	device_lock(parent);
	device_lock(child);
	ppn = bound_provider();
	if (!ppn || ppn->buses != buses || ppn->caus != caus ||
	    ppn->blocks != blocks || ppn->pages != normal_pages)
		ret = -ENODEV;
	else
		ret = ppn->ops->read_page(ppn->priv, r->bus, r->cau, physical, page,
					  slc, s->data, s->oob, &r->status);
	device_unlock(child);
	device_unlock(parent);
	/* v2 can distinguish a retired row or an SLC view without a data
	 * phase from a real page. Neither supplies data to copy.
	 */
	no_data = !legacy && ((!ret && r->status == 0x45) ||
			     (ret == -EIO && slc && r->status == 0x61));
	/* Whole-view mode records any other failed read (an uncorrectable page,
	 * or an MLC read of an SLC-programmed block) as a header-only record
	 * carrying its status. Status 0 and the data statuses still stop.
	 */
	if (all && !legacy && ret == -EIO && r->status && r->status != 0x40 &&
	    r->status != 0x42 && r->status != 0x49)
		no_data = true;
	if (ret && !no_data)
		return ret;
	if (!no_data && r->status != 0x40 && r->status != 0x42 && r->status != 0x49)
		return -EIO;
	memcpy(r->magic, "PPNS", 4);
	r->version = legacy ? 1 : 2;
	/* CAU starts at bit 19 on both packages. The 16 GB package uses
	 * eight page bits and a four-bit CAU field, so SLC selects bit 23.
	 */
	r->row = cpu_to_le32((slc ? BIT(legacy ? 22 : 23) : 0) |
			     (r->cau << 19) | (physical << (legacy ? 7 : 8)) | page);
	r->length = cpu_to_le32(no_data ? 0 : sizeof(r->raw));
	s->size = no_data ? offsetof(struct ppns_record, raw) : sizeof(*r);
	if (no_data)
		return 0;
	for (i = 0; i < 4; i++) {
		u8 *dst = r->raw + 4112 * i;
		const u8 *data = s->data + 4096 * i;

		memcpy(dst, data, 1024);
		memcpy(dst + 1024, s->oob + 16 * i, 16);
		memcpy(dst + 1040, data + 1024, 3072);
	}
	return 0;
}

static int capture_open(struct inode *inode, struct file *file)
{
	struct capture *s;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (file->f_mode & FMODE_WRITE)
		return -EROFS;
	s = kvzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	file->private_data = s;
	return stream_open(inode, file);
}

static ssize_t capture_read(struct file *file, char __user *out, size_t count, loff_t *pos)
{
	struct capture *s = file->private_data;
	ssize_t ret;

	if (!count)
		return 0;
	if (mutex_lock_interruptible(&s->lock))
		return -ERESTARTSYS;
	ret = s->error;
	if (ret)
		goto out;
	if (s->offset == s->size) {
		if (s->next == record_count)
			goto out;
		ret = read_record(s);
		if (ret) {
			s->error = ret;
			goto out;
		}
		s->next++;
		s->offset = 0;
	}
	ret = simple_read_from_buffer(out, count, &s->offset, &s->record, s->size);
out:
	mutex_unlock(&s->lock);
	return ret;
}

static int capture_release(struct inode *inode, struct file *file)
{
	kvfree(file->private_data);
	return 0;
}

static const struct file_operations capture_ops = {
	.owner = THIS_MODULE,
	.open = capture_open,
	.read = capture_read,
	.release = capture_release,
};

static struct miscdevice capture_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "p105-capture",
	.fops = &capture_ops,
	.mode = 0400,
};

static int __init capture_init(void)
{
	int ret;

	static_assert(sizeof(struct ppns_record) == 16 + 16448);
	if (!of_machine_is_compatible("apple,p105ap") &&
	    !of_machine_is_compatible("apple,p107ap"))
		return -ENODEV;
	parent = bus_find_device(&platform_bus_type, NULL, NULL, match_controller);
	if (!parent)
		return -ENODEV;
	child = bus_find_device(&platform_bus_type, NULL, parent, match_sftl);
	if (!child) {
		put_device(parent);
		return -ENODEV;
	}
	device_lock(parent);
	device_lock(child);
	ret = capture_geometry();
	device_unlock(child);
	device_unlock(parent);
	if (!ret)
		ret = misc_register(&capture_device);
	if (ret) {
		put_device(child);
		put_device(parent);
	}
	return ret;
}

static void __exit capture_exit(void)
{
	misc_deregister(&capture_device);
	put_device(child);
	put_device(parent);
}

module_init(capture_init);
module_exit(capture_exit);
MODULE_DESCRIPTION("Read-only P105 normal/SLC PPNS capture (probe, VFL and whole-view modes)");
MODULE_LICENSE("GPL");
