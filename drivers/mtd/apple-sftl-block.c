// SPDX-License-Identifier: GPL-2.0-only
/* Block frontend for Apple's VFL/SwissPPNFTL logical medium. */
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/highmem.h>
#include <linux/idr.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn-access.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>

#include "apple-sftl.h"
#include "apple-sftl-lwvm.h"

#define SFTL_BLOCK_NAME "apple-sftl"
#define SFTL_DISK_MINORS 16
#define SFTL_LOGICAL_BYTES 4096U
/* The largest request, in 4 KiB pages: read ahead as one provider command. */
#define SFTL_PREFETCH_PAGES 128U

struct sftl_view;

struct sftl_disk {
	struct apple_sftl *ftl;
	struct blk_mq_tag_set tags;
	struct gendisk *disk;
	struct mutex io_lock; /* serializes requests using buffer */
	u8 *buffer;
	unsigned int id;
	unsigned int lpp;
	bool dead;
	bool writable;
	bool discard;	/* offered to the block layer, see sftl_offer_discard */
	/*
	 * The LwVM write fence. A fenced disk takes writes in two places only:
	 * the two LwVM header pages, which the install system writes, and the
	 * Linux and XBOOTLDR partitions of a verified header pair (fence, when
	 * fence_open). A header write makes the fence stale; it is built again
	 * from the medium before the next write that needs it. foreign holds
	 * every chunk a header gave to an iOS partition since this disk was
	 * probed: no later header opens those for writing before a reboot.
	 * A header write makes the view's map stale too (view_stale).
	 */
	bool fenced;
	bool fence_open;
	bool fence_stale;
	u64 media_bytes;
	u32 header_page[2];
	u8 *headers;
	struct apple_sftl_lwvm_fence fence;
	DECLARE_BITMAP(foreign, APPLE_SFTL_LWVM_CHUNKS);
	struct sftl_view *view;
	bool view_stale;
};

/*
 * The LwVM partitions that iOS stored in scattered chunks, which the
 * partition parser cannot add to the main disk. The view disk reads and
 * writes the parent's pages through the chunk map, under the parent's
 * lock and with its buffer. A write goes through the parent's fence page
 * run by page run, so it lands only in chunks of a Linux partition, in
 * the partition's order. After a header write the map is read again from
 * the medium before the view's next request.
 */
struct sftl_view {
	struct sftl_disk *parent;
	struct blk_mq_tag_set tags;
	struct gendisk *disk;
	struct apple_sftl_lwvm_view map;
};

static DEFINE_IDA(sftl_disk_ids);
static int sftl_major;

/*
 * A discard is written into the journal that iOS replays, as a TRIM record
 * in iOS's own format. Linux replays such records, its own and iOS's. A
 * record iOS rejected would stop its FTL from mounting, so a disk offers
 * discard only where its layout says a device has booted iOS after such
 * records (native_trim), or where this is set (apple_sftl.discard=1).
 */
static bool sftl_offer_discard;
module_param_named(discard, sftl_offer_discard, bool, 0444);
MODULE_PARM_DESC(discard, "Offer discard and write native TRIM records on every layout (default: where the layout's FTL is known to replay them)");

/*
 * The blocking queue and this lock keep the preallocated buffer exclusive.
 * The view passes its map: each 4 KiB page is looked up in it, so a request
 * can cross chunks in any order.
 */
static int sftl_read_request(struct sftl_disk *sftl, struct request *request,
			     const struct apple_sftl_lwvm_view *view)
{
	struct req_iterator iterator;
	struct bio_vec bvec;
	u64 position = (u64)blk_rq_pos(request) << SECTOR_SHIFT;
	u64 end = position + blk_rq_bytes(request), at;
	u32 cached = U32_MAX, logical[SFTL_PREFETCH_PAGES];
	unsigned int n = 0;

	/* Name the request's pages to the FTL first: it reads them ahead in
	 * as few commands as the provider allows.
	 */
	for (at = round_down(position, SFTL_LOGICAL_BYTES); at < end && n < ARRAY_SIZE(logical);
	     at += SFTL_LOGICAL_BYTES) {
		u64 source = at;

		if (view && apple_sftl_lwvm_view_map(view, at, &source) != APPLE_SFTL_LWVM_PAGE_DISK)
			continue;
		logical[n++] = source >> 12;
	}
	apple_sftl_prefetch(sftl->ftl, logical, n);

	rq_for_each_segment(bvec, request, iterator) {
		unsigned int done = 0;

		while (done < bvec.bv_len) {
			enum apple_sftl_lwvm_page page = APPLE_SFTL_LWVM_PAGE_DISK;
			unsigned int offset = position & (SFTL_LOGICAL_BYTES - 1);
			unsigned int length = min(bvec.bv_len - done,
						  SFTL_LOGICAL_BYTES - offset);
			u64 source = position;
			const u8 *from;
			void *mapped;
			u32 logical;
			int ret;

			if (view)
				page = apple_sftl_lwvm_view_map(view, position, &source);
			if (page == APPLE_SFTL_LWVM_PAGE_HEADER) {
				from = view->header + offset;
			} else if (page == APPLE_SFTL_LWVM_PAGE_ZERO) {
				from = NULL;
			} else {
				logical = source >> 12;
				if (logical != cached) {
					ret = apple_sftl_read(sftl->ftl, logical, sftl->buffer);
					if (ret)
						return ret;
					cached = logical;
				}
				from = sftl->buffer + offset;
			}
			mapped = kmap_local_page(bvec.bv_page);
			if (from)
				memcpy(mapped + bvec.bv_offset + done, from, length);
			else
				memset(mapped + bvec.bv_offset + done, 0, length);
			kunmap_local(mapped);
			done += length;
			position += length;
		}
	}
	return 0;
}

/*
 * Read both header pages and build the fence from them. Called with the
 * I/O lock held. Without a verified pair, or with one that gives Linux a
 * chunk iOS owned since the probe, only the header pages stay writable.
 */
static void sftl_build_fence(struct sftl_disk *sftl, struct device *dev)
{
	u8 *primary = sftl->headers, *backup = primary + SFTL_LOGICAL_BYTES;
	int ret;

	sftl->fence_open = false;
	sftl->fence_stale = false;
	ret = apple_sftl_read(sftl->ftl, sftl->header_page[0], primary);
	if (!ret)
		ret = apple_sftl_read(sftl->ftl, sftl->header_page[1], backup);
	if (ret) {
		/* Not known: look again before the next write. */
		sftl->fence_stale = true;
		dev_warn_ratelimited(dev, "LwVM headers not read (%d), partitions read-only\n",
				     ret);
		return;
	}
	/* What either copy gives iOS stays iOS's until the next boot. */
	apple_sftl_lwvm_foreign_chunks(primary, sftl->media_bytes, sftl->foreign);
	apple_sftl_lwvm_foreign_chunks(backup, sftl->media_bytes, sftl->foreign);
	ret = apple_sftl_lwvm_build_fence(primary, backup, sftl->media_bytes, &sftl->fence);
	if (ret) {
		dev_warn(dev, "LwVM write fence rejected the header pair (%d), partitions read-only\n",
			 ret);
		return;
	}
	if (!apple_sftl_lwvm_fence_spares(&sftl->fence, sftl->foreign)) {
		dev_warn(dev, "LwVM header gives Linux chunks that iOS owned at boot, partitions read-only until a reboot\n");
		return;
	}
	sftl->fence_open = true;
	if (sftl->fence.writable_count)
		dev_info(dev, "LwVM write fence: %u Linux-owned chunks and the header pages are writable\n",
			 sftl->fence.writable_count);
	else
		dev_info(dev, "LwVM write fence: no contiguous Linux or XBOOTLDR partition, only the header pages are writable\n");
}

/*
 * Whether a write of these pages passes the fence. One header page on its
 * own does, and sets *header; anything else has to lie inside one Linux or
 * XBOOTLDR partition of the header pair as it is on the medium now.
 */
static bool sftl_fence_admits(struct sftl_disk *sftl, u32 first, u32 pages, bool *header)
{
	if (pages == 1 &&
	    (first == sftl->header_page[0] || first == sftl->header_page[1])) {
		*header = true;
		return true;
	}
	if (sftl->fence_stale)
		sftl_build_fence(sftl, disk_to_dev(sftl->disk));
	return sftl->fence_open &&
	       apple_sftl_lwvm_range_writable(&sftl->fence, first, pages);
}

/*
 * Whether a request of the view may change these view pages: every page
 * is stored data of a listed partition, and every run of them that lies
 * back to back on the disk passes the parent's fence on its own. A view
 * never reaches a header page.
 */
static bool sftl_view_admits(struct sftl_disk *sftl, const struct apple_sftl_lwvm_view *view,
			     u32 first, u32 pages)
{
	while (pages) {
		bool header = false;
		u32 disk, n;

		n = apple_sftl_lwvm_view_run(view, first, pages, &disk);
		if (!n)
			return false;
		if (sftl->fenced && (!sftl_fence_admits(sftl, disk, n, &header) || header))
			return false;
		first += n;
		pages -= n;
	}
	return true;
}

/* Preserve untouched sectors at both ends and collect up to lpp 4 KiB
 * pages per physical program. Request segments can split a logical page.
 * With a view, request pages are view pages, each written to the disk
 * page the view maps it to; a program takes only pages that lie back to
 * back on the disk.
 */
static int sftl_write_request(struct sftl_disk *sftl, struct request *request,
			      const struct apple_sftl_lwvm_view *view)
{
	struct req_iterator iterator;
	struct bio_vec bvec;
	u64 position = (u64)blk_rq_pos(request) << SECTOR_SHIFT;
	u64 start = position, end = start + blk_rq_bytes(request);
	u32 cached = U32_MAX, first = 0;
	unsigned int count = 0;
	bool header = false;
	int ret;

	if (view) {
		u64 bytes = blk_rq_bytes(request);
		u32 first_page = position >> 12;

		if (bytes && !sftl_view_admits(sftl, view, first_page,
					       ((position + bytes - 1) >> 12) - first_page + 1))
			return -EROFS;
	} else if (sftl->fenced) {
		u64 bytes = blk_rq_bytes(request);

		if (bytes) {
			u32 start_lba = position >> 12;
			u32 end_lba = (position + bytes - 1) >> 12;

			if (!sftl_fence_admits(sftl, start_lba,
					       end_lba - start_lba + 1, &header))
				return -EROFS;
		}
	}
	if (request->cmd_flags & REQ_PREFLUSH) {
		ret = apple_sftl_flush(sftl->ftl);
		if (ret)
			return ret;
	}
	rq_for_each_segment(bvec, request, iterator) {
		unsigned int done = 0;

		while (done < bvec.bv_len) {
			u32 page = position >> 12, logical = page;
			unsigned int offset = position & (SFTL_LOGICAL_BYTES - 1);
			unsigned int length = min(bvec.bv_len - done,
						  SFTL_LOGICAL_BYTES - offset);
			void *mapped;

			if (page != cached) {
				u64 disk;

				/* Admitted above: every page is stored data. */
				if (view) {
					if (apple_sftl_lwvm_view_map(view, (u64)page << 12,
								     &disk) !=
					    APPLE_SFTL_LWVM_PAGE_DISK)
						return -EROFS;
					logical = disk >> 12;
				}
				if (count == sftl->lpp || (count && logical != first + count)) {
					ret = apple_sftl_write(sftl->ftl, first,
							       sftl->buffer, count);
					if (ret)
						return ret;
					count = 0;
				}
				if (!count)
					first = logical;
				/* Only a page the request covers in part keeps old bytes. */
				if ((u64)page * SFTL_LOGICAL_BYTES < start ||
				    (u64)(page + 1) * SFTL_LOGICAL_BYTES > end) {
					ret = apple_sftl_read(sftl->ftl, logical,
							      sftl->buffer + count * SFTL_LOGICAL_BYTES);
					if (ret)
						return ret;
				}
				count++;
				cached = page;
			}
			mapped = kmap_local_page(bvec.bv_page);
			memcpy(sftl->buffer + (count - 1) * SFTL_LOGICAL_BYTES + offset,
			       mapped + bvec.bv_offset + done, length);
			kunmap_local(mapped);
			done += length;
			position += length;
		}
	}
	if (count && header) {
		/* Whatever the page was, it becomes a header that readers accept. */
		if (!apple_sftl_lwvm_header_sound(sftl->buffer, sftl->media_bytes)) {
			dev_warn_ratelimited(disk_to_dev(sftl->disk),
					     "refused an LwVM header page that is not a sound header of this medium\n");
			return -EINVAL;
		}
		/* From here the fence and the view no longer describe the medium. */
		sftl->fence_stale = true;
		sftl->view_stale = true;
	}
	if (count) {
		ret = apple_sftl_write(sftl->ftl, first, sftl->buffer, count);
		if (ret)
			return ret;
	}
	/* Every completed write is already verified on media. FUA shares that
	 * completion rule and never acknowledges a volatile cached page.
	 */
	return request->cmd_flags & REQ_FUA ? apple_sftl_flush(sftl->ftl) : 0;
}

static int sftl_discard_request(struct sftl_disk *sftl, struct request *request,
				const struct apple_sftl_lwvm_view *view)
{
	const unsigned int sectors_per_page = SFTL_LOGICAL_BYTES >> SECTOR_SHIFT;
	sector_t sector = blk_rq_pos(request), sectors = blk_rq_sectors(request);
	u32 logical_page, pages;
	bool header = false;
	int ret;

	if (!sectors || !IS_ALIGNED(sector | sectors, sectors_per_page))
		return -EINVAL;
	logical_page = sector / sectors_per_page;
	pages = sectors / sectors_per_page;
	/* The complete discard must fit one exact Linux-owned extent, or
	 * through a view, runs that each do. This check precedes flushes,
	 * trims and every other change. A header page is never discarded.
	 */
	if (view ? !sftl_view_admits(sftl, view, logical_page, pages) :
	    sftl->fenced &&
	    (!sftl_fence_admits(sftl, logical_page, pages, &header) || header))
		return -EROFS;
	if (request->cmd_flags & REQ_PREFLUSH) {
		ret = apple_sftl_flush(sftl->ftl);
		if (ret)
			return ret;
	}
	if (!view)
		return apple_sftl_trim(sftl->ftl, logical_page, pages);
	while (pages) {
		u32 disk, n = apple_sftl_lwvm_view_run(view, logical_page, pages, &disk);

		if (!n)
			return -EROFS;
		ret = apple_sftl_trim(sftl->ftl, disk, n);
		if (ret)
			return ret;
		logical_page += n;
		pages -= n;
	}
	return 0;
}

static blk_status_t sftl_queue_rq(struct blk_mq_hw_ctx *hctx,
				  const struct blk_mq_queue_data *data)
{
	struct request *request = data->rq;
	struct sftl_disk *sftl = request->q->queuedata;
	sector_t capacity = get_capacity(sftl->disk);
	unsigned int noio_flags;
	blk_status_t status;
	int ret = 0;

	mutex_lock(&sftl->io_lock);
	/* Map and provider buffers may allocate while the root disk is busy. */
	noio_flags = memalloc_noio_save();
	blk_mq_start_request(request);
	if (sftl->dead) {
		ret = -ENODEV;
	} else if (req_op(request) == REQ_OP_FLUSH) {
		ret = apple_sftl_flush(sftl->ftl);
	} else if (req_op(request) != REQ_OP_READ && req_op(request) != REQ_OP_WRITE &&
		   req_op(request) != REQ_OP_DISCARD) {
		ret = -EOPNOTSUPP;
	} else if (blk_rq_pos(request) > capacity ||
		   blk_rq_sectors(request) > capacity - blk_rq_pos(request)) {
		ret = -EIO;
	} else if (req_op(request) == REQ_OP_WRITE) {
		ret = sftl->writable ? sftl_write_request(sftl, request, NULL) : -EROFS;
	} else if (req_op(request) == REQ_OP_DISCARD) {
		if (!sftl->writable)
			ret = -EROFS;
		else if (!sftl->discard)
			ret = -EOPNOTSUPP;
		else
			ret = sftl_discard_request(sftl, request, NULL);
	} else {
		ret = sftl_read_request(sftl, request, NULL);
	}
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	status = errno_to_blk_status(ret);
	blk_mq_end_request(request, status);
	return BLK_STS_OK;
}

static int sftl_view_load(struct sftl_disk *sftl, struct device *dev,
			  struct apple_sftl_lwvm_view *map);

/*
 * Reads, and on a read-write medium writes, flushes and discards, as the
 * parent takes them. The map is read again first after a header write.
 */
static blk_status_t sftl_view_queue_rq(struct blk_mq_hw_ctx *hctx,
				       const struct blk_mq_queue_data *data)
{
	struct request *request = data->rq;
	struct sftl_view *view = request->q->queuedata;
	struct sftl_disk *sftl = view->parent;
	sector_t capacity = get_capacity(view->disk);
	enum req_op op = req_op(request);
	unsigned int noio_flags;
	int ret = 0;

	if (op != REQ_OP_READ && op != REQ_OP_WRITE && op != REQ_OP_FLUSH &&
	    op != REQ_OP_DISCARD) {
		blk_mq_start_request(request);
		blk_mq_end_request(request, BLK_STS_NOTSUPP);
		return BLK_STS_OK;
	}
	mutex_lock(&sftl->io_lock);
	noio_flags = memalloc_noio_save();
	blk_mq_start_request(request);
	if (sftl->dead)
		ret = -ENODEV;
	else if (sftl->view_stale)
		ret = min(sftl_view_load(sftl, disk_to_dev(view->disk), &view->map), 0);
	if (ret)
		goto done;
	if (op == REQ_OP_FLUSH)
		ret = sftl->writable ? apple_sftl_flush(sftl->ftl) : 0;
	else if (blk_rq_pos(request) > capacity ||
		 blk_rq_sectors(request) > capacity - blk_rq_pos(request))
		ret = -EIO;
	else if (op == REQ_OP_WRITE)
		ret = sftl->writable ? sftl_write_request(sftl, request, &view->map) : -EROFS;
	else if (op == REQ_OP_DISCARD)
		ret = !sftl->writable ? -EROFS : !sftl->discard ? -EOPNOTSUPP :
		      sftl_discard_request(sftl, request, &view->map);
	else
		ret = sftl_read_request(sftl, request, &view->map);
done:
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	blk_mq_end_request(request, errno_to_blk_status(ret));
	return BLK_STS_OK;
}

static const struct blk_mq_ops sftl_mq_ops = {
	.queue_rq = sftl_queue_rq,
};

static const struct blk_mq_ops sftl_view_mq_ops = {
	.queue_rq = sftl_view_queue_rq,
};

static const struct block_device_operations sftl_block_ops = {
	.owner = THIS_MODULE,
};

/*
 * Read the LwVM header (or its copy in the last page of the first chunk if
 * it fails its CRC, as the partition parser does) and build the view of
 * the partitions the parser skips because they are scattered. Called with
 * the I/O lock held. Returns how many the view lists; a medium without a
 * usable header gets an empty view, and only a failed read keeps the map
 * as it was (and stale) and returns the error.
 */
static int sftl_view_load(struct sftl_disk *sftl, struct device *dev,
			  struct apple_sftl_lwvm_view *map)
{
	u64 media = map->media_bytes;
	struct apple_sftl_lwvm *lwvm;
	unsigned int i;
	u8 *header;
	int ret = -ENOMEM;

	lwvm = kzalloc(sizeof(*lwvm), GFP_KERNEL);
	header = kmalloc(SFTL_LOGICAL_BYTES, GFP_KERNEL);
	if (!lwvm || !header)
		goto out;
	ret = apple_sftl_read(sftl->ftl, 0, header);
	if (ret)
		goto out;
	ret = apple_sftl_lwvm_decode(header, media, lwvm);
	if (ret == -EBADMSG) {
		u32 copy = (1U << (apple_sftl_lwvm_chunk_shift(media) - 12)) - 1;

		ret = apple_sftl_read(sftl->ftl, copy, header);
		if (ret)
			goto out;
		ret = apple_sftl_lwvm_decode(header, media, lwvm);
	}
	sftl->view_stale = false;
	if (ret) {
		/* Nothing to list: no partition, no stored page. */
		memset(map->header, 0, sizeof(map->header));
		memset(map->chunk, 0xff, sizeof(map->chunk));
		map->nr_parts = 0;
		ret = 0;
		goto out;
	}
	/* Empty or oversized entries are skipped silently, as by the parser. */
	for (i = 0; i < lwvm->nr_parts; i++)
		if (lwvm->parts[i].error && lwvm->parts[i].error != -EINVAL &&
		    lwvm->parts[i].error != -EFBIG)
			dev_warn(dev, "LwVM partition %u \"%s\" has a broken chunk map (%d), not added\n",
				 i + 1, lwvm->parts[i].name, lwvm->parts[i].error);
	ret = apple_sftl_lwvm_view(header, lwvm, map);
out:
	if (ret < 0)
		dev_warn(dev, "LwVM header not read (%d), no scattered partitions\n", ret);
	kfree(header);
	kfree(lwvm);
	return ret;
}

static struct sftl_view *sftl_view_alloc(struct platform_device *pdev,
					 struct sftl_disk *sftl, u64 media)
{
	struct sftl_view *view;
	unsigned int noio_flags;
	int ret;

	view = kzalloc(sizeof(*view), GFP_KERNEL);
	if (!view)
		return NULL;
	view->map.media_bytes = media;
	view->map.chunk_shift = apple_sftl_lwvm_chunk_shift(media);
	if (!view->map.chunk_shift) {
		kfree(view);
		return NULL;
	}
	mutex_lock(&sftl->io_lock);
	noio_flags = memalloc_noio_save();
	ret = sftl_view_load(sftl, &pdev->dev, &view->map);
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	if (ret <= 0) {
		kfree(view);
		return NULL;
	}
	return view;
}

/*
 * Give the scattered LwVM partitions a disk of their own, applesftlNlwvm,
 * whose partitions keep their LwVM number, PARTUUID and name. It is
 * writable where the main disk is, through the same fence. A write through
 * the main disk into one of its chunks leaves its page cache stale, as a
 * write to a whole disk does for a partition, and the other way round.
 * Every failure here leaves the main disk as it is.
 */
static void sftl_add_view(struct platform_device *pdev, struct sftl_disk *sftl,
			  const struct apple_sftl_info *info)
{
	struct queue_limits limits = {
		.logical_block_size = SECTOR_SIZE,
		.physical_block_size = SFTL_LOGICAL_BYTES,
		.max_hw_sectors = SFTL_PREFETCH_PAGES * (SFTL_LOGICAL_BYTES >> SECTOR_SHIFT),
	};
	u64 media = (u64)info->disk_pages * SFTL_LOGICAL_BYTES;
	struct sftl_view *view;
	struct gendisk *disk;
	int ret;

	view = sftl_view_alloc(pdev, sftl, media);
	if (!view)
		return;
	view->parent = sftl;
	if (sftl->writable)
		limits.features |= BLK_FEAT_FUA;
	if (sftl->discard) {
		limits.max_hw_discard_sectors =
			round_down(UINT_MAX >> SECTOR_SHIFT,
				   SFTL_LOGICAL_BYTES >> SECTOR_SHIFT);
		limits.discard_granularity = SFTL_LOGICAL_BYTES;
	}
	ret = blk_mq_alloc_sq_tag_set(&view->tags, &sftl_view_mq_ops, 8,
				      BLK_MQ_F_SHOULD_MERGE | BLK_MQ_F_BLOCKING);
	if (ret)
		goto free_view;
	/* Its reads can wait behind a write of the main disk. */
	view->tags.timeout = sftl->tags.timeout;
	disk = blk_mq_alloc_disk(&view->tags, &limits, view);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto free_tags;
	}
	view->disk = disk;
	/* No major and no minors: dynamic device numbers for it and its partitions. */
	disk->fops = &sftl_block_ops;
	disk->private_data = view;
	snprintf(disk->disk_name, DISK_NAME_LEN, "applesftl%ulwvm", sftl->id);
	set_capacity(disk, media >> SECTOR_SHIFT);
	set_disk_ro(disk, !sftl->writable);
	ret = device_add_disk(&pdev->dev, disk, NULL);
	if (ret)
		goto put_disk;
	sftl->view = view;
	dev_info(&pdev->dev, "%s: %u scattered LwVM partitions, %s\n",
		 disk->disk_name, view->map.nr_parts,
		 sftl->writable ? "read-write through the write fence" : "read-only");
	return;

put_disk:
	put_disk(disk);
free_tags:
	blk_mq_free_tag_set(&view->tags);
free_view:
	kfree(view);
	dev_warn(&pdev->dev, "scattered LwVM partitions not added: %d\n", ret);
}

/* Before the parent: its reads take the parent's lock, buffer and FTL. */
static void sftl_remove_view(struct sftl_disk *sftl)
{
	struct sftl_view *view = sftl->view;

	if (!view)
		return;
	del_gendisk(view->disk);
	put_disk(view->disk);
	blk_mq_free_tag_set(&view->tags);
	kfree(view);
	sftl->view = NULL;
}

/*
 * A fenced layout is writable only where its LwVM headers say Linux is, and
 * in the two header pages. Without one sound header there is no table to
 * add to, and nothing is writable.
 */
static int sftl_init_fence(struct platform_device *pdev, struct sftl_disk *sftl, u64 media)
{
	unsigned int shift = apple_sftl_lwvm_chunk_shift(media);
	unsigned int noio_flags;
	bool sound;

	if (!shift || shift <= 12)
		return -EINVAL;
	sftl->headers = kmalloc(2 * SFTL_LOGICAL_BYTES, GFP_KERNEL);
	if (!sftl->headers)
		return -ENOMEM;
	sftl->media_bytes = media;
	sftl->header_page[0] = 0;
	sftl->header_page[1] = (1U << (shift - 12)) - 1;
	sftl->fenced = true;
	mutex_lock(&sftl->io_lock);
	noio_flags = memalloc_noio_save();
	sftl_build_fence(sftl, &pdev->dev);
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	sound = !sftl->fence_stale &&
		(apple_sftl_lwvm_header_sound(sftl->headers, media) ||
		 apple_sftl_lwvm_header_sound(sftl->headers + SFTL_LOGICAL_BYTES, media));
	if (!sound) {
		dev_warn(&pdev->dev, "no sound LwVM header, read-only\n");
		return -EROFS;
	}
	return 0;
}

static int sftl_disk_probe(struct platform_device *pdev)
{
	struct queue_limits limits = {
		.logical_block_size = SECTOR_SIZE,
		.physical_block_size = SFTL_LOGICAL_BYTES,
		.max_hw_sectors = SFTL_PREFETCH_PAGES * (SFTL_LOGICAL_BYTES >> SECTOR_SHIFT),
	};
	struct apple_ppn *provider = dev_get_platdata(&pdev->dev);
	struct apple_sftl_info info;
	struct sftl_disk *sftl;
	struct gendisk *disk;
	bool journal_current;
	int ret, id;

	if (!provider || !provider->ops || !provider->ops->read_page)
		return -EINVAL;
	/* A read-only disk also needs its recovered map to stay current. */
	if (provider->access) {
		ret = apple_ppn_claim_sftl(provider->access);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(&pdev->dev, apple_ppn_release_sftl,
					       provider->access);
		if (ret)
			return ret;
	}
	sftl = kzalloc(sizeof(*sftl), GFP_KERNEL);
	if (!sftl)
		return -ENOMEM;
	mutex_init(&sftl->io_lock);
	sftl->buffer = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!sftl->buffer) {
		ret = -ENOMEM;
		goto free_state;
	}
	ret = apple_sftl_load(provider, &sftl->ftl);
	if (ret)
		goto free_buffer;
	apple_sftl_get_info(sftl->ftl, &info);
	if (!info.disk_pages || info.disk_pages > info.logical_pages) {
		ret = -EINVAL;
		goto free_ftl;
	}
	sftl->lpp = info.lpp ? info.lpp : 4;
	/* Appending continues the journal; it must end where the map does. */
	journal_current = info.sequence == info.journal_sequence;
	sftl->writable = provider->ops->program_page && !info.read_only &&
			 journal_current;
	if (sftl->writable && info.fenced_write) {
		u64 media = (u64)info.disk_pages * SFTL_LOGICAL_BYTES;

		if (sftl_init_fence(pdev, sftl, media))
			sftl->writable = false;
	}
	if (sftl->writable && provider->ops->erase_block && provider->checkpoint_ops)
		apple_sftl_set_checkpoint_ops(sftl->ftl, provider->checkpoint_ops,
					      provider->priv);
	else if (sftl->writable && provider->ops->erase_block &&
		 apple_sftl_layout_checkpoint_ops(sftl->ftl)) {
		apple_sftl_set_checkpoint_ops(sftl->ftl,
					      apple_sftl_layout_checkpoint_ops(sftl->ftl), NULL);
		dev_info(&pdev->dev, "checkpoints and reclaim by the layout's own FTL policy\n");
	}
	if (info.read_only)
		dev_warn(&pdev->dev, "incomplete metadata publication, read-only\n");
	else if (provider->ops->program_page && !journal_current)
		dev_warn(&pdev->dev, "journal ends before the allocation floor, read-only\n");
	if (sftl->writable)
		limits.features |= BLK_FEAT_FUA;
	sftl->discard = sftl->writable && (sftl_offer_discard || info.native_trim);
	if (sftl->discard) {
		limits.max_hw_discard_sectors =
			round_down(UINT_MAX >> SECTOR_SHIFT,
				   SFTL_LOGICAL_BYTES >> SECTOR_SHIFT);
		limits.discard_granularity = SFTL_LOGICAL_BYTES;
	}
	id = ida_alloc_range(&sftl_disk_ids, 0, MINORMASK / SFTL_DISK_MINORS,
			     GFP_KERNEL);
	if (id < 0) {
		ret = id;
		goto free_ftl;
	}
	sftl->id = id;
	ret = blk_mq_alloc_sq_tag_set(&sftl->tags, &sftl_mq_ops, 8,
				      BLK_MQ_F_SHOULD_MERGE | BLK_MQ_F_BLOCKING);
	if (ret)
		goto free_id;
	/* First use verifies every page in a candidate block. Leave time for
	 * the bounded 500-second scan and synchronous data/footer programs.
	 */
	if (sftl->writable)
		sftl->tags.timeout = 600U * HZ;
	disk = blk_mq_alloc_disk(&sftl->tags, &limits, sftl);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto free_tags;
	}
	sftl->disk = disk;
	disk->major = sftl_major;
	disk->first_minor = id * SFTL_DISK_MINORS;
	disk->minors = SFTL_DISK_MINORS;
	disk->fops = &sftl_block_ops;
	disk->private_data = sftl;
	snprintf(disk->disk_name, DISK_NAME_LEN, "applesftl%d", id);
	set_capacity(disk, (sector_t)info.disk_pages * (SFTL_LOGICAL_BYTES / SECTOR_SIZE));
	set_disk_ro(disk, !sftl->writable);
	platform_set_drvdata(pdev, sftl);
	ret = device_add_disk(&pdev->dev, disk, NULL);
	if (ret)
		goto put_disk;
	dev_info(&pdev->dev, "%s: %s, %u logical pages, sequence %llu (checkpoint %llu)\n",
		 disk->disk_name, sftl->writable ? "read-write" : "read-only",
		 info.disk_pages, info.sequence, info.checkpoint_sequence);
	/* Again, now that the disk has its checkpoint policy. */
	apple_sftl_get_info(sftl->ftl, &info);
	if (!info.read_only)
		dev_info(&pdev->dev, "%s: free blocks: %u clean, %u dirty-free (%u with a blank head, blank reuse %s), %u dirty without a summary; reclaim %s, checkpoints %s, discard %s\n",
			 disk->disk_name, info.free_clean, info.free_retired, info.free_dirty,
			 info.blank_reuse ? "on" : "off", info.free_unsummarized,
			 info.reclaim ? "on" : "off", info.can_save ? "on" : "off",
			 sftl->discard ? "on" : "off");
	/* Without either, the clean blocks are all this boot can write. */
	if (sftl->writable && !info.reclaim && !info.can_save && !info.blank_reuse)
		dev_warn(&pdev->dev, "%s: no reclaim or checkpoint on this disk: writes stop after the %u clean blocks (%llu MiB)\n",
			 disk->disk_name, info.free_clean, info.free_clean_bytes >> 20);
	/* A one-site layout builds its next save once, reading only, so a
	 * save its policy would refuse shows here and not when space runs out.
	 */
	if (sftl->writable)
		apple_sftl_check_save(sftl->ftl);
	sftl_add_view(pdev, sftl, &info);
	return 0;

put_disk:
	platform_set_drvdata(pdev, NULL);
	put_disk(disk);
free_tags:
	blk_mq_free_tag_set(&sftl->tags);
free_id:
	ida_free(&sftl_disk_ids, sftl->id);
free_ftl:
	apple_sftl_free(sftl->ftl);
free_buffer:
	kfree(sftl->headers);
	kfree(sftl->buffer);
free_state:
	kfree(sftl);
	return ret;
}

/*
 * The end of a session: close the block Linux was appending to, so that
 * what it wrote lies in blocks with a published summary (BTOC), as iOS
 * leaves its own, and the next mount of either system has no open Linux
 * block to replay. The rest of the block is padded for that, which costs
 * up to one block of programs and one blank block, so it is done once
 * here and not at every flush: without a provider that reclaims, a block
 * per flush would use up the blank blocks within one install. A flush
 * stays what it was. Every program is complete and read back before its
 * write returns, and after a power cut both systems replay the open block
 * page by page.
 *
 * No write is taken afterwards: it would open the next block.
 */
static void sftl_end_session(struct sftl_disk *sftl, struct device *dev)
{
	unsigned int noio_flags;
	int ret;

	mutex_lock(&sftl->io_lock);
	if (sftl->writable && !sftl->dead) {
		noio_flags = memalloc_noio_save();
		ret = apple_sftl_seal(sftl->ftl);
		memalloc_noio_restore(noio_flags);
		if (ret)
			dev_err(dev, "the open block was not closed (%d); it is replayed at the next mount\n",
				ret);
		sftl->writable = false;
	}
	mutex_unlock(&sftl->io_lock);
}

/* Reboot, power-off, halt and kexec, after the filesystems are synced. */
static void sftl_disk_shutdown(struct platform_device *pdev)
{
	struct sftl_disk *sftl = platform_get_drvdata(pdev);

	if (sftl)
		sftl_end_session(sftl, &pdev->dev);
}

static void sftl_disk_remove(struct platform_device *pdev)
{
	struct sftl_disk *sftl = platform_get_drvdata(pdev);

	sftl_end_session(sftl, &pdev->dev);
	mutex_lock(&sftl->io_lock);
	sftl->dead = true;
	mutex_unlock(&sftl->io_lock);
	sftl_remove_view(sftl);
	/* del_gendisk freezes and drains the queue before the provider is freed. */
	del_gendisk(sftl->disk);
	put_disk(sftl->disk);
	blk_mq_free_tag_set(&sftl->tags);
	ida_free(&sftl_disk_ids, sftl->id);
	apple_sftl_free(sftl->ftl);
	kfree(sftl->headers);
	kfree(sftl->buffer);
	kfree(sftl);
}

static struct platform_driver sftl_driver = {
	.probe = sftl_disk_probe,
	.remove = sftl_disk_remove,
	.shutdown = sftl_disk_shutdown,
	.driver = {
		.name = SFTL_BLOCK_NAME,
	},
};

static int __init sftl_init(void)
{
	int ret;

	sftl_major = register_blkdev(0, SFTL_BLOCK_NAME);
	if (sftl_major < 0)
		return sftl_major;
	ret = platform_driver_register(&sftl_driver);
	if (ret)
		unregister_blkdev(sftl_major, SFTL_BLOCK_NAME);
	return ret;
}
module_init(sftl_init);

static void __exit sftl_exit(void)
{
	platform_driver_unregister(&sftl_driver);
	unregister_blkdev(sftl_major, SFTL_BLOCK_NAME);
	ida_destroy(&sftl_disk_ids);
}
module_exit(sftl_exit);

MODULE_DESCRIPTION("Apple VFL/SwissPPNFTL block driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" SFTL_BLOCK_NAME);
