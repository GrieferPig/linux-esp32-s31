/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note OR MIT */
/* Copyright 2026 Dj */
/*
 * Userspace interface for the SEP biometric device.
 *
 * The enclave does the matching. Nothing biometric crosses this interface: only
 * an operation, a stage, a status, an opaque identity UUID, and an opaque host
 * label userspace chooses.
 */

#ifndef _UAPI_LINUX_APPLE_SEP_H
#define _UAPI_LINUX_APPLE_SEP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define SEP_BIO_IFACE_VERSION  4

#define SEP_BIO_UUID_LEN       16
#define SEP_BIO_LABEL_LEN      128
#define SEP_BIO_NONCE_LEN      32
#define SEP_BIO_TOKEN_LEN      32
#define SEP_BIO_MAX_IDENTITIES 32
#define SEP_BIO_CHALLENGE_LEN  32
#define SEP_BIO_ATTEST_PUB_LEN 65
#define SEP_BIO_ATTEST_SIG_MAX 72

enum {
	SEP_BIO_STATE_IDLE     = 0,
	SEP_BIO_STATE_PENDING  = 1,
	SEP_BIO_STATE_PROGRESS = 2,
	SEP_BIO_STATE_DONE     = 3,
	SEP_BIO_STATE_FAILED   = 4,
};

enum {
	SEP_BIO_NO_MATCH = 0,
	SEP_BIO_MATCH    = 1,
	SEP_BIO_NOT_COMPARED = 2,
};

struct sep_bio_identity {
	__u8 uuid[SEP_BIO_UUID_LEN];
	__u8 label[SEP_BIO_LABEL_LEN];
};

struct sep_bio_info {
	__u32 version;
	__u32 sensor_present;
	__u32 enrolled;
	__u32 capacity; /* usable slots in this SEP user context, not ABI list size */
	__u32 enroll_stages;
	__u32 reserved[3];
};

/* reserved[0] flags; reserved[1] is a live SEP identity count only when valid. */
#define SEP_BIO_INFO_LIVE_COUNT_VALID 1u

struct sep_bio_list {
	__u32 count;
	__u32 reserved;
	struct sep_bio_identity id[SEP_BIO_MAX_IDENTITIES];
};

struct sep_bio_enrol_start {
	__u32 flags;
	__u32 reserved;
	__u8  label[SEP_BIO_LABEL_LEN];
};

#define SEP_BIO_GUIDANCE_NONE          0
#define SEP_BIO_GUIDANCE_PLACE         1
#define SEP_BIO_GUIDANCE_LIFT_AND_MOVE 2
#define SEP_BIO_GUIDANCE_HOLD_STILL    3

struct sep_bio_enrol_poll {
	__u32 state;
	__u32 stage;
	__u32 stages_total;
	__u32 status;
	__u8  uuid[SEP_BIO_UUID_LEN];
	__u32 guidance;
	__u32 progress_percent;
};

struct sep_bio_verify_start {
	__u32 flags;
	__u32 reserved;
	__u8  nonce[SEP_BIO_NONCE_LEN];
};

struct sep_bio_verify_poll {
	__u32 state;
	__u32 result;
	__u32 status;
	__u32 guidance; /* SEP_BIO_GUIDANCE_*; status only, no capture side effect */
	__u8  uuid[SEP_BIO_UUID_LEN];
	__u8  token[SEP_BIO_TOKEN_LEN];  /* single use, bound to the nonce */
	__u64 deadline_ns;      /* CLOCK_MONOTONIC; past this the token is void */
};

struct sep_bio_delete {
	__u8 uuid[SEP_BIO_UUID_LEN];
};

/*
 * Device attestation of key possession: the enclave signs 'challenge' with the
 * machine ref-key (ECDSA-P256 over the challenge as the pre-computed digest) and
 * returns the DER signature and public point. The private key never leaves the
 * enclave.
 */
struct sep_bio_attest {
	__u32 sig_len;                              /* out: DER signature length */
	__u8  challenge[SEP_BIO_CHALLENGE_LEN];  /* in */
	__u8  public_key[SEP_BIO_ATTEST_PUB_LEN]; /* out: P-256 point, 04||X||Y */
	__u8  signature[SEP_BIO_ATTEST_SIG_MAX]; /* out: DER SEQUENCE{r,s} */
	__u8  reserved[3];
};

#define SEP_BIO_IOC_MAGIC 0xB1

#define SEP_BIO_GET_INFO     _IOR(SEP_BIO_IOC_MAGIC, 0x01, struct sep_bio_info)
#define SEP_BIO_LIST         _IOR(SEP_BIO_IOC_MAGIC, 0x02, struct sep_bio_list)
#define SEP_BIO_ENROL_START  _IOW(SEP_BIO_IOC_MAGIC, 0x03, struct sep_bio_enrol_start)
#define SEP_BIO_ENROL_POLL   _IOR(SEP_BIO_IOC_MAGIC, 0x04, struct sep_bio_enrol_poll)
#define SEP_BIO_VERIFY_START _IOW(SEP_BIO_IOC_MAGIC, 0x05, struct sep_bio_verify_start)
#define SEP_BIO_VERIFY_POLL  _IOR(SEP_BIO_IOC_MAGIC, 0x06, struct sep_bio_verify_poll)
#define SEP_BIO_CANCEL       _IO(SEP_BIO_IOC_MAGIC, 0x07)
#define SEP_BIO_DELETE       _IOW(SEP_BIO_IOC_MAGIC, 0x08, struct sep_bio_delete)
#define SEP_BIO_DELETE_ALL   _IO(SEP_BIO_IOC_MAGIC, 0x09)
#define SEP_BIO_ATTEST       _IOWR(SEP_BIO_IOC_MAGIC, 0x0a, struct sep_bio_attest)

/* A9 extension. The fixed-width pointer keeps a 64 KiB blob out of _IOC_SIZE. */
#define SEP_BIO_A9_BLOB_MAX    65536U
#define SEP_BIO_A9_USER        0U
#define SEP_BIO_A9_GLOBAL      1U
#define SEP_BIO_A9_CAPACITY    3U

struct sep_bio_a9_blob {
	__u32 kind;		/* PREPARE selector, zero for LOAD */
	__u32 length;		/* output on PREPARE, input on LOAD */
	__aligned_u64 data;	/* userspace buffer, BLOB_MAX bytes for PREPARE */
};

struct sep_bio_a9_identities {
	__u32 count;
	__u32 reserved;
	struct sep_bio_identity id[SEP_BIO_A9_CAPACITY];
};

struct sep_bio_a9_live_entry {
	__u32 user;
	__u8  uuid[SEP_BIO_UUID_LEN];
};

struct sep_bio_a9_live_identities {
	__u32 count;
	__u32 sep_status;
	struct sep_bio_a9_live_entry id[SEP_BIO_MAX_IDENTITIES];
};

#define SEP_BIO_A9_CATACOMB_PREPARE _IOWR(SEP_BIO_IOC_MAGIC, 0x40, struct sep_bio_a9_blob)
#define SEP_BIO_A9_CATACOMB_CONFIRM _IOW(SEP_BIO_IOC_MAGIC, 0x41, __u32)
#define SEP_BIO_A9_CATACOMB_LOAD    _IOW(SEP_BIO_IOC_MAGIC, 0x42, struct sep_bio_a9_blob)
#define SEP_BIO_A9_IDENTITIES_GET   _IOR(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities)
#define SEP_BIO_A9_IDENTITIES_SET   _IOW(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities)
#define SEP_BIO_A9_IDENTITIES_LIVE  _IOR(SEP_BIO_IOC_MAGIC, 0x44, struct sep_bio_a9_live_identities)

/*
 * Userspace control interface for the Apple A8/A9/A10 Secure Enclave
 * (/dev/sep-a9). All operations require CAP_SYS_RAWIO.
 *
 * The sepOS image is loaded by the kernel via the standard firmware loader
 * ("apple/sep/sepos.img4") during SEP_A9_BOOT.
 */

#define SEP_A9_IFACE_VERSION   1U
#define SEP_A9_IOC_MAGIC       0xB2

#define SEP_A9_MAX_ENDPOINTS   32U
#define SEP_A9_ART_MAX         4096U
#define SEP_A9_IM4M_MAX        16384U
#define SEP_A9_SKS_MAX         65536U
#define SEP_A9_XART_STORE_MAX  (1024U * 1024U)
#define SEP_A9_NO_IOS_CONFIRM        "this-device-has-no-ios"
#define SEP_A9_NO_IOS_LEN            22U
#define SEP_A9_SHARED_NVRAM_CONFIRM  "this-device-shares-ios-nvram"
#define SEP_A9_SHARED_NVRAM_LEN      28U

/* struct sep_a9_boot.flags */
#define SEP_A9_BOOT_USE_NVRAM_ART    (1U << 0)

/* struct sep_a9_status.flags */
#define SEP_A9_ST_RUNNING            (1U << 0)
#define SEP_A9_ST_BOOT_ATTEMPTED     (1U << 1)
#define SEP_A9_ST_BOOT_OK            (1U << 2)
#define SEP_A9_ST_SBIO_READY         (1U << 3)
#define SEP_A9_ST_XART_NO_IOS        (1U << 4)
#define SEP_A9_ST_ARTS_MANIFEST_OK   (1U << 5)
#define SEP_A9_ST_ARTS_LOADED        (1U << 6)
#define SEP_A9_ST_SAVE_PENDING       (1U << 7)
#define SEP_A9_ST_SAVE_ABORTED       (1U << 8)
#define SEP_A9_ST_SAVE_OVERFLOW      (1U << 9)
#define SEP_A9_ST_SAVE_VALID         (1U << 10)
#define SEP_A9_ST_SAVE_EXPORTED      (1U << 11)
#define SEP_A9_ST_SAVE_REPLY_SENT    (1U << 12)
#define SEP_A9_ST_SAVE_REPLY_TRIED   (1U << 13)
#define SEP_A9_ST_SHARED_NVRAM       (1U << 14)
#define SEP_A9_ST_NVRAM_FAULTED      (1U << 15)
#define SEP_A9_ST_NVRAM_OPT_IN       (1U << 16)
#define SEP_A9_ST_NVRAM_BRIDGE_READY (1U << 17)

struct sep_a9_status {
	__u32 version;
	__u32 flags;
	__s32 boot_result;
	__u32 endpoint_count;
	__u32 save_count;
	__u32 save_stored;
	__u32 save_faults;
	__u32 save_der_len;
	__u32 save_raw_len;
	__s32 save_reply_ret;
	__u32 nvram_commits;
	__s32 nvram_last_err;
	__u32 nvram_moved_mask;
	__u32 nvram_last_stage;
	__u32 reserved[2];
};

struct sep_a9_endpoint_info {
	__u32 ep;
	__u8  name[4];
	__u32 published;
	__u32 reserved;
};

struct sep_a9_endpoints {
	__u32 count;
	__u32 reserved;
	struct sep_a9_endpoint_info ep[SEP_A9_MAX_ENDPOINTS];
};

struct sep_a9_boot {
	__u32 art_len;
	__u32 flags;
	__aligned_u64 art_data;
};

struct sep_a9_blob {
	__u32 length;
	__u32 flags;
	__aligned_u64 data;
};

struct sep_a9_no_ios {
	__u8 confirm[SEP_A9_NO_IOS_LEN];
	__u8 reserved[2];
};

struct sep_a9_shared_nvram {
	__u8 confirm[SEP_A9_SHARED_NVRAM_LEN];
	__u8 reserved[4];
};

struct sep_a9_sks_xfer {
	__u32 tag;
	__u32 in_len;
	__u32 out_len;		/* in: out_data capacity; out: actual reply len */
	__s32 result;		/* out: 0 on success (errors returned via errno) */
	__u64 reply_msg;	/* out: 64-bit SEP mailbox reply word */
	__aligned_u64 in_data;
	__aligned_u64 out_data;
};

struct sep_a9_art_save {
	__u32 generation;	/* out: SAVE request counter */
	__u32 stored;		/* out: number of 16384-byte SAVE slots */
	__u32 der_len;		/* out: validated DER length of newest slot */
	__u32 raw_len;		/* out: raw length of newest slot */
	__u32 valid;		/* out: 1 if newest slot has valid DER */
	__u32 data_len;		/* in: buffer capacity; out: bytes written */
	__aligned_u64 data;
};

enum {
	SEP_A9_ART_REPLY_SAVED  = 1,
	SEP_A9_ART_REPLY_REJECT = 2,
	SEP_A9_ART_REPLY_ABORT  = 3,
};

struct sep_a9_art_reply {
	__u32 action;
	__u32 generation;	/* > 0 for SAVED; optional expected gen for ABORT */
};

/*
 * The tag belongs to sepOS's capability query and carries nothing a caller
 * could know beforehand: SEP_A9_XART_ANY_TAG answers whichever query the
 * kernel captured.
 */
#define SEP_A9_XART_ANY_TAG	(1U << 0)

struct sep_a9_xart_start {
	__u32 tag;
	__u32 flags;		/* SEP_A9_XART_ANY_TAG or 0 */
	__u64 cap_query;	/* optional pre-captured capability query (0 = kernel-captured) */
};

#define SEP_A9_GET_STATUS       _IOR(SEP_A9_IOC_MAGIC, 0x01, struct sep_a9_status)
#define SEP_A9_GET_ENDPOINTS    _IOR(SEP_A9_IOC_MAGIC, 0x02, struct sep_a9_endpoints)
#define SEP_A9_BOOT             _IOW(SEP_A9_IOC_MAGIC, 0x03, struct sep_a9_boot)
#define SEP_A9_START            _IO(SEP_A9_IOC_MAGIC,  0x04)
#define SEP_A9_ARTS_INIT        _IOW(SEP_A9_IOC_MAGIC, 0x05, struct sep_a9_blob)
#define SEP_A9_SBIO_INIT        _IO(SEP_A9_IOC_MAGIC,  0x06)
#define SEP_A9_SET_NO_IOS       _IOW(SEP_A9_IOC_MAGIC, 0x07, struct sep_a9_no_ios)
#define SEP_A9_SKS_XFER         _IOWR(SEP_A9_IOC_MAGIC, 0x08, struct sep_a9_sks_xfer)
#define SEP_A9_ART_SAVE_READ    _IOWR(SEP_A9_IOC_MAGIC, 0x09, struct sep_a9_art_save)
#define SEP_A9_ART_SAVE_REPLY   _IOW(SEP_A9_IOC_MAGIC, 0x0a, struct sep_a9_art_reply)
#define SEP_A9_XART_START       _IOW(SEP_A9_IOC_MAGIC, 0x0b, struct sep_a9_xart_start)
#define SEP_A9_XART_STORE_LOAD  _IOW(SEP_A9_IOC_MAGIC, 0x0c, struct sep_a9_blob)
#define SEP_A9_XART_STORE_SAVE  _IOWR(SEP_A9_IOC_MAGIC, 0x0d, struct sep_a9_blob)
#define SEP_A9_SET_SHARED_NVRAM _IOW(SEP_A9_IOC_MAGIC, 0x0e, struct sep_a9_shared_nvram)

#endif /* _UAPI_LINUX_APPLE_SEP_H */
