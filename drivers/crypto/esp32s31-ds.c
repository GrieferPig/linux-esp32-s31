// SPDX-License-Identifier: GPL-2.0-only

#include <crypto/akcipher.h>
#include <crypto/internal/akcipher.h>
#include <linux/esp32s31-radio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>

#define S31_DS_KEY_BYTES	1604U

/*
 * Private key blob passed to crypto_akcipher_set_priv_key():
 * little-endian eFuse slot (0..S31_RADIO_DS_SLOTS-1) followed by the
 * ESP-IDF esp_ds_encrypt_params() key blob (rsa_length, iv[16], ciphertext[1584]).
 */
struct s31_ds_priv_key {
	__le32 slot;
	__le32 rsa_length;
	u8 iv[16];
	u8 ciphertext[1584];
} __packed;

struct s31_ds_ctx {
	u32 slot;
	unsigned int key_bytes;
	u8 key[S31_DS_KEY_BYTES];
};

static int s31_ds_set_priv_key(struct crypto_akcipher *tfm, const void *key,
			       unsigned int keylen)
{
	struct s31_ds_ctx *ctx = akcipher_tfm_ctx(tfm);
	const struct s31_ds_priv_key *priv = key;
	u32 slot, words;

	if (!key || keylen != sizeof(*priv))
		return -EINVAL;

	slot = le32_to_cpu(priv->slot);
	words = le32_to_cpu(priv->rsa_length);
	if (slot >= S31_RADIO_DS_SLOTS)
		return -EINVAL;
	if (words != 31 && words != 63 && words != 95 && words != 127)
		return -EINVAL;

	static_assert(sizeof(ctx->key) == sizeof(*priv) - sizeof(priv->slot));
	ctx->slot = slot;
	ctx->key_bytes = (words + 1) * 4;
	memcpy(ctx->key, &priv->rsa_length, sizeof(ctx->key));
	return 0;
}

static int s31_ds_set_pub_key(struct crypto_akcipher *tfm, const void *key,
			      unsigned int keylen)
{
	return -EOPNOTSUPP;
}

static int s31_ds_encrypt(struct akcipher_request *req)
{
	return -EOPNOTSUPP;
}

static int s31_ds_decrypt(struct akcipher_request *req)
{
	struct crypto_akcipher *tfm = crypto_akcipher_reqtfm(req);
	struct s31_ds_ctx *ctx = akcipher_tfm_ctx(tfm);
	struct s31_radio_ds_payload *payload;
	int ret;

	if (!ctx->key_bytes)
		return -EINVAL;
	if (req->src_len != ctx->key_bytes)
		return -EINVAL;
	if (req->dst_len < ctx->key_bytes) {
		req->dst_len = ctx->key_bytes;
		return -EOVERFLOW;
	}

	payload = kzalloc(sizeof(*payload), GFP_KERNEL);
	if (!payload)
		return -ENOMEM;

	static_assert(sizeof(payload->key) == sizeof(ctx->key));
	memcpy(payload->key, ctx->key, sizeof(payload->key));
	if (sg_pcopy_to_buffer(req->src, sg_nents(req->src),
			       payload->message, ctx->key_bytes, 0) != ctx->key_bytes) {
		ret = -EINVAL;
		goto out;
	}

	/* The IDF owner coordinates HMAC, RSA, SHA and AES for DS. */
	ret = esp32s31_radio_ds_sign(payload, ctx->slot, ctx->key_bytes);
	if (!ret) {
		if (sg_pcopy_from_buffer(req->dst, sg_nents(req->dst),
					 payload->signature, ctx->key_bytes, 0) !=
		    ctx->key_bytes)
			ret = -EINVAL;
		else
			req->dst_len = ctx->key_bytes;
	}
out:
	kfree_sensitive(payload);
	return ret;
}

static unsigned int s31_ds_max_size(struct crypto_akcipher *tfm)
{
	struct s31_ds_ctx *ctx = akcipher_tfm_ctx(tfm);

	return ctx->key_bytes;
}

static void s31_ds_exit(struct crypto_akcipher *tfm)
{
	struct s31_ds_ctx *ctx = akcipher_tfm_ctx(tfm);

	memzero_explicit(ctx, sizeof(*ctx));
}

static struct akcipher_alg s31_ds_alg = {
	.encrypt = s31_ds_encrypt,
	.decrypt = s31_ds_decrypt,
	.set_priv_key = s31_ds_set_priv_key,
	.set_pub_key = s31_ds_set_pub_key,
	.max_size = s31_ds_max_size,
	.exit = s31_ds_exit,
	.base = {
		.cra_name = "rsa-esp32s31-ds",
		.cra_driver_name = "rsa-esp32s31-ds",
		.cra_priority = 300,
		.cra_module = THIS_MODULE,
		.cra_ctxsize = sizeof(struct s31_ds_ctx),
	},
};

static int s31_ds_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s31_wifi_control cap = { .operation = S31_RADIO_DS_CAP };
	int ret;

	ret = esp32s31_radio_link_consumer(dev);
	if (ret)
		return ret;

	ret = esp32s31_radio_security_control(&cap);
	if (ret)
		return dev_err_probe(dev, ret == -ENODEV ? -EPROBE_DEFER : ret,
				     "S31 DS service unavailable\n");
	if (cap.field != S31_RADIO_DS_ABI)
		return -EPROTONOSUPPORT;

	return crypto_register_akcipher(&s31_ds_alg);
}

static void s31_ds_remove(struct platform_device *pdev)
{
	crypto_unregister_akcipher(&s31_ds_alg);
}

static const struct of_device_id s31_ds_of_match[] = {
	{ .compatible = "espressif,esp32s31-ds" },
	{ }
};
MODULE_DEVICE_TABLE(of, s31_ds_of_match);

static struct platform_driver s31_ds_driver = {
	.probe = s31_ds_probe,
	.remove = s31_ds_remove,
	.driver = {
		.name = "esp32s31-ds",
		.of_match_table = s31_ds_of_match,
	},
};
module_platform_driver(s31_ds_driver);

MODULE_DESCRIPTION("ESP32-S31 protected RSA digital signature peripheral");
MODULE_LICENSE("GPL");
