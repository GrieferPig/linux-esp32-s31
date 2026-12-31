// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-P4 / ESP32-S31 Parallel IO (PARLIO) framed DMA controller.
 * P4 v1.3 TRM ch.56 / S31 TRM ch.33.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/espressif-parlio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>

#define RX_MODE			0x00
#define  RX_SOFTWARE_MODE	FIELD_PREP(GENMASK(31, 30), 2)
#define  RX_SW_EN		BIT(25)
#define  RX_MODE_MASK		GENMASK(31, 25)
#define RX_DATA			0x04
#define  DATA_WIDTH		GENMASK(31, 29)
#define  DATA_MSB_FIRST		BIT(28)
#define  DATA_BITLEN		GENMASK(27, 9)
#define RX_GENERAL		0x08
#define  RX_EXT_EOF		BIT(30)
#define  RX_TIMEOUT_EN		BIT(29)
#define RX_START		0x0c
#define TX_DATA			0x10
#define TX_START		0x14
#define TX_GENERAL		0x18
#define  TX_VALID		BIT(31)
#define  TX_CLK_GATING		BIT(30)
#define FIFO_CFG		0x1c
#define  RX_FIFO_RESET		BIT(31)
#define  TX_FIFO_RESET		BIT(30)
#define RX_UPDATE		0x20
#define TX_STATUS		0x24
#define  TX_READY		BIT(31)
#define INT_EN			0x28
#define  INT_TX_UNDERRUN	BIT(0)
#define  INT_RX_OVERFLOW	BIT(1)
#define  INT_TX_EOF		BIT(2)
#define  INT_ALL		GENMASK(2, 0)
#define INT_STATUS		0x30
#define INT_CLEAR		0x34
#define RX_CLOCK		0x44
#define TX_CLOCK		0x48
#define  TX_CLOCK_INVERT	BIT(31)
#define REG_CLOCK		0x120
#define  REG_CLOCK_ON		BIT(31)
#define START			BIT(31)
#define UPDATE			BIT(31)

#define PARLIO_MAX_BYTES	4096
#define PARLIO_MAX_HZ		40000000
#define PARLIO_IRQ_MARGIN_MS	20

struct espressif_parlio_data {
	bool noncoherent_dma;
	bool even_len_16bit;
	bool split_irq_mask;
};

struct espressif_parlio_dma {
	struct dma_chan *chan;
	struct completion done;
	enum dmaengine_tx_result result;
};

struct espressif_parlio {
	void __iomem *base;
	const struct espressif_parlio_data *data;
	struct clk *xtal, *rx_pad, *rx_clk, *tx_clk;
	struct reset_control *rx_reset, *tx_reset;
	struct espressif_parlio_dma rx, tx;
	struct completion tx_eof;
	struct mutex lock;
	u32 width;
	u32 irq_error;
	int irq_rx, irq_tx;
	bool tx_clk_invert;
	bool tx_clk_gating;
	bool tx_valid_enable;
	int msb_first; /* -1: auto (width < 8), 0: LSB first, 1: MSB first */
};

static irqreturn_t espressif_parlio_irq(int irq, void *arg)
{
	struct espressif_parlio *parlio = arg;
	u32 mask = INT_ALL;
	u32 status;

	if (parlio->data->split_irq_mask)
		mask = irq == parlio->irq_rx ? INT_RX_OVERFLOW :
		       INT_TX_EOF | INT_TX_UNDERRUN;

	status = readl(parlio->base + INT_STATUS) & mask;
	if (!status)
		return IRQ_NONE;
	writel(status, parlio->base + INT_CLEAR);
	if (status & (INT_RX_OVERFLOW | INT_TX_UNDERRUN)) {
		WRITE_ONCE(parlio->irq_error, status);
		complete(&parlio->rx.done);
		complete(&parlio->tx.done);
		if (parlio->data->split_irq_mask)
			complete(&parlio->tx_eof);
	}
	if (!parlio->data->split_irq_mask || (status & INT_TX_EOF))
		complete(&parlio->tx_eof);
	return IRQ_HANDLED;
}

static void espressif_parlio_dma_done(void *arg,
				      const struct dmaengine_result *result)
{
	struct espressif_parlio_dma *dma = arg;

	WRITE_ONCE(dma->result, result->result);
	complete(&dma->done);
}

static int espressif_parlio_submit(struct espressif_parlio_dma *dma,
				   dma_addr_t addr, size_t length,
				   enum dma_transfer_direction dir)
{
	struct dma_async_tx_descriptor *desc;

	reinit_completion(&dma->done);
	WRITE_ONCE(dma->result, DMA_TRANS_ABORTED);
	desc = dmaengine_prep_slave_single(dma->chan, addr, length, dir,
					   DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc)
		return -ENOMEM;

	desc->callback_result = espressif_parlio_dma_done;
	desc->callback_param = dma;

	return dma_submit_error(dmaengine_submit(desc));
}

static int espressif_parlio_reset_unit(struct espressif_parlio *parlio,
				       bool receive)
{
	struct clk *clk = receive ? parlio->rx_clk : parlio->tx_clk;
	struct reset_control *rst = receive ? parlio->rx_reset : parlio->tx_reset;
	unsigned long rate;
	int ret;

	if (receive) {
		ret = clk_set_parent(clk, parlio->xtal);
		if (ret)
			return ret;
	}
	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;

	rate = clk_get_rate(clk);
	ret = reset_control_reset(rst);
	if (!ret) {
		writel(receive ? RX_FIFO_RESET : TX_FIFO_RESET,
		       parlio->base + FIFO_CFG);
		/* Async FIFO reset needs two core clock cycles. */
		ndelay(DIV_ROUND_UP_ULL(2ULL * NSEC_PER_SEC, rate));
		writel(0, parlio->base + FIFO_CFG);
	}
	clk_disable_unprepare(clk);

	if (!ret && receive)
		ret = clk_set_parent(clk, parlio->rx_pad);
	return ret;
}

static int espressif_parlio_wait(struct completion *done, unsigned long deadline)
{
	long ret, remaining = (long)(deadline - jiffies);

	ret = wait_for_completion_interruptible_timeout(done, max(remaining, 0L));
	if (ret < 0)
		return ret;
	return ret ? 0 : -ETIMEDOUT;
}

static int espressif_parlio_transfer(struct espressif_parlio *parlio,
				     dma_addr_t rx_addr, dma_addr_t tx_addr,
				     size_t length, u32 width,
				     bool receive, bool transmit)
{
	void __iomem *base = parlio->base;
	unsigned int rate, usec;
	unsigned long deadline;
	bool rx_running = false, tx_running = false;
	u32 v, data_cfg, mask = 0;
	int ret, stop_ret;

	if (receive) {
		ret = espressif_parlio_reset_unit(parlio, true);
		if (ret)
			return ret;
		mask |= INT_RX_OVERFLOW;
	}
	if (transmit) {
		ret = espressif_parlio_reset_unit(parlio, false);
		if (ret)
			return ret;
		mask |= INT_TX_UNDERRUN | INT_TX_EOF;
	}

	data_cfg = FIELD_PREP(DATA_WIDTH, ilog2(width)) |
		   FIELD_PREP(DATA_BITLEN, length * 8);
	if (parlio->msb_first > 0 || (parlio->msb_first < 0 && width < 8))
		data_cfg |= DATA_MSB_FIRST;

	writel(INT_ALL, base + INT_CLEAR);
	WRITE_ONCE(parlio->irq_error, 0);
	if (receive) {
		v = readl(base + RX_MODE) & ~RX_MODE_MASK;
		writel(v | RX_SOFTWARE_MODE, base + RX_MODE);
		writel(data_cfg, base + RX_DATA);
		/*
		 * P4 v1.3 reports ERR EOF with a zero RX_TIMEOUT_THRES even
		 * with RX_TIMEOUT_EN cleared. Preserve the reset threshold.
		 */
		v = readl(base + RX_GENERAL);
		writel(v & ~(RX_EXT_EOF | RX_TIMEOUT_EN), base + RX_GENERAL);
		writel(0, base + RX_CLOCK);
		writel(UPDATE, base + RX_UPDATE);
		ret = readl_poll_timeout(base + RX_UPDATE, v, !(v & UPDATE), 1, 1000);
		if (ret)
			return ret;
		ret = espressif_parlio_submit(&parlio->rx, rx_addr, length,
					      DMA_DEV_TO_MEM);
		if (ret)
			return ret;
	}
	if (transmit) {
		u32 tx_gen = 0;

		/* TX VALID occupies data line 15 on P4 rev1.3 and S31. */
		if (width != 16) {
			if (parlio->tx_valid_enable)
				tx_gen |= TX_VALID;
			if (parlio->tx_clk_gating)
				tx_gen |= TX_CLK_GATING;
		}
		writel(tx_gen, base + TX_GENERAL);
		writel(data_cfg, base + TX_DATA);
		writel(parlio->tx_clk_invert ? TX_CLOCK_INVERT : 0,
		       base + TX_CLOCK);
		reinit_completion(&parlio->tx_eof);
		ret = espressif_parlio_submit(&parlio->tx, tx_addr, length,
					      DMA_MEM_TO_DEV);
		if (ret)
			goto stop;
	}
	writel(mask, base + INT_EN);

	if (receive) {
		dma_async_issue_pending(parlio->rx.chan);
		writel(START, base + RX_START);
		ret = clk_prepare_enable(parlio->rx_clk);
		if (ret)
			goto stop;
		rx_running = true;
		writel(readl(base + RX_MODE) | RX_SW_EN, base + RX_MODE);
	}
	if (transmit) {
		dma_async_issue_pending(parlio->tx.chan);
		ret = readl_poll_timeout(base + TX_STATUS, v, v & TX_READY, 1, 1000);
		if (ret)
			goto stop;
		writel(START, base + TX_START);
		ret = clk_prepare_enable(parlio->tx_clk);
		if (ret)
			goto stop;
		tx_running = true;
	}

	rate = receive ? clk_get_rate(parlio->rx_pad) : clk_get_rate(parlio->tx_clk);
	if (transmit)
		rate = min_t(unsigned int, rate, clk_get_rate(parlio->tx_clk));
	usec = DIV_ROUND_UP_ULL((u64)length * 8 * USEC_PER_SEC, rate * width);
	deadline = jiffies + usecs_to_jiffies(usec) +
		   msecs_to_jiffies(PARLIO_IRQ_MARGIN_MS);

	ret = receive ? espressif_parlio_wait(&parlio->rx.done, deadline) : 0;
	if (!ret && transmit)
		ret = espressif_parlio_wait(&parlio->tx.done, deadline);
	if (!ret && transmit)
		ret = espressif_parlio_wait(&parlio->tx_eof, deadline);
	if (!ret && (READ_ONCE(parlio->irq_error) ||
		     (receive && READ_ONCE(parlio->rx.result) != DMA_TRANS_NOERROR) ||
		     (transmit && READ_ONCE(parlio->tx.result) != DMA_TRANS_NOERROR)))
		ret = -EIO;
stop:
	writel(0, base + INT_EN);
	if (rx_running)
		clk_disable_unprepare(parlio->rx_clk);
	if (tx_running)
		clk_disable_unprepare(parlio->tx_clk);
	writel(0, base + RX_START);
	writel(0, base + TX_START);
	synchronize_irq(parlio->irq_rx);
	synchronize_irq(parlio->irq_tx);
	if (receive) {
		stop_ret = dmaengine_terminate_sync(parlio->rx.chan);
		if (!ret)
			ret = stop_ret;
	}
	if (transmit) {
		stop_ret = dmaengine_terminate_sync(parlio->tx.chan);
		if (!ret)
			ret = stop_ret;
	}
	return ret;
}

static struct platform_driver espressif_parlio_driver;

ssize_t espressif_parlio_xfer(struct device *dev, void *rx, const void *tx,
			      size_t length, unsigned int width)
{
	struct espressif_parlio *parlio;
	bool noncoh;
	struct device *rx_dev = NULL, *tx_dev = NULL;
	dma_addr_t rx_addr = 0, tx_addr = 0;
	void *in = NULL, *out = NULL;
	int ret;

	if (!dev)
		return -EINVAL;
	if (!length)
		return 0;
	if (length > PARLIO_MAX_BYTES)
		return -EMSGSIZE;
	if (!rx && !tx)
		return -EINVAL;

	device_lock(dev);
	if (dev->driver != &espressif_parlio_driver.driver) {
		device_unlock(dev);
		return -ENODEV;
	}
	parlio = dev_get_drvdata(dev);
	noncoh = parlio->data->noncoherent_dma;
	width = width ?: parlio->width;
	if (width > parlio->width || !is_power_of_2(width) ||
	    (parlio->data->even_len_16bit && width == 16 && (length & 1))) {
		device_unlock(dev);
		return -EINVAL;
	}
	ret = mutex_lock_interruptible(&parlio->lock);
	if (ret) {
		device_unlock(dev);
		return ret;
	}
	if (tx) {
		tx_dev = dmaengine_get_dma_device(parlio->tx.chan);
		if (noncoh)
			out = dma_alloc_noncoherent(tx_dev, length, &tx_addr,
						    DMA_TO_DEVICE, GFP_KERNEL);
		else
			out = dma_alloc_coherent(tx_dev, length, &tx_addr,
						 GFP_KERNEL);
		if (!out) {
			ret = -ENOMEM;
			goto out;
		}
		memcpy(out, tx, length);
	}
	if (rx) {
		rx_dev = dmaengine_get_dma_device(parlio->rx.chan);
		if (noncoh)
			in = dma_alloc_noncoherent(rx_dev, length, &rx_addr,
						   DMA_FROM_DEVICE, GFP_KERNEL);
		else
			in = dma_alloc_coherent(rx_dev, length, &rx_addr,
						GFP_KERNEL);
		if (!in) {
			ret = -ENOMEM;
			goto out;
		}
		memset(in, 0, length);
	}
	if (noncoh) {
		if (out)
			dma_sync_single_for_device(tx_dev, tx_addr, length,
						   DMA_TO_DEVICE);
		if (in)
			dma_sync_single_for_device(rx_dev, rx_addr, length,
						   DMA_FROM_DEVICE);
	}
	ret = espressif_parlio_transfer(parlio, rx_addr, tx_addr, length, width,
					!!rx, !!tx);
	if (noncoh) {
		if (out)
			dma_sync_single_for_cpu(tx_dev, tx_addr, length,
						DMA_TO_DEVICE);
		if (in)
			dma_sync_single_for_cpu(rx_dev, rx_addr, length,
						DMA_FROM_DEVICE);
	}
	if (!ret && in)
		memcpy(rx, in, length);
out:
	if (in) {
		if (noncoh)
			dma_free_noncoherent(rx_dev, length, in, rx_addr,
					     DMA_FROM_DEVICE);
		else
			dma_free_coherent(rx_dev, length, in, rx_addr);
	}
	if (out) {
		if (noncoh)
			dma_free_noncoherent(tx_dev, length, out, tx_addr,
					     DMA_TO_DEVICE);
		else
			dma_free_coherent(tx_dev, length, out, tx_addr);
	}
	mutex_unlock(&parlio->lock);
	device_unlock(dev);
	return ret ? ret : length;
}
EXPORT_SYMBOL_GPL(espressif_parlio_xfer);

static int espressif_parlio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *bus_reset;
	struct clk *bus;
	struct espressif_parlio *parlio;
	struct dma_slave_config cfg = {
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.dst_maxburst = 8,
		.src_maxburst = 8,
	};
	u32 tx_rate;
	int ret;

	parlio = devm_kzalloc(dev, sizeof(*parlio), GFP_KERNEL);
	if (!parlio)
		return -ENOMEM;
	parlio->data = device_get_match_data(dev);
	if (!parlio->data)
		return -EINVAL;
	mutex_init(&parlio->lock);
	init_completion(&parlio->rx.done);
	init_completion(&parlio->tx.done);
	init_completion(&parlio->tx_eof);

	parlio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(parlio->base))
		return PTR_ERR(parlio->base);
	if (device_property_read_u32(dev, "espressif,data-width", &parlio->width) ||
	    !is_power_of_2(parlio->width) || parlio->width > 16 ||
	    device_property_read_u32(dev, "clock-frequency", &tx_rate) ||
	    !tx_rate || tx_rate > PARLIO_MAX_HZ)
		return -EINVAL;

	bus = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(bus))
		return dev_err_probe(dev, PTR_ERR(bus), "failed to enable bus clock\n");
	parlio->rx_clk = devm_clk_get(dev, "rx");
	if (IS_ERR(parlio->rx_clk))
		return dev_err_probe(dev, PTR_ERR(parlio->rx_clk), "failed to get RX clock\n");
	parlio->tx_clk = devm_clk_get(dev, "tx");
	if (IS_ERR(parlio->tx_clk))
		return dev_err_probe(dev, PTR_ERR(parlio->tx_clk), "failed to get TX clock\n");
	parlio->xtal = devm_clk_get(dev, "xtal");
	if (IS_ERR(parlio->xtal))
		return dev_err_probe(dev, PTR_ERR(parlio->xtal), "failed to get crystal clock\n");
	parlio->rx_pad = devm_clk_get(dev, "rx-pad");
	if (IS_ERR(parlio->rx_pad))
		return dev_err_probe(dev, PTR_ERR(parlio->rx_pad), "failed to get pad clock\n");
	if (!clk_get_rate(parlio->xtal) || !clk_get_rate(parlio->rx_pad) ||
	    clk_get_rate(parlio->rx_pad) > PARLIO_MAX_HZ)
		return -EINVAL;
	ret = clk_set_rate(parlio->tx_clk, tx_rate);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set TX clock rate\n");

	bus_reset = devm_reset_control_get_exclusive(dev, "bus");
	if (IS_ERR(bus_reset))
		return dev_err_probe(dev, PTR_ERR(bus_reset), "failed to get bus reset\n");
	parlio->rx_reset = devm_reset_control_get_exclusive(dev, "rx");
	if (IS_ERR(parlio->rx_reset))
		return dev_err_probe(dev, PTR_ERR(parlio->rx_reset), "failed to get RX reset\n");
	parlio->tx_reset = devm_reset_control_get_exclusive(dev, "tx");
	if (IS_ERR(parlio->tx_reset))
		return dev_err_probe(dev, PTR_ERR(parlio->tx_reset), "failed to get TX reset\n");

	ret = reset_control_reset(bus_reset);
	if (ret)
		return ret;
	writel(REG_CLOCK_ON, parlio->base + REG_CLOCK);

	parlio->rx.chan = devm_dma_request_chan(dev, "rx");
	if (IS_ERR(parlio->rx.chan))
		return dev_err_probe(dev, PTR_ERR(parlio->rx.chan), "failed to get RX DMA\n");
	parlio->tx.chan = devm_dma_request_chan(dev, "tx");
	if (IS_ERR(parlio->tx.chan))
		return dev_err_probe(dev, PTR_ERR(parlio->tx.chan), "failed to get TX DMA\n");
	cfg.direction = DMA_DEV_TO_MEM;
	ret = dmaengine_slave_config(parlio->rx.chan, &cfg);
	if (ret)
		return ret;
	cfg.direction = DMA_MEM_TO_DEV;
	ret = dmaengine_slave_config(parlio->tx.chan, &cfg);
	if (ret)
		return ret;

	parlio->irq_rx = platform_get_irq_byname(pdev, "rx");
	if (parlio->irq_rx < 0)
		return parlio->irq_rx;
	parlio->irq_tx = platform_get_irq_byname(pdev, "tx");
	if (parlio->irq_tx < 0)
		return parlio->irq_tx;
	ret = devm_request_irq(dev, parlio->irq_rx, espressif_parlio_irq, 0,
			       dev_name(dev), parlio);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, parlio->irq_tx, espressif_parlio_irq, 0,
			       dev_name(dev), parlio);
	if (ret)
		return ret;

	parlio->tx_clk_invert = !device_property_read_bool(dev, "espressif,no-tx-clk-invert");
	parlio->tx_clk_gating = !device_property_read_bool(dev, "espressif,no-tx-clk-gating");
	parlio->tx_valid_enable = !device_property_read_bool(dev, "espressif,no-tx-valid");
	parlio->msb_first = device_property_present(dev, "espressif,msb-first") ? 1 :
			    device_property_present(dev, "espressif,lsb-first") ? 0 : -1;
	platform_set_drvdata(pdev, parlio);
	return 0;
}

static void espressif_parlio_remove(struct platform_device *pdev)
{
	struct espressif_parlio *parlio = platform_get_drvdata(pdev);

	mutex_lock(&parlio->lock);
	writel(0, parlio->base + INT_EN);
	mutex_unlock(&parlio->lock);
}

static const struct espressif_parlio_data esp32p4_parlio_data = {
	.noncoherent_dma = false,
	.even_len_16bit = true,
	.split_irq_mask = false,
};

static const struct espressif_parlio_data esp32s31_parlio_data = {
	.noncoherent_dma = true,
	.even_len_16bit = false,
	.split_irq_mask = true,
};

static const struct of_device_id espressif_parlio_of_match[] = {
	{ .compatible = "espressif,esp32p4-parlio", .data = &esp32p4_parlio_data },
	{ .compatible = "espressif,esp32s31-parlio", .data = &esp32s31_parlio_data },
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_parlio_of_match);

static ssize_t tx_clk_invert_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", p->tx_clk_invert);
}

static ssize_t tx_clk_invert_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	mutex_lock(&p->lock);
	p->tx_clk_invert = val;
	mutex_unlock(&p->lock);
	return count;
}
static DEVICE_ATTR_RW(tx_clk_invert);

static ssize_t tx_clk_gating_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", p->tx_clk_gating);
}

static ssize_t tx_clk_gating_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	mutex_lock(&p->lock);
	p->tx_clk_gating = val;
	mutex_unlock(&p->lock);
	return count;
}
static DEVICE_ATTR_RW(tx_clk_gating);

static ssize_t tx_valid_enable_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", p->tx_valid_enable);
}

static ssize_t tx_valid_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	mutex_lock(&p->lock);
	p->tx_valid_enable = val;
	mutex_unlock(&p->lock);
	return count;
}
static DEVICE_ATTR_RW(tx_valid_enable);

static ssize_t msb_first_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", p->msb_first < 0 ? "auto" :
			  p->msb_first ? "1" : "0");
}

static ssize_t msb_first_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct espressif_parlio *p = dev_get_drvdata(dev);
	bool val;
	int ret;

	mutex_lock(&p->lock);
	if (sysfs_streq(buf, "auto")) {
		p->msb_first = -1;
		mutex_unlock(&p->lock);
		return count;
	}
	ret = kstrtobool(buf, &val);
	if (!ret)
		p->msb_first = val ? 1 : 0;
	mutex_unlock(&p->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(msb_first);

static struct attribute *espressif_parlio_attrs[] = {
	&dev_attr_tx_clk_invert.attr,
	&dev_attr_tx_clk_gating.attr,
	&dev_attr_tx_valid_enable.attr,
	&dev_attr_msb_first.attr,
	NULL,
};
ATTRIBUTE_GROUPS(espressif_parlio);

static struct platform_driver espressif_parlio_driver = {
	.probe = espressif_parlio_probe,
	.remove = espressif_parlio_remove,
	.driver = {
		.name = "espressif-parlio",
		.of_match_table = espressif_parlio_of_match,
		.dev_groups = espressif_parlio_groups,
	},
};
module_platform_driver(espressif_parlio_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4 / ESP32-S31 parallel I/O controller");
MODULE_LICENSE("GPL");
