// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/serial_core.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/tty_flip.h>
#include <asm/serial.h>

#define DRIVER_NAME	"esp32s3-acm"
#define DEV_NAME	"ttyGS"
#define UART_NR		4

#define ESP32S3_ACM_TX_FIFO_SIZE	64
#define ESP32S3_ACM_RX_FIFO_SIZE	64

#define USB_SERIAL_JTAG_EP1_REG		0x00
#define USB_SERIAL_JTAG_EP1_CONF_REG	0x04
#define USB_SERIAL_JTAG_WR_DONE				BIT(0)
#define USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE		BIT(1)
#define USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL	BIT(2)
#define USB_SERIAL_JTAG_INT_RAW_REG	0x08
#define USB_SERIAL_JTAG_SOF_INT_RAW			BIT(1)
#define USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_RAW		BIT(3)
#define USB_SERIAL_JTAG_INT_ST_REG	0x0c
#define USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ST	BIT(2)
#define USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ST		BIT(3)
#define USB_SERIAL_JTAG_INT_ENA_REG	0x10
#define USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ENA	BIT(2)
#define USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA		BIT(3)
#define USB_SERIAL_JTAG_INT_CLR_REG	0x14
#define USB_SERIAL_JTAG_SOF_INT_CLR			BIT(1)
#define USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_CLR	BIT(2)
#define USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR		BIT(3)
#define USB_SERIAL_JTAG_IN_EP1_ST_REG	0x2c
#define USB_SERIAL_JTAG_IN_EP1_WR_ADDR			GENMASK(8, 2)

static const struct of_device_id esp32s3_acm_dt_ids[] = {
	{
		.compatible = "esp,esp32s3-acm",
	}, {
		.compatible = "espressif,esp32s31-usb-serial-jtag",
	}, {
		.compatible = "espressif,esp32p4-usb-serial-jtag",
	}, { /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp32s3_acm_dt_ids);

static struct uart_port *esp32s3_acm_ports[UART_NR];

static void esp32s3_acm_write(struct uart_port *port, unsigned long reg, u32 v)
{
	writel(v, port->membase + reg);
}

static u32 esp32s3_acm_read(struct uart_port *port, unsigned long reg)
{
	return readl(port->membase + reg);
}

static bool esp32s31_acm_port(struct uart_port *port)
{
	return of_device_is_compatible(port->dev->of_node,
				       "espressif,esp32s31-usb-serial-jtag");
}

static void esp32s31_acm_enable_sram(struct uart_port *port)
{
	/* S31 gates the USB SRAM clock in the peripheral itself. */
	if (esp32s31_acm_port(port))
		writel(readl(port->membase + 0x48) | BIT(1),
		       port->membase + 0x48);
}

static u32 esp32s3_acm_tx_fifo_free(struct uart_port *port)
{
	u32 status = esp32s3_acm_read(port, USB_SERIAL_JTAG_EP1_CONF_REG);

	return status & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE;
}

static u32 esp32s3_acm_tx_fifo_cnt(struct uart_port *port)
{
	u32 status = esp32s3_acm_read(port, USB_SERIAL_JTAG_IN_EP1_ST_REG);

	return FIELD_GET(USB_SERIAL_JTAG_IN_EP1_WR_ADDR, status);
}

static bool esp32s3_acm_rx_fifo_ready(struct uart_port *port)
{
	/* ESP-IDF LL uses the live EP1 status, not the last USB packet size. */
	return esp32s3_acm_read(port, USB_SERIAL_JTAG_EP1_CONF_REG) &
	       USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL;
}

/* return TIOCSER_TEMT when transmitter is not busy */
static unsigned int esp32s3_acm_tx_empty(struct uart_port *port)
{
	return esp32s3_acm_tx_fifo_cnt(port) == 0 ? TIOCSER_TEMT : 0;
}

static void esp32s3_acm_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
}

static unsigned int esp32s3_acm_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR;
}

static void esp32s3_acm_stop_tx(struct uart_port *port)
{
	u32 int_ena;

	int_ena = esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_ENA_REG);
	int_ena &= ~USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA;
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_ENA_REG, int_ena);
}

static void esp32s3_acm_rxint(struct uart_port *port)
{
	struct tty_port *tty_port = &port->state->port;
	unsigned long flags;
	u32 i;

	spin_lock_irqsave(&port->lock, flags);

	for (i = 0; i < ESP32S3_ACM_RX_FIFO_SIZE &&
		    esp32s3_acm_rx_fifo_ready(port); ++i) {
		u32 rx = esp32s3_acm_read(port, USB_SERIAL_JTAG_EP1_REG);

		++port->icount.rx;
		tty_insert_flip_char(tty_port, rx, TTY_NORMAL);
	}
	spin_unlock_irqrestore(&port->lock, flags);

	if (i)
		tty_flip_buffer_push(tty_port);
}

static void esp32s3_acm_push(struct uart_port *port)
{
	if (esp32s3_acm_tx_fifo_free(port))
		esp32s3_acm_write(port, USB_SERIAL_JTAG_EP1_CONF_REG,
				  USB_SERIAL_JTAG_WR_DONE);
}

static void esp32s3_acm_put_char(struct uart_port *port, u8 c)
{
	esp32s3_acm_write(port, USB_SERIAL_JTAG_EP1_REG, c);
}

static u64 esp32s3_acm_drop_until_ns[UART_NR];
static bool esp32s3_acm_dropping[UART_NR];

/*
 * ESP-IDF usb_serial_jtag_connection_monitor.c / usb_serial_jtag_reg.h:
 * A connected USB Full-Speed host sends SOF every 1 ms, latching SOF_INT_RAW
 * in INT_RAW_REG (offset 0x08, BIT(1) on ESP32-S3, ESP32-P4, and ESP32-S31).
 */
static bool esp32s3_acm_host_present(struct uart_port *port)
{
	return !!(esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_RAW_REG) &
		  USB_SERIAL_JTAG_SOF_INT_RAW);
}

static bool esp32s3_acm_wait_tx_fifo(struct uart_port *port)
{
	unsigned int idx = port->line < UART_NR ? port->line : 0;
	unsigned int tries = 400;
	u64 now;

	/*
	 * TRM USB Serial/JTAG Controller: SERIAL_IN_EP_DATA_FREE is 0 when
	 * the 64-byte IN EP1 buffer is full or while no USB host is attached.
	 * Drop immediately if no host SOF has been seen so console writes do
	 * not stall boot or IRQ-off paths when the USB cable is unplugged.
	 */
	if (esp32s3_acm_tx_fifo_free(port)) {
		WRITE_ONCE(esp32s3_acm_dropping[idx], false);
		return true;
	}
	if (!esp32s3_acm_host_present(port))
		return false;

	now = ktime_get_mono_fast_ns();
	if (!oops_in_progress && now &&
	    READ_ONCE(esp32s3_acm_dropping[idx]) &&
	    now < READ_ONCE(esp32s3_acm_drop_until_ns[idx]))
		return false;

	while (!esp32s3_acm_tx_fifo_free(port)) {
		if (!tries--) {
			/*
			 * Clear SOF_INT_RAW so a subsequent cable unplug is
			 * detected immediately once the backoff expires.
			 */
			esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_CLR_REG,
					  USB_SERIAL_JTAG_SOF_INT_CLR);
			if (!oops_in_progress && now) {
				WRITE_ONCE(esp32s3_acm_drop_until_ns[idx],
					   now + 250ULL * NSEC_PER_MSEC);
				WRITE_ONCE(esp32s3_acm_dropping[idx], true);
			}
			return false;
		}
		udelay(10);
	}
	WRITE_ONCE(esp32s3_acm_dropping[idx], false);
	return true;
}

#ifdef CONFIG_CONSOLE_POLL
static void esp32s3_acm_put_char_sync(struct uart_port *port, u8 c)
{
	if (!esp32s3_acm_wait_tx_fifo(port))
		return;
	esp32s3_acm_put_char(port, c);
	esp32s3_acm_push(port);
}
#endif

static void esp32s3_acm_enable_tx_irq(struct uart_port *port)
{
	u32 int_ena = esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_ENA_REG);

	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_ENA_REG,
			  int_ena | USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
}

static void esp32s3_acm_transmit_buffer(struct uart_port *port)
{
	unsigned int pending, written = 0;
	u8 ch;

	lockdep_assert_held(&port->lock);

	/*
	 * TRM USB Serial/JTAG - SERIAL_IN_EP_DATA_FREE is 0 after WR_DONE,
	 * after a full packet, or while disconnected. When no host SOF has
	 * been observed, discard pending TX bytes and keep IN_EMPTY masked
	 * so tty writers (e.g. getty) never hang or trigger spurious IRQs
	 * from power-on SERIAL_IN_EMPTY_INT_RAW.
	 */
	if (!esp32s3_acm_tx_fifo_free(port)) {
		if (!esp32s3_acm_host_present(port)) {
			esp32s3_acm_stop_tx(port);
			uart_port_tx(port, ch, true, ({}));
			return;
		}
		esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_CLR_REG,
				  USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR);
		if (!esp32s3_acm_tx_fifo_free(port)) {
			if (esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_RAW_REG) &
			    USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_RAW)
				esp32s3_acm_stop_tx(port);
			else
				esp32s3_acm_enable_tx_irq(port);
			return;
		}
	}

	pending = uart_port_tx_limited(port, ch, ESP32S3_ACM_TX_FIFO_SIZE,
				       esp32s3_acm_tx_fifo_free(port),
				       ({ esp32s3_acm_put_char(port, ch); written++; }),
				       ({}));

	/* A full 64-byte packet needs a following short packet or ZLP. */
	if (pending || (written == ESP32S3_ACM_TX_FIFO_SIZE &&
			!esp32s3_acm_tx_fifo_free(port)))
		esp32s3_acm_enable_tx_irq(port);
	esp32s3_acm_push(port);
}

static void esp32s3_acm_txint(struct uart_port *port)
{
	unsigned long flags;

	/* start_tx and IN_EMPTY drain the same serial-core transmit FIFO. */
	uart_port_lock_irqsave(port, &flags);
	esp32s3_acm_transmit_buffer(port);
	uart_port_unlock_irqrestore(port, flags);
}

static irqreturn_t esp32s3_acm_int(int irq, void *dev_id)
{
	struct uart_port *port = dev_id;
	u32 status;

	status = esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_ST_REG);
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_CLR_REG, status);

	if (status & USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ST)
		esp32s3_acm_rxint(port);
	if (status & USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ST)
		esp32s3_acm_txint(port);

	return IRQ_RETVAL(status);
}

static void esp32s3_acm_start_tx(struct uart_port *port)
{
	esp32s3_acm_transmit_buffer(port);
}

static void esp32s3_acm_stop_rx(struct uart_port *port)
{
	u32 int_ena;

	int_ena = esp32s3_acm_read(port, USB_SERIAL_JTAG_INT_ENA_REG);
	int_ena &= ~USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ENA;
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_ENA_REG, int_ena);
}

static int esp32s3_acm_startup(struct uart_port *port)
{
	int ret;

	ret = pm_runtime_resume_and_get(port->dev);
	if (ret < 0)
		return ret;

	ret = request_irq(port->irq, esp32s3_acm_int, 0, DRIVER_NAME, port);
	if (ret) {
		pm_runtime_put_sync_suspend(port->dev);
		return ret;
	}
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_CLR_REG,
			  USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_CLR |
			  USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR);
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_ENA_REG,
			  USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ENA);
	/*
	 * Clearing OUT_RECV_PKT_INT_CLR drops the latched interrupt for any
	 * packet received while the port was closed (e.g. before getty opens
	 * ttyGS0). Service already-buffered bytes immediately so OUT EP1 is
	 * freed and the host does not stall waiting for FIFO space.
	 */
	if (esp32s3_acm_rx_fifo_ready(port))
		esp32s3_acm_rxint(port);

	return 0;
}

static void esp32s3_acm_shutdown(struct uart_port *port)
{
	esp32s3_acm_write(port, USB_SERIAL_JTAG_INT_ENA_REG, 0);
	free_irq(port->irq, port);
	pm_runtime_put_sync_suspend(port->dev);
}

static void esp32s3_acm_set_termios(struct uart_port *port,
				    struct ktermios *termios,
				    const struct ktermios *old)
{
}

static const char *esp32s3_acm_type(struct uart_port *port)
{
	return "ESP32S3 ACM";
}

/* configure/auto-configure the port */
static void esp32s3_acm_config_port(struct uart_port *port, int flags)
{
	if (flags & UART_CONFIG_TYPE)
		port->type = PORT_GENERIC;
}

#ifdef CONFIG_CONSOLE_POLL
static void esp32s3_acm_poll_put_char(struct uart_port *port, unsigned char c)
{
	esp32s3_acm_put_char_sync(port, c);
}

static int esp32s3_acm_poll_get_char(struct uart_port *port)
{
	if (esp32s3_acm_rx_fifo_ready(port))
		return esp32s3_acm_read(port, USB_SERIAL_JTAG_EP1_REG);
	else
		return NO_POLL_CHAR;
}
#endif

static const struct uart_ops esp32s3_acm_pops = {
	.tx_empty	= esp32s3_acm_tx_empty,
	.set_mctrl	= esp32s3_acm_set_mctrl,
	.get_mctrl	= esp32s3_acm_get_mctrl,
	.stop_tx	= esp32s3_acm_stop_tx,
	.start_tx	= esp32s3_acm_start_tx,
	.stop_rx	= esp32s3_acm_stop_rx,
	.startup	= esp32s3_acm_startup,
	.shutdown	= esp32s3_acm_shutdown,
	.set_termios	= esp32s3_acm_set_termios,
	.type		= esp32s3_acm_type,
	.config_port	= esp32s3_acm_config_port,
#ifdef CONFIG_CONSOLE_POLL
	.poll_put_char	= esp32s3_acm_poll_put_char,
	.poll_get_char	= esp32s3_acm_poll_get_char,
#endif
};

static void esp32s3_acm_string_write(struct uart_port *port, const char *s,
				     unsigned int count)
{
	unsigned int i, written = 0;

	for (i = 0; i < count; i++, s++) {
		if (*s == '\n') {
			if (!esp32s3_acm_wait_tx_fifo(port))
				return;
			esp32s3_acm_put_char(port, '\r');
			written++;
		}
		if (!esp32s3_acm_wait_tx_fifo(port))
			return;
		esp32s3_acm_put_char(port, *s);
		written++;
	}
	if (written)
		esp32s3_acm_push(port);
}

static void
esp32s3_acm_console_write(struct console *co, const char *s, unsigned int count)
{
	struct uart_port *port = esp32s3_acm_ports[co->index];
	unsigned long flags;
	bool locked = true;

	if (port->sysrq)
		locked = false;
	else if (oops_in_progress)
		locked = spin_trylock_irqsave(&port->lock, flags);
	else
		spin_lock_irqsave(&port->lock, flags);

	esp32s3_acm_string_write(port, s, count);

	if (locked)
		spin_unlock_irqrestore(&port->lock, flags);
}

static struct uart_driver esp32s3_acm_reg;
static struct console esp32s3_acm_console = {
	.name		= DEV_NAME,
	.write		= esp32s3_acm_console_write,
	.device		= uart_console_device,
	.flags		= CON_PRINTBUFFER,
	.index		= -1,
	.data		= &esp32s3_acm_reg,
};

static void esp32s3_acm_earlycon_write(struct console *con, const char *s,
				      unsigned int n)
{
	struct earlycon_device *dev = con->data;

	esp32s3_acm_string_write(&dev->port, s, n);
}

#ifdef CONFIG_CONSOLE_POLL
static int esp32s3_acm_earlycon_read(struct console *con, char *s, unsigned int n)
{
	struct earlycon_device *dev = con->data;
	unsigned int num_read = 0;

	while (num_read < n) {
		int c = esp32s3_acm_poll_get_char(&dev->port);

		if (c == NO_POLL_CHAR)
			break;
		s[num_read++] = c;
	}
	return num_read;
}
#endif

static int __init esp32s3_acm_early_console_setup(struct earlycon_device *device,
						   const char *options)
{
	if (!device->port.membase)
		return -ENODEV;

	device->con->write = esp32s3_acm_earlycon_write;
#ifdef CONFIG_CONSOLE_POLL
	device->con->read = esp32s3_acm_earlycon_read;
#endif
	return 0;
}

OF_EARLYCON_DECLARE(esp32s3acm, "esp,esp32s3-acm",
		    esp32s3_acm_early_console_setup);
OF_EARLYCON_DECLARE(esp32p4acm, "espressif,esp32p4-usb-serial-jtag",
		   esp32s3_acm_early_console_setup);

static int __init esp32s31_acm_early_console_setup(struct earlycon_device *device,
						   const char *options)
{
	if (!device->port.membase)
		return -ENODEV;

	/* S31-specific: ROM may leave the peripheral USB SRAM clock gated. */
	writel(readl(device->port.membase + 0x48) | BIT(1),
	       device->port.membase + 0x48);

	return esp32s3_acm_early_console_setup(device, options);
}
OF_EARLYCON_DECLARE(esp32s31acm, "espressif,esp32s31-usb-serial-jtag",
		    esp32s31_acm_early_console_setup);

static struct uart_driver esp32s3_acm_reg = {
	.owner		= THIS_MODULE,
	.driver_name	= DRIVER_NAME,
	.dev_name	= DEV_NAME,
	.nr		= ARRAY_SIZE(esp32s3_acm_ports),
	.cons		= &esp32s3_acm_console,
};

static int esp32s3_acm_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct uart_port *port;
	struct resource *res;
	int ret;

	port = devm_kzalloc(&pdev->dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	ret = of_alias_get_id(np, "usbserial");
	if (ret < 0)
		ret = of_alias_get_id(np, "serial");
	if (ret < 0) {
		dev_err(&pdev->dev, "failed to get alias id, errno %d\n", ret);
		return ret;
	}
	if (ret >= UART_NR) {
		dev_err(&pdev->dev, "driver limited to %d serial ports\n",
			UART_NR);
		return -ENOMEM;
	}

	port->line = ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	port->mapbase = res->start;
	port->membase = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(port->membase))
		return PTR_ERR(port->membase);

	port->dev = &pdev->dev;
	port->type = PORT_GENERIC;
	port->iotype = UPIO_MEM;
	port->irq = platform_get_irq(pdev, 0);
	port->ops = &esp32s3_acm_pops;
	port->flags = UPF_BOOT_AUTOCONF;
	port->has_sysrq = 1;
	port->fifosize = ESP32S3_ACM_TX_FIFO_SIZE;

	esp32s31_acm_enable_sram(port);

	esp32s3_acm_ports[port->line] = port;

	platform_set_drvdata(pdev, port);

	ret = uart_add_one_port(&esp32s3_acm_reg, port);
	if (ret)
		return ret;

	/*
	 * An unopened USB Serial/JTAG port must not keep HPCNNT powered.  A
	 * configured console is deliberately left active because console writes
	 * cannot sleep to resume a powered-down domain.
	 */
	pm_runtime_set_active(&pdev->dev);
	pm_runtime_enable(&pdev->dev);
	if (!uart_console(port))
		pm_runtime_idle(&pdev->dev);

	return 0;
}

static void esp32s3_acm_remove(struct platform_device *pdev)
{
	struct uart_port *port = platform_get_drvdata(pdev);

	pm_runtime_resume_and_get(&pdev->dev);
	uart_remove_one_port(&esp32s3_acm_reg, port);
	pm_runtime_disable(&pdev->dev);
	pm_runtime_put_noidle(&pdev->dev);
}

static int esp32s3_acm_runtime_suspend(struct device *dev)
{
	return 0;
}

static int esp32s3_acm_runtime_resume(struct device *dev)
{
	struct uart_port *port = dev_get_drvdata(dev);

	esp32s31_acm_enable_sram(port);
	return 0;
}

static const struct dev_pm_ops esp32s3_acm_pm_ops = {
	SET_RUNTIME_PM_OPS(esp32s3_acm_runtime_suspend,
			   esp32s3_acm_runtime_resume, NULL)
};


static struct platform_driver esp32s3_acm_driver = {
	.probe		= esp32s3_acm_probe,
	.remove		= esp32s3_acm_remove,
	.driver		= {
		.name	= DRIVER_NAME,
		.of_match_table	= esp32s3_acm_dt_ids,
		.pm = &esp32s3_acm_pm_ops,
	},
};

static int __init esp32s3_acm_init(void)
{
	int ret;

	ret = uart_register_driver(&esp32s3_acm_reg);
	if (ret)
		return ret;

	ret = platform_driver_register(&esp32s3_acm_driver);
	if (ret)
		uart_unregister_driver(&esp32s3_acm_reg);

	return ret;
}

static void __exit esp32s3_acm_exit(void)
{
	platform_driver_unregister(&esp32s3_acm_driver);
	uart_unregister_driver(&esp32s3_acm_reg);
}

module_init(esp32s3_acm_init);
module_exit(esp32s3_acm_exit);

MODULE_AUTHOR("Max Filippov <jcmvbkbc@gmail.com>");
MODULE_DESCRIPTION("Espressif ESP32 USB ACM gadget support");
MODULE_LICENSE("GPL");
