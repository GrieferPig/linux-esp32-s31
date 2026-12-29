// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 Common Clock Framework (CCF) peripheral, PLL, and bus clock/reset
 * driver.
 *
 * All register offsets, mux encodings, dividers, and gate bits follow
 * ESP32-P4 TRM Chapter 12 "Reset and Clock" (HP_SYS_CLKRST, LP_CLKRST, LPPERI)
 * cross-checked against ESP-IDF esp_hal_clock / clk_gate_ll.h.
 */
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/rational.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/stop_machine.h>

#include <dt-bindings/clock/esp32p4-peripheral-clock.h>

/* TRM ch.12 §12.4.1 HP_SYS_CLKRST (0x500e6000) register offsets */
#define ROOT_CLK0		0x04
#define ROOT_CLK1		0x08
#define ROOT_CLK2		0x0c
#define ROOT_CLK3		0x10
#define SOC_CLK0		0x14
#define SOC_CLK1		0x18
#define SOC_CLK2		0x1c
#define SOC_CLK3		0x20
#define REF_CLK0		0x24
#define REF_CLK1		0x28
#define REF_CLK2		0x2c
#define EMAC_RMII_CLK_CTRL	0x30
#define SDIO_CLK_SOURCE		0x34
#define SDIO_CLK_EDGES		0x38
/* TRM ch.12 PERI_CLK_CTRL03; hw_ver1 mipi_dsi_ll.h. */
#define DSI_CLK03		0x3c
#define DSI_CFG_EN		BIT(0)
#define DSI_REF_EN		BIT(1)
#define DSI_DPI_SRC		GENMASK(6, 5)
#define DSI_DPI_EN		BIT(7)
#define DSI_DPI_DIV		GENMASK(15, 8)
#define I2C_CLK10		0x40
#define I2C_I2S_CLK11		0x44
#define I2S_CLK12		0x48
#define I2S_CLK13		0x4c
#define I2S_CLK14		0x50
#define I2S_CLK15		0x54
#define I2S_CLK16		0x58
#define I2S_CLK17		0x5c
#define I2S_CLK18		0x60
#define I2S_CLK19		0x64
#define UART_CLK_CTRL(port)	(0x68 + 4 * (port))
/* UARTn_SCLK_DIV_* resides in the word after UARTn_CLK_CTRL (PERI_CLK_CTRL111..115). */
#define UART_CLK_DIV_CTRL(port)	(0x6c + 4 * (port))
#define TWAI_CLK115		0x7c
#define GPSPI_CLK116		0x80
#define GPSPI_CLK117		0x84
#define PARLIO_CLK118		0x88
#define I3C_CLK119		0x8c
#define CAM_CLK120		0x90
#define TIMER_CLK20		0x94
#define TIMER_CLK21		0x98
#define LEDC_CLK22		0x9c
#define ADC_CLK23		0xa0
#define CRYPTO_CLK25		0xa8
#define IOMUX_CLK26		0xac
#define HP_RST0			0xc0
#define HP_RST1			0xc4
#define HP_RST2			0xc8
#define CPU_CLK_STATUS0		0xe0

/* TRM ch.12 §12.5.1 HP_SYS_CLKRST_ROOT_CLK_CTRL0..3 & CPU_CLK_STATUS0 */
#define SOC_CLK_DIV_UPDATE	BIT(4)
#define CPU_DIV_NUM		GENMASK(12, 5)
#define CPU_DIV_N		GENMASK(20, 13)
#define CPU_DIV_D		GENMASK(28, 21)
#define CPU_DIV_NUM_CUR		GENMASK(10, 3)
#define CPU_DIV_N_CUR		GENMASK(18, 11)
#define CPU_DIV_D_CUR		GENMASK(26, 19)
#define MEM_DIV_NUM		GENMASK(7, 0)
#define MEM_DIV_N		GENMASK(15, 8)
#define MEM_DIV_D		GENMASK(23, 16)
#define SYS_DIV_NUM		GENMASK(31, 24)
#define SYS_DIV_N		GENMASK(7, 0)
#define SYS_DIV_D		GENMASK(15, 8)
#define APB_DIV_NUM		GENMASK(23, 16)
#define APB_DIV_N		GENMASK(31, 24)
#define APB_DIV_D		GENMASK(7, 0)

/* TRM ch.12 §12.5.1 HP_SYS_CLKRST_REF_CLK_CTRL0..2 */
#define REF_50M_DIV		GENMASK(7, 0)
#define REF_25M_DIV		GENMASK(15, 8)
#define REF_240M_DIV		GENMASK(23, 16)
#define REF_160M_DIV		GENMASK(31, 24)
#define REF_120M_DIV		GENMASK(7, 0)
#define REF_80M_DIV		GENMASK(15, 8)
#define REF_20M_DIV		GENMASK(23, 16)
#define REF_50M_EN		BIT(27)
#define REF_25M_EN		BIT(28)
#define REF_240M_EN		BIT(30)
#define REF_160M_EN		BIT(0)
#define REF_120M_EN		BIT(2)
#define REF_80M_EN		BIT(4)
#define REF_20M_EN		BIT(8)

/* TRM ch.12 — HP_SYS_CLKRST_SOC_CLK_CTRL0 & PERI_CLK_CTRL00 (Flash & PSRAM) */
#define FLASH_SYS_EN		BIT(30)
#define PSRAM_SYS_EN		BIT(31)
#define FLASH_CLK_SRC		GENMASK(1, 0)
#define FLASH_PLL_EN		BIT(2)
#define FLASH_CORE_EN		BIT(3)
#define FLASH_CORE_DIV		GENMASK(11, 4)
#define PSRAM_CLK_SRC		GENMASK(13, 12)
#define PSRAM_PLL_EN		BIT(14)
#define PSRAM_CORE_EN		BIT(15)
#define PSRAM_CORE_DIV		GENMASK(23, 16)

/* TRM ch.12 — LP_CLKRST_HP_CLK_CTRL_REG (0x50111040) */
#define LP_HP_ROOT_SRC		GENMASK(1, 0)
#define LP_HP_PAD_I2S_MCLK(p)	BIT(12 - (p))
#define LP_HP_PAD_EMAC_TX	BIT(13)
#define LP_HP_PAD_EMAC_RX	BIT(14)
#define LP_HP_PAD_EMAC_TXRX	BIT(15)
#define LP_HP_SOSC_150K_EN	BIT(18)
#define LP_HP_PLL_8M_EN		BIT(19)
#define LP_HP_APLL_EN		BIT(20)
#define LP_HP_FOSC_20M_EN	BIT(24)
#define LP_HP_CPLL_400M_EN	BIT(26)
#define LP_HP_SPLL_480M_EN	BIT(27)
#define LP_HP_MPLL_500M_EN	BIT(28)

/* TRM ch.12 — LP_CLKRST_HP_USB_CLKRST_CTRL0_REG (0x50111044) */
#define USB_DEV_48M_EN		BIT(5)
#define USB_48M_DIV		GENMASK(13, 6)
#define USB_12M_DIV		GENMASK(29, 22)

/* TRM ch.12 Reset and Clock — DMA, PPA, JPEG, LCDCAM, ISP, H264, Crypto */
#define AHB_PDMA_SYS_EN		BIT(3)
#define HP_AHB_PDMA_RESET	BIT(1)
#define AXI_PDMA_SYS_EN		BIT(4)
#define HP_AXI_PDMA_RESET	BIT(2)
#define DMA2D_SYS_EN		BIT(6)
#define HP_DMA2D_RESET		BIT(31)
#define PPA_SYS_EN		BIT(9)
#define HP_PPA_RESET		BIT(0)
#define JPEG_SYS_EN		BIT(8)
#define HP_JPEG_RESET		BIT(30)
#define LCDCAM_APB_EN		BIT(1)	/* SOC_CLK3 (+0x20) */
#define LCD_CLK_SRC		GENMASK(30, 29)
#define LCD_CLK_EN		BIT(31)	/* I2S_CLK19 (+0x64) */
#define CAM_CLK_SRC		GENMASK(28, 27)
#define CAM_CLK_EN		BIT(29)	/* I3C_CLK119 (+0x8c) */
#define ISP_CSI_BUS_EN		BIT(10)	/* SOC_CLK1 (+0x18) */
#define ISP_CLK_EN		BIT(25)	/* CRYPTO_CLK25 (+0xa8) */
#define ISP_CLK_SRC		GENMASK(24, 23)
#define ISP_CLK_PLL240		FIELD_PREP(ISP_CLK_SRC, 1)
#define ISP_CLK_DIV		GENMASK(7, 0) /* IOMUX_CLK26 (+0xac) */
#define H264_SYS_EN		BIT(31)	/* SOC_CLK1 (+0x18) */
#define H264_CLK_SRC		BIT(18)	/* IOMUX_CLK26 (+0xac) */
#define H264_CLK_EN		BIT(19)	/* IOMUX_CLK26 (+0xac) */
#define H264_CLK_DIV		GENMASK(27, 20)
#define HP_ISP_RESET		BIT(29)	/* HP_RST0 (+0xc0) */
#define HP_LCDCAM_RESET		BIT(9)	/* HP_RST2 (+0xc8) */
#define HP_H264_RESET		BIT(24)	/* HP_RST2 (+0xc8) */
#define UHCI_SYS_EN		BIT(17)
#define UHCI_APB_EN		BIT(6)
#define HP_UHCI_RESET		BIT(18)

/* TRM ch.12 — PARLIO gates, muxes, and dividers */
#define PARLIO_SYS_EN		BIT(23)
#define PARLIO_APB_EN		BIT(31)
#define PARLIO_RX_SRC		GENMASK(18, 17)
#define PARLIO_RX_EN		BIT(19)
#define PARLIO_RX_DIV		GENMASK(27, 20)
#define PARLIO_RX_FRAC		GENMASK(15, 0)
#define PARLIO_TX_SRC		GENMASK(17, 16)
#define PARLIO_TX_EN		BIT(18)
#define PARLIO_TX_DIV		GENMASK(26, 19)
#define PARLIO_TX_FRAC		GENMASK(15, 0)
#define PARLIO_PAD_RX_EN	BIT(4)
#define PARLIO_PAD_TX_EN	BIT(3)
#define PARLIO_PAD_SRC		3
#define HP_PARLIO_RESET		BIT(1)
#define HP_PARLIO_RX_RESET	BIT(2)
#define HP_PARLIO_TX_RESET	BIT(3)

/* TRM ch.12 — I3C_MST_CLK_SRC_SEL, DIV_NUM and RST_EN */
#define I3C_MST_APB_EN		BIT(17)
#define I3C_MST_SRC		GENMASK(17, 16)
#define I3C_MST_EN		BIT(18)
#define I3C_MST_DIV		GENMASK(26, 19)
#define HP_I3C_MST_RESET	BIT(19)

/* TRM ch.12 — SDMMC, USB_OTG, USB_DEVICE */
#define SDMMC_SYS_EN		BIT(14)
#define USB_OTG20_SYS_EN	BIT(16)
#define USB_OTG11_SYS_EN	BIT(15)
#define USB_DEVICE_APB_EN	BIT(29)
#define SDIO_HS_MODE		BIT(22)
#define SDIO_LS_SRC		BIT(23)
#define SDIO_LS_EN		BIT(24)
#define SDIO_EDGE_UPDATE	BIT(8)
#define SDIO_EDGE_L		GENMASK(12, 9)
#define SDIO_EDGE_H		GENMASK(16, 13)
#define SDIO_EDGE_N		GENMASK(20, 17)
#define SDIO_SAMPLE_EDGE	GENMASK(26, 25)
#define SDIO_DRIVE_EDGE		GENMASK(24, 23)
#define SDIO_SELF_EDGE		GENMASK(22, 21)
#define SDIO_EDGE_ENABLE	GENMASK(29, 27)
#define SDIO_DEFAULT_DIV	8
#define SDIO_MIN_DIV		2
#define SDIO_MAX_DIV		16
#define LP_SDMMC_RESET		BIT(28)

/* TRM ch.12 & ch.57 EMAC */
#define EMAC_SYS_EN		BIT(13)
#define LP_EMAC_RESET		BIT(30)
#define LP_EMAC_PAD_TX		BIT(13)
#define LP_EMAC_PAD_RX		BIT(14)
#define LP_EMAC_PAD_TXRX	BIT(15)
#define RMII_REF_OUT		BIT(24)
#define RMII_CLK_SRC		GENMASK(26, 25)
#define RMII_CLK_EN		BIT(27)
#define RMII_RX_CLK_SRC		BIT(28)
#define RMII_RX_CLK_EN		BIT(29)
#define RMII_RX_CLK_DIV		GENMASK(7, 0)
#define RMII_TX_CLK_SRC		BIT(8)
#define RMII_TX_CLK_EN		BIT(9)
#define RMII_TX_CLK_DIV		GENMASK(17, 10)
#define EMAC_PTP_CLK_SRC	BIT(18)
#define EMAC_PTP_CLK_EN		BIT(19)
#define EMAC_PHY_INTF		GENMASK(4, 2)
#define EMAC_PHY_RMII		4

/* TRM ch.12 — TWAI<n>, MCPWM<n>, CRYPTO, RMT, ADC, LEDC */
#define TWAI_APB_EN(n)		BIT(24 + (n))
#define TWAI_CLK_SRC(n)		BIT(24 + 2 * (n))
#define TWAI_CLK_EN(n)		BIT(25 + 2 * (n))
#define TWAI_RESET(n)		BIT(26 + (n))

#define MCPWM0_APB_EN		BIT(27)
#define MCPWM1_APB_EN		BIT(28)
#define MCPWM0_SRC		GENMASK(1, 0)
#define MCPWM0_CLK_EN		BIT(2)
#define MCPWM0_DIV		GENMASK(10, 3)
#define MCPWM1_SRC		GENMASK(12, 11)
#define MCPWM1_CLK_EN		BIT(13)
#define MCPWM1_DIV		GENMASK(21, 14)
#define MCPWM0_RESET		BIT(24)
#define MCPWM1_RESET		BIT(25)

#define CRYPTO_SYS_EN		BIT(26)	/* SOC_CLK1 (+0x18) */
#define AES_SHA_CLK_SRC		GENMASK(13, 12)
#define AES_SHA_CLK_ENABLE	(BIT(14) | BIT(20))
#define AES_SHA_RESET		(BIT(14) | GENMASK(20, 16) | BIT(23))
#define RSA_CLK_ENABLE		BIT(18)
#define RSA_RESET		(BIT(14) | BIT(17) | BIT(20) | BIT(21))
#define ECC_CLK_ENABLE		BIT(16)
#define ECC_RESET		(BIT(14) | BIT(20) | BIT(22))
/* TRM ch.12 PERI_CLK_CTRL25.CRYPTO_*_CLK_EN: SEC/ECDSA/KM may be
 * firmware owned too. Never remove their shared SYS clock underneath them.
 */
#define CRYPTO_ANY_EN		GENMASK(22, 14)

#define RMT_SYS_EN		BIT(0)
#define RMT_CLK_SRC		GENMASK(4, 3)
#define RMT_FUNC_EN		BIT(5)
#define RMT_DIV_NUM		GENMASK(13, 6)
#define RMT_DIV_N		GENMASK(21, 14)
#define RMT_DIV_D		GENMASK(29, 22)
#define RMT_DIV_FIELDS		GENMASK(29, 6)
#define RMT_RESET		BIT(23)

#define ADC_APB_EN		BIT(5)
#define ADC_CLK_SRC		GENMASK(31, 30)
#define ADC_CLK_EN		BIT(0)
#define ADC_CLK_DIV		GENMASK(8, 1)
#define ADC_CLK_DIV_NUM		GENMASK(16, 9)
#define ADC_CLK_DIV_DEN		GENMASK(24, 17)
#define ADC_XTAL_DIV		8
#define ADC_RESET		BIT(10)

#define LEDC_APB_EN		BIT(0)
#define LEDC_SRC		GENMASK(1, 0)
#define LEDC_CLK_EN		BIT(2)
#define LEDC_RESET		BIT(29)

/* TRM ch.12 — I2S<n> */
#define I2S_APB_EN(port)	BIT(14 + (port))
#define I2S_APB_RESET(port)	BIT(4 + (port))
#define I2S_PAD_MCLK_EN(port)	BIT(12 - (port))
#define I2S_DIV_MAX		511

struct p4_i2s_field {
	u8 reg;
	u8 shift;
};

struct p4_i2s_div {
	struct p4_i2s_field gate;
	struct p4_i2s_field n;
	struct p4_i2s_field x;
	struct p4_i2s_field y;
	struct p4_i2s_field z;
	struct p4_i2s_field yn1;
};

struct p4_i2s_layout {
	struct p4_i2s_div rx;
	struct p4_i2s_div tx;
	struct p4_i2s_field mclk;
	unsigned int port;
};

static const struct p4_i2s_layout p4_i2s_layouts[] = {
	[0] = {
		.rx = { .gate = { I2C_I2S_CLK11, 24 }, .n = { I2S_CLK12, 0 },
			.x = { I2S_CLK12, 8 }, .y = { I2S_CLK12, 17 },
			.z = { I2S_CLK13, 0 }, .yn1 = { I2S_CLK13, 9 } },
		.tx = { .gate = { I2S_CLK13, 10 }, .n = { I2S_CLK13, 13 },
			.x = { I2S_CLK13, 21 }, .y = { I2S_CLK14, 0 },
			.z = { I2S_CLK14, 9 }, .yn1 = { I2S_CLK14, 18 } },
		.mclk = { I2S_CLK14, 19 },
		.port = 0,
	},
	[1] = {
		.rx = { .gate = { I2S_CLK14, 20 }, .n = { I2S_CLK14, 23 },
			.x = { I2S_CLK15, 0 }, .y = { I2S_CLK15, 9 },
			.z = { I2S_CLK15, 18 }, .yn1 = { I2S_CLK15, 27 } },
		.tx = { .gate = { I2S_CLK15, 28 }, .n = { I2S_CLK16, 0 },
			.x = { I2S_CLK16, 8 }, .y = { I2S_CLK16, 17 },
			.z = { I2S_CLK17, 0 }, .yn1 = { I2S_CLK17, 9 } },
		.mclk = { I2S_CLK17, 10 },
		.port = 1,
	},
	[2] = {
		.rx = { .gate = { I2S_CLK17, 11 }, .n = { I2S_CLK17, 14 },
			.x = { I2S_CLK17, 22 }, .y = { I2S_CLK18, 0 },
			.z = { I2S_CLK18, 9 }, .yn1 = { I2S_CLK18, 18 } },
		.tx = { .gate = { I2S_CLK18, 19 }, .n = { I2S_CLK18, 22 },
			.x = { I2S_CLK19, 0 }, .y = { I2S_CLK19, 9 },
			.z = { I2S_CLK19, 18 }, .yn1 = { I2S_CLK19, 27 } },
		.mclk = { I2S_CLK19, 28 },
		.port = 2,
	},
};

static const struct p4_i2s_layout *p4_i2s_layout(unsigned int id)
{
	switch (id) {
	case ESP32P4_CLK_I2S0:
		return &p4_i2s_layouts[0];
	case ESP32P4_CLK_I2S1:
		return &p4_i2s_layouts[1];
	case ESP32P4_CLK_I2S2:
		return &p4_i2s_layouts[2];
	default:
		return NULL;
	}
}

/* TRM ch.12 — TIMERGRP<n>_T<m>, MWDT<n>, SYSTIMER */
#define GPTIMER0_T0_SRC		GENMASK(23, 22)
#define GPTIMER0_T1_SRC		GENMASK(26, 25)
#define GPTIMER0_SRC		(GPTIMER0_T0_SRC | GPTIMER0_T1_SRC)
#define GPTIMER0_ENABLE		(BIT(24) | BIT(27))
#define GPTIMER1_T0_SRC		GENMASK(21, 20)
#define GPTIMER1_T1_SRC		GENMASK(24, 23)
#define GPTIMER1_SRC		(GPTIMER1_T0_SRC | GPTIMER1_T1_SRC)
#define GPTIMER1_ENABLE		(BIT(22) | BIT(25))
#define TIMG0_APB_EN		BIT(21)
#define TIMG1_APB_EN		BIT(22)
#define MWDT0_SRC		GENMASK(29, 28)
#define MWDT0_EN		BIT(30)
#define MWDT1_SRC		GENMASK(27, 26)
#define MWDT1_EN		BIT(28)
#define SYSTIMER_APB_EN		BIT(23)
#define SYSTIMER_SRC		BIT(29)
#define SYSTIMER_EN		BIT(30)

#define PCNT_APB_EN		BIT(30)
#define PCNT_APB_RESET		BIT(30)

/* TRM ch.12 — I2C0/1 */
#define I2C0_APB_EN		BIT(12)
#define I2C0_CLK_SRC		BIT(0)
#define I2C0_FUNC_EN		BIT(1)
#define I2C0_DIV_NUM		GENMASK(9, 2)
#define I2C0_DIV_N		GENMASK(17, 10)
#define I2C0_DIV_D		GENMASK(25, 18)
#define I2C0_PREDIV		GENMASK(25, 2)
#define I2C0_RST		BIT(22)
#define I2C1_APB_EN		BIT(13)
#define I2C1_XTAL_MASK		BIT(26)
#define I2C1_FUNC_EN		BIT(27)
#define I2C1_DIV_NUM		GENMASK(7, 0)
#define I2C1_DIV_N		GENMASK(15, 8)
#define I2C1_DIV_D		GENMASK(23, 16)
#define I2C1_PREDIV		GENMASK(23, 0)
#define I2C1_RST		BIT(21)

/* TRM ch.12 §12.5.3 LPPERI & LP_CLKRST_LP_CLK_CONF_REG */
#define LP_PERI_CLOCK_EN	0x00
#define LP_PERI_CLOCK_SEL	0x04
#define LP_PERI_RESET_EN	0x08
#define LP_SLOW_CLK_SEL		GENMASK(1, 0)
#define LP_FAST_CLK_SEL		GENMASK(3, 2)
#define LP_PERI_DIV_NUM		GENMASK(9, 4)
#define LP_I2CMST_CLOCK_EN	BIT(27)
#define LP_EFUSE_CLOCK_EN	BIT(19)

/* TRM ch.12 — UART<0..4> */
#define UART_SYS_EN(port)	BIT(18 + (port))
#define UART_APB_EN(port)	BIT(7 + (port))
#define UART_CORE_RST(port)	BIT(8 + (port))
#define UART_APB_RST(port)	BIT(13 + (port))
#define UART_SCLK_DIV		GENMASK(7, 0)
#define UART_SCLK_FRAC_N	GENMASK(15, 8)
#define UART_SCLK_FRAC_D	GENMASK(23, 16)
#define UART_SCLK_FRAC		GENMASK(23, 8)
#define UART_SCLK_SRC		GENMASK(25, 24)
#define UART_SCLK_EN		BIT(26)

/* TRM ch.12 — GPSPI2/3 */
#define GPSPI2_SYS_EN		BIT(0)
#define GPSPI2_APB_EN		BIT(19)
#define GPSPI2_SRC		GENMASK(2, 0)
#define GPSPI2_HS_EN		BIT(3)
#define GPSPI2_HS_DIV		GENMASK(11, 4)
#define GPSPI2_MST_DIV		GENMASK(19, 12)
#define GPSPI2_MST_EN		BIT(20)
#define GPSPI2_RST		BIT(7)
#define GPSPI3_SYS_EN		BIT(1)
#define GPSPI3_APB_EN		BIT(20)
#define GPSPI3_SRC		GENMASK(23, 21)
#define GPSPI3_HS_EN		BIT(24)
#define GPSPI3_HS_DIV		GENMASK(7, 0)
#define GPSPI3_MST_DIV		GENMASK(15, 8)
#define GPSPI3_MST_EN		BIT(16)
#define GPSPI3_RST		BIT(8)

/* TRM ch.12 — IOMUX */
#define IOMUX_APB_EN		BIT(3)
#define IOMUX_CLK_SRC		BIT(8)
#define IOMUX_FUNC_EN		BIT(9)
#define IOMUX_CLK_DIV		GENMASK(17, 10)

/* TRM ch.12 §12.2.3: RC rates vary with trim and silicon. No frequency
 * counter result is retained by firmware. Use IDF SOC_CLK_*_FREQ_APPROX.
 */
#define RC_FAST_FREQ_HZ		17500000UL
#define RC_SLOW_FREQ_HZ		136000UL
#define XTAL32K_FREQ_HZ		32768UL
#define LP_PLL_FREQ_HZ		8000000UL

struct p4_cc {
	struct device *dev;
	unsigned long cpll_rate, mpll_rate, apll_rate;
	u32 revision;
	DECLARE_BITMAP(active, ESP32P4_CLK_NR);
	void __iomem *base;
	void __iomem *lp_reset;
	void __iomem *lp_hp_clk;
	void __iomem *lp_usb_ctrl0;
	void __iomem *lp_fast_clksel;
	void __iomem *emac_ctrl;
	struct regmap *lpperi;
	spinlock_t lock;
	struct reset_controller_dev reset;
	unsigned int sdmmc_div;
	struct clk_hw *hws[ESP32P4_CLK_NR];
	struct clk_hw *xtal_hw;
	struct clk_hw *rmii_ref_hw;
	struct clk_hw *parlio_rx_hw;
};

struct p4_clk {
	struct clk_hw hw;
	struct p4_cc *cc;
	unsigned int id;
};

static struct p4_clk *to_p4_clk(struct clk_hw *hw)
{
	return container_of(hw, struct p4_clk, hw);
}

static void p4_update(struct p4_cc *cc, u32 reg, u32 mask, u32 val)
{
	writel((readl(cc->base + reg) & ~mask) | val, cc->base + reg);
}

static void p4_update_external(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* Compute parent / (1 + div_num + num/den), or parent / (1 + div_num) when den == 0. */
static unsigned long p4_frac_div_rate(unsigned long parent, u32 div_num,
				      u32 num, u32 den)
{
	if (!den)
		return parent / (div_num + 1);
	return DIV_ROUND_CLOSEST_ULL((u64)parent * den,
				     (u64)(div_num + 1) * den + num);
}

static u32 p4_frac_field_rate(struct p4_cc *cc, unsigned long parent,
			      u32 reg, u32 m_div, u32 m_num, u32 m_den)
{
	u32 val = readl(cc->base + reg);
	u32 div = (val & m_div) >> __ffs(m_div);
	u32 num = (val & m_num) >> __ffs(m_num);
	u32 den = (val & m_den) >> __ffs(m_den);

	return p4_frac_div_rate(parent, div, num, den);
}

static void p4_i2s_write(struct p4_cc *cc, struct p4_i2s_field field,
			 u32 mask, u32 val)
{
	p4_update(cc, field.reg, mask << field.shift, val << field.shift);
}

static u32 p4_i2s_read(struct p4_cc *cc, struct p4_i2s_field field, u32 mask)
{
	return (readl(cc->base + field.reg) >> field.shift) & mask;
}

static void p4_i2s_gate(struct p4_cc *cc, const struct p4_i2s_layout *layout,
			bool enable)
{
	u32 gate = I2S_APB_EN(layout->port);
	u32 pad = I2S_PAD_MCLK_EN(layout->port);

	if (enable)
		p4_update(cc, SOC_CLK2, gate, gate);

	p4_i2s_write(cc, layout->rx.gate, 1, enable);
	p4_i2s_write(cc, layout->tx.gate, 1, enable);

	/* TRM ch.12 — I2S<n>_MST_CLK_SEL and LP_CLKRST_HP_CLK_CTRL pad gate. */
	if (enable)
		p4_i2s_write(cc, layout->mclk, 1, 1);
	if (cc->lp_hp_clk)
		p4_update_external(cc->lp_hp_clk, pad, enable ? pad : 0);
	if (!enable)
		p4_update(cc, SOC_CLK2, gate, 0);
}

static void p4_lp_pulse_reset(struct p4_cc *cc, u32 mask)
{
	p4_update_external(cc->lp_reset, mask, mask);
	readl(cc->lp_reset);
	p4_update_external(cc->lp_reset, mask, 0);
}

static int p4_uart_port(unsigned int id)
{
	if (id == ESP32P4_CLK_UART0)
		return 0;
	if (id >= ESP32P4_CLK_UART1 && id <= ESP32P4_CLK_UART4)
		return 1 + (id - ESP32P4_CLK_UART1);
	return -EINVAL;
}

/*
 * Standard 2/3-source peripheral mux descriptor (most HP peripherals).
 * hw_sel[i] maps parent index i to hardware register field value.
 */
struct p4_mux_desc {
	u16 reg;
	u32 mask;
	u8 num_hw;
	u8 hw_vals[5];
};

static const struct p4_mux_desc *p4_get_mux_desc(unsigned int id)
{
	static const struct p4_mux_desc i2c0_m = { I2C_CLK10, I2C0_CLK_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc i2c1_m = { I2C_CLK10, I2C1_XTAL_MASK, 2, { 0, 1 } };
	static const struct p4_mux_desc spi2_m = { GPSPI_CLK116, GPSPI2_SRC, 5, { 0, 1, 2, 3, 4 } };
	static const struct p4_mux_desc spi3_m = { GPSPI_CLK116, GPSPI3_SRC, 5, { 0, 1, 2, 3, 4 } };
	static const struct p4_mux_desc iomux_m = { IOMUX_CLK26, IOMUX_CLK_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc sdmmc_m = { SDIO_CLK_SOURCE, SDIO_LS_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc ptp_m = { SDIO_CLK_SOURCE, EMAC_PTP_CLK_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc mwdt0_m = { TIMER_CLK20, MWDT0_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc mwdt1_m = { TIMER_CLK21, MWDT1_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc timg0_m = { TIMER_CLK20, GPTIMER0_T0_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc timg1_m = { TIMER_CLK21, GPTIMER1_T0_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc ledc_m = { LEDC_CLK22, LEDC_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc mcpwm0_m = { TIMER_CLK20, MCPWM0_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc mcpwm1_m = { TIMER_CLK20, MCPWM1_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc rmt_m = { LEDC_CLK22, RMT_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc crypto_m = { CRYPTO_CLK25, AES_SHA_CLK_SRC, 4, { 0, 1, 2, 3 } };
	static const struct p4_mux_desc twai0_m = { TWAI_CLK115, TWAI_CLK_SRC(0), 2, { 0, 1 } };
	static const struct p4_mux_desc twai1_m = { TWAI_CLK115, TWAI_CLK_SRC(1), 2, { 0, 1 } };
	static const struct p4_mux_desc twai2_m = { TWAI_CLK115, TWAI_CLK_SRC(2), 2, { 0, 1 } };
	static const struct p4_mux_desc adc_m = { LEDC_CLK22, ADC_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc i3c_m = { I3C_CLK119, I3C_MST_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc parlio_tx_m = { PARLIO_CLK118, PARLIO_TX_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc lcd_m = { I2S_CLK19, LCD_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc cam_m = { I3C_CLK119, CAM_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc isp_m = { CRYPTO_CLK25, ISP_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc h264_m = { IOMUX_CLK26, H264_CLK_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc dsi_phy_m = { SDIO_CLK_EDGES, GENMASK(31, 30), 3, { 0, 1, 2 } };
	static const struct p4_mux_desc dsi_m = { DSI_CLK03, DSI_DPI_SRC, 4, { 0, 1, 2, 3 } };
	static const struct p4_mux_desc syst_m = { TIMER_CLK21, SYSTIMER_SRC, 2, { 0, 1 } };
	static const struct p4_mux_desc flash_m = { EMAC_RMII_CLK_CTRL, FLASH_CLK_SRC, 3, { 0, 1, 2 } };
	static const struct p4_mux_desc psram_m = { EMAC_RMII_CLK_CTRL, PSRAM_CLK_SRC, 4, { 0, 1, 2, 3 } };

	switch (id) {
	case ESP32P4_CLK_I2C0: return &i2c0_m;
	case ESP32P4_CLK_I2C1: return &i2c1_m;
	case ESP32P4_CLK_GPSPI2: return &spi2_m;
	case ESP32P4_CLK_GPSPI3: return &spi3_m;
	case ESP32P4_CLK_IOMUX: return &iomux_m;
	case ESP32P4_CLK_SDMMC: return &sdmmc_m;
	case ESP32P4_CLK_EMAC_PTP: return &ptp_m;
	case ESP32P4_CLK_MWDT0: return &mwdt0_m;
	case ESP32P4_CLK_MWDT1: return &mwdt1_m;
	case ESP32P4_CLK_GPTIMER0: return &timg0_m;
	case ESP32P4_CLK_GPTIMER1: return &timg1_m;
	case ESP32P4_CLK_LEDC: return &ledc_m;
	case ESP32P4_CLK_MCPWM0: return &mcpwm0_m;
	case ESP32P4_CLK_MCPWM1: return &mcpwm1_m;
	case ESP32P4_CLK_RMT: return &rmt_m;
	case ESP32P4_CLK_AES_SHA:
	case ESP32P4_CLK_RSA:
	case ESP32P4_CLK_ECC: return &crypto_m;
	case ESP32P4_CLK_TWAI0: return &twai0_m;
	case ESP32P4_CLK_TWAI1: return &twai1_m;
	case ESP32P4_CLK_TWAI2: return &twai2_m;
	case ESP32P4_CLK_ADC: return &adc_m;
	case ESP32P4_CLK_I3C: return &i3c_m;
	case ESP32P4_CLK_PARLIO_TX: return &parlio_tx_m;
	case ESP32P4_CLK_LCD: return &lcd_m;
	case ESP32P4_CLK_CAM: return &cam_m;
	case ESP32P4_CLK_ISP: return &isp_m;
	case ESP32P4_CLK_H264: return &h264_m;
	case ESP32P4_CLK_DSI_PHY: return &dsi_phy_m;
	case ESP32P4_CLK_DSI_DPI: return &dsi_m;
	case ESP32P4_CLK_SYSTIMER: return &syst_m;
	case ESP32P4_CLK_FLASH: return &flash_m;
	case ESP32P4_CLK_PSRAM: return &psram_m;
	default: return NULL;
	}
}

static u8 p4_mux_get_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_mux_desc *d = p4_get_mux_desc(clk->id);
	u32 val, hw_sel;
	u8 i;

	if (!d)
		return 0;

	val = readl(clk->cc->base + d->reg);
	hw_sel = (val & d->mask) >> __ffs(d->mask);
	for (i = 0; i < d->num_hw; i++) {
		if (d->hw_vals[i] == hw_sel)
			return i;
	}
	dev_err_ratelimited(clk->cc->dev, "clock %u has invalid mux value %u\n",
			    clk->id, hw_sel);
	return d->num_hw;
}

static int p4_mux_set_parent(struct clk_hw *hw, u8 index)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_mux_desc *d = p4_get_mux_desc(clk->id);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	u32 shift, val;

	if (!d || index >= d->num_hw)
		return -EINVAL;

	shift = __ffs(d->mask);
	val = d->hw_vals[index] << shift;

	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, d->reg, d->mask, val);
	if (clk->id == ESP32P4_CLK_GPTIMER0)
		p4_update(cc, TIMER_CLK20, GPTIMER0_T1_SRC,
			  d->hw_vals[index] << __ffs(GPTIMER0_T1_SRC));
	else if (clk->id == ESP32P4_CLK_GPTIMER1)
		p4_update(cc, TIMER_CLK21, GPTIMER1_T1_SRC,
			  d->hw_vals[index] << __ffs(GPTIMER1_T1_SRC));
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

/*
 * TRM ch.12 Reset and Clock — SOC_CLK_CTRL1/2/3 and PERI_CLK_CTRL*.
 * A composite owns its bus and functional gates. Report any ungated branch
 * so disable_unused also cleans up a bus-only firmware configuration.
 * Shared TIMG/crypto/LCDCAM buses stay on while a sibling uses them.
 */
static int p4_clk_is_enabled(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 val;
	int port;

	if (clk->id == ESP32P4_CLK_LP_EFUSE || clk->id == ESP32P4_CLK_ANA_I2C) {
		if (!cc->lpperi)
			return -ENODEV;
		port = regmap_read(cc->lpperi, LP_PERI_CLOCK_EN, &val);
		if (port)
			return port;
		switch (clk->id) {
		case ESP32P4_CLK_LP_EFUSE: return !!(val & LP_EFUSE_CLOCK_EN);
		case ESP32P4_CLK_ANA_I2C:  return !!(val & LP_I2CMST_CLOCK_EN);
		}
	}

	port = p4_uart_port(clk->id);
	if (port >= 0)
		return !!(readl(cc->base + SOC_CLK1) & UART_SYS_EN(port)) ||
		       !!(readl(cc->base + SOC_CLK2) & UART_APB_EN(port)) ||
		       !!(readl(cc->base + UART_CLK_CTRL(port)) & UART_SCLK_EN);

	switch (clk->id) {
	case ESP32P4_CLK_DSI_BUS:
		return !!(readl(cc->base + SOC_CLK1) & BIT(12));
	case ESP32P4_CLK_VDMA:
		return !!(readl(cc->base + SOC_CLK1) & BIT(5)) ||
		       !!(readl(cc->base + SOC_CLK0) & BIT(13));
	case ESP32P4_CLK_DSI_PHY:
		return !!(readl(cc->base + DSI_CLK03) & (DSI_CFG_EN | DSI_REF_EN));
	case ESP32P4_CLK_DSI_DPI:
		return !!(readl(cc->base + DSI_CLK03) & DSI_DPI_EN);
	case ESP32P4_CLK_I2C0:
		return !!(readl(cc->base + SOC_CLK2) & I2C0_APB_EN) ||
		       !!(readl(cc->base + I2C_CLK10) & I2C0_FUNC_EN);
	case ESP32P4_CLK_I2C1:
		return !!(readl(cc->base + SOC_CLK2) & I2C1_APB_EN) ||
		       !!(readl(cc->base + I2C_CLK10) & I2C1_FUNC_EN);
	case ESP32P4_CLK_GPSPI2:
		return !!(readl(cc->base + SOC_CLK1) & GPSPI2_SYS_EN) ||
		       !!(readl(cc->base + SOC_CLK2) & GPSPI2_APB_EN) ||
		       !!(readl(cc->base + GPSPI_CLK116) & (GPSPI2_HS_EN | GPSPI2_MST_EN));
	case ESP32P4_CLK_GPSPI3:
		return !!(readl(cc->base + SOC_CLK1) & GPSPI3_SYS_EN) ||
		       !!(readl(cc->base + SOC_CLK2) & GPSPI3_APB_EN) ||
		       !!(readl(cc->base + GPSPI_CLK116) & GPSPI3_HS_EN) ||
		       !!(readl(cc->base + GPSPI_CLK117) & GPSPI3_MST_EN);
	case ESP32P4_CLK_IOMUX:
		return !!(readl(cc->base + SOC_CLK3) & IOMUX_APB_EN) ||
		       !!(readl(cc->base + IOMUX_CLK26) & IOMUX_FUNC_EN);
	case ESP32P4_CLK_SDMMC:
		return !!(readl(cc->base + SOC_CLK1) & SDMMC_SYS_EN) ||
		       !!(readl(cc->base + SDIO_CLK_SOURCE) & SDIO_LS_EN);
	case ESP32P4_CLK_USBHS:
		return !!(readl(cc->base + SOC_CLK1) & USB_OTG20_SYS_EN);
	case ESP32P4_CLK_USBFS:
		return !!(readl(cc->base + SOC_CLK1) & USB_OTG11_SYS_EN);
	case ESP32P4_CLK_USB_DEVICE:
		return !!(readl(cc->base + SOC_CLK2) & USB_DEVICE_APB_EN) ||
		       (cc->lp_usb_ctrl0 && !!(readl(cc->lp_usb_ctrl0) & USB_DEV_48M_EN));
	case ESP32P4_CLK_EMAC:
		return !!(readl(cc->base + SOC_CLK1) & EMAC_SYS_EN);
	case ESP32P4_CLK_EMAC_RMII:
		return !!(readl(cc->base + EMAC_RMII_CLK_CTRL) & (RMII_CLK_EN | RMII_RX_CLK_EN)) ||
		       !!(readl(cc->base + SDIO_CLK_SOURCE) & RMII_TX_CLK_EN);
	case ESP32P4_CLK_EMAC_PTP:
		return !!(readl(cc->base + SDIO_CLK_SOURCE) & EMAC_PTP_CLK_EN);
	case ESP32P4_CLK_DMA2D:
		return !!(readl(cc->base + SOC_CLK1) & DMA2D_SYS_EN);
	case ESP32P4_CLK_AXI_GDMA:
		return !!(readl(cc->base + SOC_CLK1) & AXI_PDMA_SYS_EN);
	case ESP32P4_CLK_AHB_GDMA:
		return !!(readl(cc->base + SOC_CLK1) & AHB_PDMA_SYS_EN);
	case ESP32P4_CLK_MCPWM0:
		return !!(readl(cc->base + SOC_CLK2) & MCPWM0_APB_EN) ||
		       !!(readl(cc->base + TIMER_CLK20) & MCPWM0_CLK_EN);
	case ESP32P4_CLK_MCPWM1:
		return !!(readl(cc->base + SOC_CLK2) & MCPWM1_APB_EN) ||
		       !!(readl(cc->base + TIMER_CLK20) & MCPWM1_CLK_EN);
	case ESP32P4_CLK_RMT:
		return !!(readl(cc->base + SOC_CLK2) & RMT_SYS_EN) ||
		       !!(readl(cc->base + LEDC_CLK22) & RMT_FUNC_EN);
	case ESP32P4_CLK_AES_SHA:
		return !!(readl(cc->base + CRYPTO_CLK25) & AES_SHA_CLK_ENABLE);
	case ESP32P4_CLK_RSA:
		return !!(readl(cc->base + CRYPTO_CLK25) & RSA_CLK_ENABLE);
	case ESP32P4_CLK_ECC:
		return !!(readl(cc->base + CRYPTO_CLK25) & ECC_CLK_ENABLE);
	case ESP32P4_CLK_GPTIMER0:
		return !!(readl(cc->base + TIMER_CLK20) & GPTIMER0_ENABLE);
	case ESP32P4_CLK_GPTIMER1:
		return !!(readl(cc->base + TIMER_CLK21) & GPTIMER1_ENABLE);
	case ESP32P4_CLK_MWDT0:
		return !!(readl(cc->base + TIMER_CLK20) & MWDT0_EN);
	case ESP32P4_CLK_MWDT1:
		return !!(readl(cc->base + TIMER_CLK21) & MWDT1_EN);
	case ESP32P4_CLK_SYSTIMER:
		return !!(readl(cc->base + SOC_CLK2) & SYSTIMER_APB_EN) &&
		       !!(readl(cc->base + TIMER_CLK21) & SYSTIMER_EN);
	case ESP32P4_CLK_TWAI0 ... ESP32P4_CLK_TWAI2: {
		unsigned int n = clk->id - ESP32P4_CLK_TWAI0;

		return !!(readl(cc->base + SOC_CLK2) & TWAI_APB_EN(n)) ||
		       !!(readl(cc->base + TWAI_CLK115) & TWAI_CLK_EN(n));
	}
	case ESP32P4_CLK_LEDC:
		return !!(readl(cc->base + SOC_CLK3) & LEDC_APB_EN) ||
		       !!(readl(cc->base + LEDC_CLK22) & LEDC_CLK_EN);
	case ESP32P4_CLK_PCNT:
		return !!(readl(cc->base + SOC_CLK2) & PCNT_APB_EN);
	case ESP32P4_CLK_I2S0:
	case ESP32P4_CLK_I2S1:
	case ESP32P4_CLK_I2S2: {
		const struct p4_i2s_layout *l = p4_i2s_layout(clk->id);

		return !!(readl(cc->base + SOC_CLK2) & I2S_APB_EN(l->port)) ||
		       p4_i2s_read(cc, l->rx.gate, 1) ||
		       p4_i2s_read(cc, l->tx.gate, 1);
	}
	case ESP32P4_CLK_UHCI:
		return !!(readl(cc->base + SOC_CLK1) & UHCI_SYS_EN) ||
		       !!(readl(cc->base + SOC_CLK2) & UHCI_APB_EN);
	case ESP32P4_CLK_PARLIO_BUS:
		return !!(readl(cc->base + SOC_CLK1) & PARLIO_SYS_EN) ||
		       !!(readl(cc->base + SOC_CLK2) & PARLIO_APB_EN);
	case ESP32P4_CLK_PARLIO_RX:
		return !!(readl(cc->base + GPSPI_CLK117) & PARLIO_RX_EN);
	case ESP32P4_CLK_PARLIO_TX:
		return !!(readl(cc->base + PARLIO_CLK118) & PARLIO_TX_EN);
	case ESP32P4_CLK_I3C:
		return !!(readl(cc->base + SOC_CLK2) & I3C_MST_APB_EN) ||
		       !!(readl(cc->base + I3C_CLK119) & I3C_MST_EN);
	case ESP32P4_CLK_JPEG:
		return !!(readl(cc->base + SOC_CLK1) & JPEG_SYS_EN);
	case ESP32P4_CLK_LCDCAM:
		return !!(readl(cc->base + SOC_CLK3) & LCDCAM_APB_EN);
	case ESP32P4_CLK_LCD:
		return !!(readl(cc->base + I2S_CLK19) & LCD_CLK_EN);
	case ESP32P4_CLK_CAM:
		return !!(readl(cc->base + I3C_CLK119) & CAM_CLK_EN);
	case ESP32P4_CLK_ISP:
		return !!(readl(cc->base + SOC_CLK1) & ISP_CSI_BUS_EN) ||
		       !!(readl(cc->base + CRYPTO_CLK25) & ISP_CLK_EN);
	case ESP32P4_CLK_H264:
		return !!(readl(cc->base + SOC_CLK1) & H264_SYS_EN) ||
		       !!(readl(cc->base + IOMUX_CLK26) & H264_CLK_EN);
	case ESP32P4_CLK_PPA:
		return !!(readl(cc->base + SOC_CLK1) & PPA_SYS_EN);
	case ESP32P4_CLK_ADC:
		return !!(readl(cc->base + SOC_CLK2) & ADC_APB_EN) ||
		       !!(readl(cc->base + ADC_CLK23) & ADC_CLK_EN);
	case ESP32P4_CLK_FLASH:
		return !!(readl(cc->base + SOC_CLK0) & FLASH_SYS_EN) &&
		       (readl(cc->base + EMAC_RMII_CLK_CTRL) & (FLASH_PLL_EN | FLASH_CORE_EN));
	case ESP32P4_CLK_PSRAM:
		return !!(readl(cc->base + SOC_CLK0) & PSRAM_SYS_EN) &&
		       (readl(cc->base + EMAC_RMII_CLK_CTRL) & (PSRAM_PLL_EN | PSRAM_CORE_EN));
	default:
		return 1;
	}
}

/*
 * TRM ch.12 HP_SYS_CLKRST_PERI_CLK_CTRL01/02 (SDIO_CLK_SOURCE/EDGES) and
 * IDF sdmmc_ll_set_clock_div()/sdmmc_ll_init_phase_delay(): the LS divider
 * edges and the din/dout/self clock enables are programmed together and
 * latched with the CFG_UPDATE pulse.  EDGE_H is half the period, so div
 * must be even.
 */
static void p4_sdmmc_program_edges(struct p4_cc *cc, unsigned int div)
{
	p4_update(cc, SDIO_CLK_EDGES, SDIO_EDGE_L | SDIO_EDGE_H | SDIO_EDGE_N |
		  SDIO_EDGE_ENABLE | SDIO_SAMPLE_EDGE | SDIO_DRIVE_EDGE |
		  SDIO_SELF_EDGE,
		  FIELD_PREP(SDIO_EDGE_L, div - 1) |
		  FIELD_PREP(SDIO_EDGE_H, div / 2 - 1) |
		  FIELD_PREP(SDIO_EDGE_N, div - 1) |
		  FIELD_PREP(SDIO_DRIVE_EDGE, 1) | SDIO_EDGE_ENABLE);
	p4_update(cc, SDIO_CLK_EDGES, SDIO_EDGE_UPDATE, SDIO_EDGE_UPDATE);
	p4_update(cc, SDIO_CLK_EDGES, SDIO_EDGE_UPDATE, 0);
}

static int p4_clk_enable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	int port, ret;

	/* TRM ch.12 §12.5.3 LPPERI clocks */
	switch (clk->id) {
	case ESP32P4_CLK_LP_EFUSE:
		return regmap_set_bits(cc->lpperi, LP_PERI_CLOCK_EN, LP_EFUSE_CLOCK_EN);
	case ESP32P4_CLK_ANA_I2C:
		return regmap_set_bits(cc->lpperi, LP_PERI_CLOCK_EN, LP_I2CMST_CLOCK_EN);
	}

	spin_lock_irqsave(&cc->lock, flags);
	__set_bit(clk->id, cc->active);
	port = p4_uart_port(clk->id);
	if (port >= 0) {
		p4_update(cc, SOC_CLK1, UART_SYS_EN(port), UART_SYS_EN(port));
		p4_update(cc, SOC_CLK2, UART_APB_EN(port), UART_APB_EN(port));
		p4_update(cc, UART_CLK_CTRL(port), UART_SCLK_EN, UART_SCLK_EN);
		spin_unlock_irqrestore(&cc->lock, flags);
		return 0;
	}

	switch (clk->id) {
	case ESP32P4_CLK_DSI_BUS:
		p4_update(cc, SOC_CLK1, BIT(12), BIT(12));
		break;
	case ESP32P4_CLK_VDMA:
		p4_update(cc, SOC_CLK0, BIT(13), BIT(13));
		p4_update(cc, SOC_CLK1, BIT(5), BIT(5));
		break;
	case ESP32P4_CLK_DSI_PHY:
		p4_update(cc, DSI_CLK03, DSI_CFG_EN | DSI_REF_EN, DSI_CFG_EN | DSI_REF_EN);
		break;
	case ESP32P4_CLK_DSI_DPI:
		p4_update(cc, DSI_CLK03, DSI_DPI_EN, DSI_DPI_EN);
		break;
	case ESP32P4_CLK_I2C0:
		p4_update(cc, SOC_CLK2, I2C0_APB_EN, I2C0_APB_EN);
		p4_update(cc, I2C_CLK10, I2C0_FUNC_EN, I2C0_FUNC_EN);
		break;
	case ESP32P4_CLK_I2C1:
		p4_update(cc, SOC_CLK2, I2C1_APB_EN, I2C1_APB_EN);
		p4_update(cc, I2C_CLK10, I2C1_FUNC_EN, I2C1_FUNC_EN);
		break;
	case ESP32P4_CLK_GPSPI2:
		p4_update(cc, SOC_CLK1, GPSPI2_SYS_EN, GPSPI2_SYS_EN);
		p4_update(cc, SOC_CLK2, GPSPI2_APB_EN, GPSPI2_APB_EN);
		p4_update(cc, GPSPI_CLK116, GPSPI2_HS_EN | GPSPI2_MST_EN, 0);
		/* Keep HS /1, MST /2 (20 MHz on 40 MHz XTAL) for SPI master transfers. */
		p4_update(cc, GPSPI_CLK116, GPSPI2_HS_DIV | GPSPI2_MST_DIV |
			  GPSPI2_HS_EN | GPSPI2_MST_EN,
			  FIELD_PREP(GPSPI2_MST_DIV, 1) | GPSPI2_HS_EN | GPSPI2_MST_EN);
		break;
	case ESP32P4_CLK_GPSPI3:
		p4_update(cc, SOC_CLK1, GPSPI3_SYS_EN, GPSPI3_SYS_EN);
		p4_update(cc, SOC_CLK2, GPSPI3_APB_EN, GPSPI3_APB_EN);
		p4_update(cc, GPSPI_CLK116, GPSPI3_HS_EN, 0);
		p4_update(cc, GPSPI_CLK117, GPSPI3_MST_EN, 0);
		p4_update(cc, GPSPI_CLK117, GPSPI3_HS_DIV | GPSPI3_MST_DIV,
			  FIELD_PREP(GPSPI3_MST_DIV, 1));
		p4_update(cc, GPSPI_CLK116, GPSPI3_HS_EN, GPSPI3_HS_EN);
		p4_update(cc, GPSPI_CLK117, GPSPI3_MST_EN, GPSPI3_MST_EN);
		break;
	case ESP32P4_CLK_EMAC:
		p4_update(cc, SOC_CLK1, EMAC_SYS_EN, EMAC_SYS_EN);
		p4_lp_pulse_reset(cc, LP_EMAC_RESET);
		break;
	case ESP32P4_CLK_EMAC_RMII:
		p4_update_external(cc->emac_ctrl, EMAC_PHY_INTF,
				   FIELD_PREP(EMAC_PHY_INTF, EMAC_PHY_RMII));
		p4_update(cc, EMAC_RMII_CLK_CTRL, RMII_REF_OUT | RMII_CLK_SRC |
			  RMII_RX_CLK_SRC | RMII_CLK_EN | RMII_RX_CLK_EN,
			  RMII_CLK_EN | RMII_RX_CLK_EN);
		p4_update(cc, SDIO_CLK_SOURCE, RMII_TX_CLK_SRC | RMII_TX_CLK_EN,
			  RMII_TX_CLK_EN);
		p4_update_external(cc->lp_hp_clk, LP_EMAC_PAD_TX | LP_EMAC_PAD_RX |
				   LP_EMAC_PAD_TXRX, LP_EMAC_PAD_TXRX);
		break;
	case ESP32P4_CLK_EMAC_PTP:
		p4_update(cc, SDIO_CLK_SOURCE, EMAC_PTP_CLK_EN, EMAC_PTP_CLK_EN);
		break;
	case ESP32P4_CLK_DMA2D:
		p4_update(cc, SOC_CLK1, DMA2D_SYS_EN, DMA2D_SYS_EN);
		break;
	case ESP32P4_CLK_AXI_GDMA:
		p4_update(cc, SOC_CLK1, AXI_PDMA_SYS_EN, AXI_PDMA_SYS_EN);
		break;
	case ESP32P4_CLK_AHB_GDMA:
		p4_update(cc, SOC_CLK1, AHB_PDMA_SYS_EN, AHB_PDMA_SYS_EN);
		break;
	case ESP32P4_CLK_MCPWM0:
		p4_update(cc, SOC_CLK2, MCPWM0_APB_EN, MCPWM0_APB_EN);
		p4_update(cc, TIMER_CLK20, MCPWM0_CLK_EN, MCPWM0_CLK_EN);
		break;
	case ESP32P4_CLK_MCPWM1:
		p4_update(cc, SOC_CLK2, MCPWM1_APB_EN, MCPWM1_APB_EN);
		p4_update(cc, TIMER_CLK20, MCPWM1_CLK_EN, MCPWM1_CLK_EN);
		break;
	case ESP32P4_CLK_RMT:
		p4_update(cc, SOC_CLK2, RMT_SYS_EN, RMT_SYS_EN);
		p4_update(cc, LEDC_CLK22, RMT_FUNC_EN, RMT_FUNC_EN);
		break;
	case ESP32P4_CLK_AES_SHA:
		p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, CRYPTO_SYS_EN);
		p4_update(cc, CRYPTO_CLK25, AES_SHA_CLK_ENABLE, AES_SHA_CLK_ENABLE);
		p4_update(cc, HP_RST2, AES_SHA_RESET, 0);
		break;
	case ESP32P4_CLK_RSA:
		p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, CRYPTO_SYS_EN);
		p4_update(cc, CRYPTO_CLK25, RSA_CLK_ENABLE, RSA_CLK_ENABLE);
		p4_update(cc, HP_RST2, RSA_RESET, 0);
		break;
	case ESP32P4_CLK_ECC:
		p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, CRYPTO_SYS_EN);
		p4_update(cc, CRYPTO_CLK25, ECC_CLK_ENABLE, ECC_CLK_ENABLE);
		p4_update(cc, HP_RST2, ECC_RESET, 0);
		break;
	case ESP32P4_CLK_GPTIMER0:
		p4_update(cc, SOC_CLK2, TIMG0_APB_EN, TIMG0_APB_EN);
		p4_update(cc, TIMER_CLK20, GPTIMER0_ENABLE, GPTIMER0_ENABLE);
		break;
	case ESP32P4_CLK_GPTIMER1:
		p4_update(cc, SOC_CLK2, TIMG1_APB_EN, TIMG1_APB_EN);
		p4_update(cc, TIMER_CLK21, GPTIMER1_ENABLE, GPTIMER1_ENABLE);
		break;
	case ESP32P4_CLK_TWAI0 ... ESP32P4_CLK_TWAI2: {
		unsigned int n = clk->id - ESP32P4_CLK_TWAI0;

		p4_update(cc, SOC_CLK2, TWAI_APB_EN(n), TWAI_APB_EN(n));
		p4_update(cc, TWAI_CLK115, TWAI_CLK_EN(n), TWAI_CLK_EN(n));
		break;
	}
	case ESP32P4_CLK_LEDC:
		p4_update(cc, SOC_CLK3, LEDC_APB_EN, LEDC_APB_EN);
		p4_update(cc, LEDC_CLK22, LEDC_CLK_EN, LEDC_CLK_EN);
		break;
	case ESP32P4_CLK_PCNT:
		p4_update(cc, SOC_CLK2, PCNT_APB_EN, PCNT_APB_EN);
		break;
	case ESP32P4_CLK_MWDT0:
		p4_update(cc, SOC_CLK2, TIMG0_APB_EN, TIMG0_APB_EN);
		p4_update(cc, TIMER_CLK20, MWDT0_EN, MWDT0_EN);
		break;
	case ESP32P4_CLK_MWDT1:
		p4_update(cc, SOC_CLK2, TIMG1_APB_EN, TIMG1_APB_EN);
		p4_update(cc, TIMER_CLK21, MWDT1_EN, MWDT1_EN);
		break;
	case ESP32P4_CLK_SYSTIMER:
		p4_update(cc, SOC_CLK2, SYSTIMER_APB_EN, SYSTIMER_APB_EN);
		p4_update(cc, TIMER_CLK21, SYSTIMER_EN, SYSTIMER_EN);
		break;
	case ESP32P4_CLK_I2S0:
	case ESP32P4_CLK_I2S1:
	case ESP32P4_CLK_I2S2:
		p4_i2s_gate(cc, p4_i2s_layout(clk->id), true);
		break;
	case ESP32P4_CLK_UHCI:
		p4_update(cc, SOC_CLK1, UHCI_SYS_EN, UHCI_SYS_EN);
		p4_update(cc, SOC_CLK2, UHCI_APB_EN, UHCI_APB_EN);
		break;
	case ESP32P4_CLK_PARLIO_BUS:
		p4_update(cc, SOC_CLK1, PARLIO_SYS_EN, PARLIO_SYS_EN);
		p4_update(cc, SOC_CLK2, PARLIO_APB_EN, PARLIO_APB_EN);
		break;
	case ESP32P4_CLK_PARLIO_RX:
		p4_update(cc, GPSPI_CLK117, PARLIO_RX_EN, PARLIO_RX_EN);
		break;
	case ESP32P4_CLK_PARLIO_TX:
		p4_update(cc, PARLIO_CLK118, PARLIO_TX_EN, PARLIO_TX_EN);
		break;
	case ESP32P4_CLK_I3C:
		p4_update(cc, SOC_CLK2, I3C_MST_APB_EN, I3C_MST_APB_EN);
		p4_update(cc, I3C_CLK119, I3C_MST_EN, I3C_MST_EN);
		break;
	case ESP32P4_CLK_JPEG:
		p4_update(cc, SOC_CLK1, JPEG_SYS_EN, JPEG_SYS_EN);
		break;
	case ESP32P4_CLK_LCDCAM:
		p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, LCDCAM_APB_EN);
		break;
	case ESP32P4_CLK_LCD:
		p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, LCDCAM_APB_EN);
		p4_update(cc, I2S_CLK19, LCD_CLK_EN, LCD_CLK_EN);
		break;
	case ESP32P4_CLK_CAM:
		p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, LCDCAM_APB_EN);
		p4_update(cc, I3C_CLK119, CAM_CLK_EN, CAM_CLK_EN);
		break;
	case ESP32P4_CLK_ISP:
		p4_update(cc, SOC_CLK1, ISP_CSI_BUS_EN, ISP_CSI_BUS_EN);
		/* Use 80 MHz (240 MHz / 3) unless caller already configured div. */
		if (!FIELD_GET(ISP_CLK_DIV, readl(cc->base + IOMUX_CLK26)))
			p4_update(cc, IOMUX_CLK26, ISP_CLK_DIV,
				  FIELD_PREP(ISP_CLK_DIV, 2));
		p4_update(cc, CRYPTO_CLK25, ISP_CLK_EN, ISP_CLK_EN);
		break;
	case ESP32P4_CLK_H264:
		p4_update(cc, SOC_CLK1, H264_SYS_EN, H264_SYS_EN);
		p4_update(cc, IOMUX_CLK26, H264_CLK_EN, H264_CLK_EN);
		break;
	case ESP32P4_CLK_PPA:
		p4_update(cc, SOC_CLK1, PPA_SYS_EN, PPA_SYS_EN);
		break;
	case ESP32P4_CLK_ADC:
		p4_update(cc, SOC_CLK2, ADC_APB_EN, ADC_APB_EN);
		/* TRM ch.12: SAR digital controller requires <= 5 MHz (XTAL / 8). */
		p4_update(cc, ADC_CLK23,
			  ADC_CLK_DIV | ADC_CLK_DIV_NUM | ADC_CLK_DIV_DEN | ADC_CLK_EN,
			  FIELD_PREP(ADC_CLK_DIV, ADC_XTAL_DIV - 1) | ADC_CLK_EN);
		break;
	case ESP32P4_CLK_USBFS:
		p4_update(cc, SOC_CLK1, USB_OTG11_SYS_EN, USB_OTG11_SYS_EN);
		break;
	case ESP32P4_CLK_USBHS:
		p4_update(cc, SOC_CLK1, USB_OTG20_SYS_EN, USB_OTG20_SYS_EN);
		break;
	case ESP32P4_CLK_USB_DEVICE:
		p4_update(cc, SOC_CLK2, USB_DEVICE_APB_EN, USB_DEVICE_APB_EN);
		if (cc->lp_usb_ctrl0)
			p4_update_external(cc->lp_usb_ctrl0, USB_DEV_48M_EN, USB_DEV_48M_EN);
		break;
	case ESP32P4_CLK_SDMMC: {
		unsigned int div = cc->sdmmc_div;

		p4_update(cc, SOC_CLK1, SDMMC_SYS_EN, SDMMC_SYS_EN);
		p4_lp_pulse_reset(cc, LP_SDMMC_RESET);
		p4_update(cc, SDIO_CLK_SOURCE, SDIO_HS_MODE | SDIO_LS_EN, SDIO_LS_EN);
		p4_sdmmc_program_edges(cc, div);
		break;
	}
	case ESP32P4_CLK_IOMUX:
		p4_update(cc, SOC_CLK3, IOMUX_APB_EN, IOMUX_APB_EN);
		p4_update(cc, IOMUX_CLK26, IOMUX_FUNC_EN, IOMUX_FUNC_EN);
		break;
	case ESP32P4_CLK_FLASH:
		p4_update(cc, SOC_CLK0, FLASH_SYS_EN, FLASH_SYS_EN);
		p4_update(cc, EMAC_RMII_CLK_CTRL, FLASH_PLL_EN | FLASH_CORE_EN,
			  FLASH_PLL_EN | FLASH_CORE_EN);
		break;
	case ESP32P4_CLK_PSRAM:
		p4_update(cc, SOC_CLK0, PSRAM_SYS_EN, PSRAM_SYS_EN);
		p4_update(cc, EMAC_RMII_CLK_CTRL, PSRAM_PLL_EN | PSRAM_CORE_EN,
			  PSRAM_PLL_EN | PSRAM_CORE_EN);
		break;
	}
	spin_unlock_irqrestore(&cc->lock, flags);
	ret = 0;
	return ret;
}

static void p4_clk_disable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	int port, ret;

	switch (clk->id) {
	case ESP32P4_CLK_LP_EFUSE:
		ret = regmap_clear_bits(cc->lpperi, LP_PERI_CLOCK_EN, LP_EFUSE_CLOCK_EN);
		if (ret)
			dev_err(cc->dev, "cannot gate eFuse clock: %d\n", ret);
		return;
	case ESP32P4_CLK_ANA_I2C:
		ret = regmap_clear_bits(cc->lpperi, LP_PERI_CLOCK_EN, LP_I2CMST_CLOCK_EN);
		if (ret)
			dev_err(cc->dev, "cannot gate analog I2C clock: %d\n", ret);
		return;
	}

	spin_lock_irqsave(&cc->lock, flags);
	__clear_bit(clk->id, cc->active);
	port = p4_uart_port(clk->id);
	if (port >= 0) {
		/* TRM ch.12 §12.3.3: gate functional clock before bus clocks. */
		p4_update(cc, UART_CLK_CTRL(port), UART_SCLK_EN, 0);
		p4_update(cc, SOC_CLK2, UART_APB_EN(port), 0);
		p4_update(cc, SOC_CLK1, UART_SYS_EN(port), 0);
		spin_unlock_irqrestore(&cc->lock, flags);
		return;
	}

	switch (clk->id) {
	case ESP32P4_CLK_DSI_BUS:
		p4_update(cc, SOC_CLK1, BIT(12), 0);
		break;
	case ESP32P4_CLK_VDMA:
		p4_update(cc, SOC_CLK1, BIT(5), 0);
		p4_update(cc, SOC_CLK0, BIT(13), 0);
		break;
	case ESP32P4_CLK_DSI_PHY:
		p4_update(cc, DSI_CLK03, DSI_CFG_EN | DSI_REF_EN, 0);
		break;
	case ESP32P4_CLK_DSI_DPI:
		p4_update(cc, DSI_CLK03, DSI_DPI_EN, 0);
		break;
	case ESP32P4_CLK_I2C0:
		p4_update(cc, I2C_CLK10, I2C0_FUNC_EN, 0);
		p4_update(cc, SOC_CLK2, I2C0_APB_EN, 0);
		break;
	case ESP32P4_CLK_I2C1:
		p4_update(cc, I2C_CLK10, I2C1_FUNC_EN, 0);
		p4_update(cc, SOC_CLK2, I2C1_APB_EN, 0);
		break;
	case ESP32P4_CLK_EMAC:
		p4_update(cc, SOC_CLK1, EMAC_SYS_EN, 0);
		break;
	case ESP32P4_CLK_EMAC_RMII:
		p4_update(cc, SDIO_CLK_SOURCE, RMII_TX_CLK_EN, 0);
		p4_update(cc, EMAC_RMII_CLK_CTRL, RMII_CLK_EN | RMII_RX_CLK_EN, 0);
		p4_update_external(cc->lp_hp_clk, LP_EMAC_PAD_TXRX, 0);
		break;
	case ESP32P4_CLK_EMAC_PTP:
		p4_update(cc, SDIO_CLK_SOURCE, EMAC_PTP_CLK_EN, 0);
		break;
	case ESP32P4_CLK_DMA2D:
		p4_update(cc, SOC_CLK1, DMA2D_SYS_EN, 0);
		break;
	case ESP32P4_CLK_AXI_GDMA:
		p4_update(cc, SOC_CLK1, AXI_PDMA_SYS_EN, 0);
		break;
	case ESP32P4_CLK_AHB_GDMA:
		p4_update(cc, SOC_CLK1, AHB_PDMA_SYS_EN, 0);
		break;
	case ESP32P4_CLK_MCPWM0:
		p4_update(cc, TIMER_CLK20, MCPWM0_CLK_EN, 0);
		p4_update(cc, SOC_CLK2, MCPWM0_APB_EN, 0);
		break;
	case ESP32P4_CLK_MCPWM1:
		p4_update(cc, TIMER_CLK20, MCPWM1_CLK_EN, 0);
		p4_update(cc, SOC_CLK2, MCPWM1_APB_EN, 0);
		break;
	case ESP32P4_CLK_RMT:
		p4_update(cc, LEDC_CLK22, RMT_FUNC_EN, 0);
		p4_update(cc, SOC_CLK2, RMT_SYS_EN, 0);
		break;
	case ESP32P4_CLK_AES_SHA:
		p4_update(cc, CRYPTO_CLK25, AES_SHA_CLK_ENABLE, 0);
		if (!(readl(cc->base + CRYPTO_CLK25) & CRYPTO_ANY_EN))
			p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, 0);
		break;
	case ESP32P4_CLK_RSA:
		p4_update(cc, CRYPTO_CLK25, RSA_CLK_ENABLE, 0);
		if (!(readl(cc->base + CRYPTO_CLK25) & CRYPTO_ANY_EN))
			p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, 0);
		break;
	case ESP32P4_CLK_ECC:
		p4_update(cc, CRYPTO_CLK25, ECC_CLK_ENABLE, 0);
		if (!(readl(cc->base + CRYPTO_CLK25) & CRYPTO_ANY_EN))
			p4_update(cc, SOC_CLK1, CRYPTO_SYS_EN, 0);
		break;
	case ESP32P4_CLK_GPTIMER0:
		p4_update(cc, TIMER_CLK20, GPTIMER0_ENABLE, 0);
		if (!(readl(cc->base + TIMER_CLK20) & MWDT0_EN))
			p4_update(cc, SOC_CLK2, TIMG0_APB_EN, 0);
		break;
	case ESP32P4_CLK_MWDT0:
		p4_update(cc, TIMER_CLK20, MWDT0_EN, 0);
		if (!(readl(cc->base + TIMER_CLK20) & GPTIMER0_ENABLE))
			p4_update(cc, SOC_CLK2, TIMG0_APB_EN, 0);
		break;
	case ESP32P4_CLK_GPTIMER1:
		p4_update(cc, TIMER_CLK21, GPTIMER1_ENABLE, 0);
		if (!(readl(cc->base + TIMER_CLK21) & MWDT1_EN))
			p4_update(cc, SOC_CLK2, TIMG1_APB_EN, 0);
		break;
	case ESP32P4_CLK_MWDT1:
		p4_update(cc, TIMER_CLK21, MWDT1_EN, 0);
		if (!(readl(cc->base + TIMER_CLK21) & GPTIMER1_ENABLE))
			p4_update(cc, SOC_CLK2, TIMG1_APB_EN, 0);
		break;
	case ESP32P4_CLK_TWAI0 ... ESP32P4_CLK_TWAI2: {
		unsigned int n = clk->id - ESP32P4_CLK_TWAI0;

		p4_update(cc, TWAI_CLK115, TWAI_CLK_EN(n), 0);
		p4_update(cc, SOC_CLK2, TWAI_APB_EN(n), 0);
		break;
	}
	case ESP32P4_CLK_LEDC:
		p4_update(cc, LEDC_CLK22, LEDC_CLK_EN, 0);
		p4_update(cc, SOC_CLK3, LEDC_APB_EN, 0);
		break;
	case ESP32P4_CLK_PCNT:
		p4_update(cc, SOC_CLK2, PCNT_APB_EN, 0);
		break;
	case ESP32P4_CLK_I2S0:
	case ESP32P4_CLK_I2S1:
	case ESP32P4_CLK_I2S2:
		p4_i2s_gate(cc, p4_i2s_layout(clk->id), false);
		break;
	case ESP32P4_CLK_UHCI:
		p4_update(cc, SOC_CLK2, UHCI_APB_EN, 0);
		p4_update(cc, SOC_CLK1, UHCI_SYS_EN, 0);
		break;
	case ESP32P4_CLK_PARLIO_BUS:
		p4_update(cc, SOC_CLK2, PARLIO_APB_EN, 0);
		p4_update(cc, SOC_CLK1, PARLIO_SYS_EN, 0);
		break;
	case ESP32P4_CLK_PARLIO_RX:
		p4_update(cc, GPSPI_CLK117, PARLIO_RX_EN, 0);
		break;
	case ESP32P4_CLK_PARLIO_TX:
		p4_update(cc, PARLIO_CLK118, PARLIO_TX_EN, 0);
		break;
	case ESP32P4_CLK_I3C:
		p4_update(cc, I3C_CLK119, I3C_MST_EN, 0);
		p4_update(cc, SOC_CLK2, I3C_MST_APB_EN, 0);
		break;
	case ESP32P4_CLK_JPEG:
		p4_update(cc, SOC_CLK1, JPEG_SYS_EN, 0);
		break;
	case ESP32P4_CLK_LCDCAM:
		if (!(readl(cc->base + I2S_CLK19) & LCD_CLK_EN) &&
		    !(readl(cc->base + I3C_CLK119) & CAM_CLK_EN))
			p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, 0);
		break;
	case ESP32P4_CLK_LCD:
		p4_update(cc, I2S_CLK19, LCD_CLK_EN, 0);
		if (!test_bit(ESP32P4_CLK_LCDCAM, cc->active) &&
		    !(readl(cc->base + I3C_CLK119) & CAM_CLK_EN))
			p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, 0);
		break;
	case ESP32P4_CLK_CAM:
		p4_update(cc, I3C_CLK119, CAM_CLK_EN, 0);
		if (!test_bit(ESP32P4_CLK_LCDCAM, cc->active) &&
		    !(readl(cc->base + I2S_CLK19) & LCD_CLK_EN))
			p4_update(cc, SOC_CLK3, LCDCAM_APB_EN, 0);
		break;
	case ESP32P4_CLK_ISP:
		p4_update(cc, CRYPTO_CLK25, ISP_CLK_EN, 0);
		p4_update(cc, SOC_CLK1, ISP_CSI_BUS_EN, 0);
		break;
	case ESP32P4_CLK_H264:
		p4_update(cc, IOMUX_CLK26, H264_CLK_EN, 0);
		p4_update(cc, SOC_CLK1, H264_SYS_EN, 0);
		break;
	case ESP32P4_CLK_PPA:
		p4_update(cc, SOC_CLK1, PPA_SYS_EN, 0);
		break;
	case ESP32P4_CLK_ADC:
		p4_update(cc, ADC_CLK23, ADC_CLK_EN, 0);
		p4_update(cc, SOC_CLK2, ADC_APB_EN, 0);
		break;
	case ESP32P4_CLK_USBFS:
		p4_update(cc, SOC_CLK1, USB_OTG11_SYS_EN, 0);
		break;
	case ESP32P4_CLK_USBHS:
		p4_update(cc, SOC_CLK1, USB_OTG20_SYS_EN, 0);
		break;
	case ESP32P4_CLK_SDMMC:
		p4_update(cc, SDIO_CLK_EDGES, SDIO_EDGE_ENABLE, 0);
		p4_update(cc, SDIO_CLK_SOURCE, SDIO_LS_EN, 0);
		p4_update(cc, SOC_CLK1, SDMMC_SYS_EN, 0);
		break;
	case ESP32P4_CLK_GPSPI3:
		p4_update(cc, GPSPI_CLK117, GPSPI3_MST_EN, 0);
		p4_update(cc, GPSPI_CLK116, GPSPI3_HS_EN, 0);
		p4_update(cc, SOC_CLK2, GPSPI3_APB_EN, 0);
		p4_update(cc, SOC_CLK1, GPSPI3_SYS_EN, 0);
		break;
	case ESP32P4_CLK_GPSPI2:
		p4_update(cc, GPSPI_CLK116, GPSPI2_HS_EN | GPSPI2_MST_EN, 0);
		p4_update(cc, SOC_CLK2, GPSPI2_APB_EN, 0);
		p4_update(cc, SOC_CLK1, GPSPI2_SYS_EN, 0);
		break;
	case ESP32P4_CLK_IOMUX:
		p4_update(cc, IOMUX_CLK26, IOMUX_FUNC_EN, 0);
		p4_update(cc, SOC_CLK3, IOMUX_APB_EN, 0);
		break;
	}
	spin_unlock_irqrestore(&cc->lock, flags);
}

static unsigned long p4_clk_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;

	switch (clk->id) {
	case ESP32P4_CLK_DSI_DPI:
		return parent_rate / (FIELD_GET(DSI_DPI_DIV, readl(cc->base + DSI_CLK03)) + 1);
	case ESP32P4_CLK_I2C0:
		return p4_frac_field_rate(cc, parent_rate, I2C_CLK10,
					  I2C0_DIV_NUM, I2C0_DIV_N, I2C0_DIV_D);
	case ESP32P4_CLK_I2C1:
		return p4_frac_field_rate(cc, parent_rate, I2C_I2S_CLK11,
					  I2C1_DIV_NUM, I2C1_DIV_N, I2C1_DIV_D);
	case ESP32P4_CLK_GPSPI2:
		return parent_rate /
		       (FIELD_GET(GPSPI2_HS_DIV, readl(cc->base + GPSPI_CLK116)) + 1) /
		       (FIELD_GET(GPSPI2_MST_DIV, readl(cc->base + GPSPI_CLK116)) + 1);
	case ESP32P4_CLK_GPSPI3: {
		u32 r = readl(cc->base + GPSPI_CLK117);

		return parent_rate /
		       (FIELD_GET(GPSPI3_HS_DIV, r) + 1) /
		       (FIELD_GET(GPSPI3_MST_DIV, r) + 1);
	}
	case ESP32P4_CLK_ADC:
		return p4_frac_field_rate(cc, parent_rate, ADC_CLK23,
					  ADC_CLK_DIV, ADC_CLK_DIV_NUM, ADC_CLK_DIV_DEN);
	case ESP32P4_CLK_RMT:
		return p4_frac_field_rate(cc, parent_rate, LEDC_CLK22,
					  RMT_DIV_NUM, RMT_DIV_N, RMT_DIV_D);
	case ESP32P4_CLK_MCPWM0:
		return parent_rate / (FIELD_GET(MCPWM0_DIV, readl(cc->base + TIMER_CLK20)) + 1);
	case ESP32P4_CLK_MCPWM1:
		return parent_rate / (FIELD_GET(MCPWM1_DIV, readl(cc->base + TIMER_CLK20)) + 1);
	case ESP32P4_CLK_I3C:
		return parent_rate / (FIELD_GET(I3C_MST_DIV, readl(cc->base + I3C_CLK119)) + 1);
	case ESP32P4_CLK_ISP:
		return parent_rate / (FIELD_GET(ISP_CLK_DIV, readl(cc->base + IOMUX_CLK26)) + 1);
	case ESP32P4_CLK_H264:
		return parent_rate / (FIELD_GET(H264_CLK_DIV, readl(cc->base + IOMUX_CLK26)) + 1);
	case ESP32P4_CLK_IOMUX:
		return parent_rate / (FIELD_GET(IOMUX_CLK_DIV, readl(cc->base + IOMUX_CLK26)) + 1);
	case ESP32P4_CLK_LCD:
		return p4_frac_field_rate(cc, parent_rate, UART_CLK_CTRL(0),
					  GENMASK(7, 0), GENMASK(15, 8), GENMASK(23, 16));
	case ESP32P4_CLK_CAM:
		return p4_frac_field_rate(cc, parent_rate, CAM_CLK120,
					  GENMASK(7, 0), GENMASK(15, 8), GENMASK(23, 16));
	case ESP32P4_CLK_FLASH:
		return parent_rate /
		       (FIELD_GET(FLASH_CORE_DIV, readl(cc->base + EMAC_RMII_CLK_CTRL)) + 1);
	case ESP32P4_CLK_PSRAM:
		return parent_rate /
		       (FIELD_GET(PSRAM_CORE_DIV, readl(cc->base + EMAC_RMII_CLK_CTRL)) + 1);
	case ESP32P4_CLK_SDMMC: {
		u32 edges = readl(cc->base + SDIO_CLK_EDGES);

		if (readl(cc->base + SDIO_CLK_SOURCE) & SDIO_LS_EN)
			return parent_rate / (FIELD_GET(SDIO_EDGE_L, edges) + 1);
		return parent_rate / READ_ONCE(cc->sdmmc_div);
	}
	default:
		return parent_rate;
	}
}

static const struct clk_ops p4_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_clk_rate,
	.get_parent = p4_mux_get_parent,
	.set_parent = p4_mux_set_parent,
	.determine_rate = clk_hw_determine_rate_no_reparent,
};

/* TRM ch.12 PERI_CLK_CTRL03.MIPI_DSI_DPICLK_DIV_NUM (N + 1). */
static int p4_dsi_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	u32 div;

	if (!req->rate || !req->best_parent_rate)
		return -EINVAL;
	div = DIV_ROUND_UP(req->best_parent_rate, req->rate);
	if (!div || div > 256)
		return -ERANGE;
	req->rate = req->best_parent_rate / div;
	return 0;
}

static int p4_dsi_set_rate(struct clk_hw *hw, unsigned long rate,
			 unsigned long parent)
{
	struct p4_cc *cc = to_p4_clk(hw)->cc;
	unsigned long flags;
	u32 div;

	if (!rate || !parent)
		return -EINVAL;
	div = DIV_ROUND_CLOSEST(parent, rate);
	if (!div || div > 256 || parent / div != rate)
		return -ERANGE;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, DSI_CLK03, DSI_DPI_DIV, FIELD_PREP(DSI_DPI_DIV, div - 1));
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static const struct clk_ops p4_dsi_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.get_parent = p4_mux_get_parent,
	.set_parent = p4_mux_set_parent,
	.recalc_rate = p4_clk_rate,
	.determine_rate = p4_dsi_determine_rate,
	.set_rate = p4_dsi_set_rate,
};

static int p4_sdmmc_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long parent_rate = req->best_parent_rate;
	unsigned int div;

	if (!req->rate || !parent_rate)
		return -EINVAL;
	/*
	 * EDGE_H is half the period. Use even divisors and a resulting
	 * frequency at or below the requested rate.
	 */
	div = max_t(unsigned int, SDIO_MIN_DIV,
		    round_up(DIV_ROUND_UP(parent_rate, req->rate), 2));
	if (div > SDIO_MAX_DIV)
		return -EINVAL;
	req->rate = parent_rate / div;
	return 0;
}

static int p4_sdmmc_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	unsigned int div;
	unsigned long flags;

	if (!rate)
		return -EINVAL;
	div = DIV_ROUND_CLOSEST(parent_rate, rate);
	if (div < SDIO_MIN_DIV || div > SDIO_MAX_DIV ||
	    div % 2 || parent_rate / div != rate)
		return -EINVAL;

	/*
	 * Program the edges now, not only on the next enable: the clk core
	 * skips set_rate entirely when the requested rate equals the cached
	 * rate derived from the firmware leftover edges, so the enable path
	 * must never reprogram a stale cached divider over hardware the
	 * core rate was derived from.  See probe-time cache initialisation.
	 */
	spin_lock_irqsave(&clk->cc->lock, flags);
	WRITE_ONCE(clk->cc->sdmmc_div, div);
	p4_sdmmc_program_edges(clk->cc, div);
	spin_unlock_irqrestore(&clk->cc->lock, flags);
	return 0;
}

static const struct clk_ops p4_sdmmc_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_clk_rate,
	.get_parent = p4_mux_get_parent,
	.set_parent = p4_mux_set_parent,
	.determine_rate = p4_sdmmc_determine_rate,
	.set_rate = p4_sdmmc_set_rate,
};

static u8 p4_parlio_rx_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	u32 value = readl(clk->cc->base + GPSPI_CLK117);

	switch (FIELD_GET(PARLIO_RX_SRC, value)) {
	case 0:
		return 0; /* XTAL */
	case PARLIO_PAD_SRC:
		return 1; /* external PAD_PARLIO_RX_CLK */
	case 1:
		return 2; /* RC_FAST */
	default:
		return 3; /* PLL_F160M */
	}
}

static int p4_parlio_rx_set_parent(struct clk_hw *hw, u8 index)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	static const u8 hw_sel[] = { 0, PARLIO_PAD_SRC, 1, 2 };
	unsigned long flags;

	if (index >= ARRAY_SIZE(hw_sel))
		return -EINVAL;

	spin_lock_irqsave(&cc->lock, flags);
	p4_update_external(cc->lp_hp_clk, PARLIO_PAD_RX_EN,
			   index == 1 ? PARLIO_PAD_RX_EN : 0);
	p4_update(cc, PARLIO_CLK118, PARLIO_RX_FRAC, 0);
	p4_update(cc, GPSPI_CLK117, PARLIO_RX_DIV | PARLIO_RX_SRC,
		  FIELD_PREP(PARLIO_RX_SRC, hw_sel[index]));
	spin_unlock_irqrestore(&cc->lock, flags);

	return 0;
}

static unsigned long p4_parlio_rx_rate(struct clk_hw *hw, unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 r117 = readl(cc->base + GPSPI_CLK117);
	u32 r118 = readl(cc->base + PARLIO_CLK118);

	return p4_frac_div_rate(parent, FIELD_GET(PARLIO_RX_DIV, r117),
				r118 & 0xff, (r118 >> 8) & 0xff);
}

static const struct clk_ops p4_parlio_rx_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_parlio_rx_rate,
	.get_parent = p4_parlio_rx_parent,
	.set_parent = p4_parlio_rx_set_parent,
	.determine_rate = __clk_mux_determine_rate,
};

static unsigned long p4_parlio_tx_rate(struct clk_hw *hw, unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 r118 = readl(cc->base + PARLIO_CLK118);
	u32 r119 = readl(cc->base + I3C_CLK119);

	return p4_frac_div_rate(parent, FIELD_GET(PARLIO_TX_DIV, r118),
				r119 & 0xff, (r119 >> 8) & 0xff);
}

static unsigned int p4_parlio_tx_div(unsigned long parent, unsigned long rate)
{
	return clamp_t(unsigned int, DIV_ROUND_CLOSEST(parent, rate), 1, 256);
}

static int p4_parlio_tx_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long parent = req->best_parent_rate;

	req->rate = parent / p4_parlio_tx_div(parent, max(1UL, req->rate));
	return 0;
}

static int p4_parlio_tx_set_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	unsigned int div;

	if (!rate || !parent)
		return -EINVAL;
	div = p4_parlio_tx_div(parent, rate);
	spin_lock_irqsave(&cc->lock, flags);
	p4_update_external(cc->lp_hp_clk, PARLIO_PAD_TX_EN, 0);
	p4_update(cc, I3C_CLK119, PARLIO_TX_FRAC, 0);
	p4_update(cc, PARLIO_CLK118, PARLIO_TX_DIV,
		  FIELD_PREP(PARLIO_TX_DIV, div - 1));
	spin_unlock_irqrestore(&cc->lock, flags);

	return 0;
}

static const struct clk_ops p4_parlio_tx_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_parlio_tx_rate,
	.get_parent = p4_mux_get_parent,
	.set_parent = p4_mux_set_parent,
	.determine_rate = p4_parlio_tx_determine_rate,
	.set_rate = p4_parlio_tx_set_rate,
};

static u8 p4_uart_get_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	int port = p4_uart_port(clk->id);
	u32 sel;

	if (port < 0)
		return 0;
	sel = FIELD_GET(UART_SCLK_SRC, readl(clk->cc->base + UART_CLK_CTRL(port)));
	if (sel == 3)
		dev_err_ratelimited(clk->cc->dev, "UART%u has reserved clock source 3\n", port);
	return sel;
}

static int p4_uart_set_parent(struct clk_hw *hw, u8 index)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	int port = p4_uart_port(clk->id);
	unsigned long flags;

	if (port < 0 || index >= 3)
		return -EINVAL;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, UART_CLK_CTRL(port), UART_SCLK_SRC,
		  FIELD_PREP(UART_SCLK_SRC, index));
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static unsigned long p4_uart_rate(struct clk_hw *hw, unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	int port = p4_uart_port(clk->id);

	if (port < 0)
		return parent;
	return p4_frac_field_rate(clk->cc, parent, UART_CLK_DIV_CTRL(port),
				  UART_SCLK_DIV, UART_SCLK_FRAC_N, UART_SCLK_FRAC_D);
}

static int p4_uart_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long parent = req->best_parent_rate;
	unsigned long min_rate, rate;

	if (!parent || !req->rate)
		return -EINVAL;
	min_rate = DIV_ROUND_UP(parent, FIELD_MAX(UART_SCLK_DIV) + 1);
	rate = clamp(req->rate, min_rate, parent);
	req->rate = parent / DIV_ROUND_UP(parent, rate);
	return 0;
}

static int p4_uart_set_rate(struct clk_hw *hw, unsigned long rate,
			    unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	int port = p4_uart_port(clk->id);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	unsigned int div;

	if (!rate || !parent)
		return -EINVAL;
	div = DIV_ROUND_CLOSEST(parent, rate);

	if (port < 0 || !div || div > FIELD_MAX(UART_SCLK_DIV) + 1)
		return -ERANGE;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, UART_CLK_DIV_CTRL(port), UART_SCLK_DIV | UART_SCLK_FRAC,
		  FIELD_PREP(UART_SCLK_DIV, div - 1));
	spin_unlock_irqrestore(&cc->lock, flags);

	return 0;
}

static const struct clk_ops p4_uart_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_uart_rate,
	.get_parent = p4_uart_get_parent,
	.set_parent = p4_uart_set_parent,
	.determine_rate = p4_uart_determine_rate,
	.set_rate = p4_uart_set_rate,
};

static unsigned long p4_rmii_rate(struct clk_hw *hw, unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	u32 div = FIELD_GET(RMII_RX_CLK_DIV, readl(clk->cc->base + SDIO_CLK_SOURCE));

	return parent / (div + 1);
}

static int p4_rmii_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long parent = req->best_parent_rate;

	req->rate = req->rate <= parent / 20 ? parent / 20 : parent / 2;
	return 0;
}

static int p4_rmii_set_rate(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;
	u32 div;

	if (!rate || (rate != parent / 2 && rate != parent / 20))
		return -EINVAL;

	/* Reference clock remains 50 MHz. RX/TX require 25 or 2.5 MHz. */
	div = parent / rate - 1;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, SDIO_CLK_SOURCE, RMII_RX_CLK_DIV | RMII_TX_CLK_DIV,
		  FIELD_PREP(RMII_RX_CLK_DIV, div) |
		  FIELD_PREP(RMII_TX_CLK_DIV, div));
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static const struct clk_ops p4_rmii_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_rmii_rate,
	.determine_rate = p4_rmii_determine_rate,
	.set_rate = p4_rmii_set_rate,
};

static u8 p4_i2s_get_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_i2s_layout *layout = p4_i2s_layout(clk->id);
	/* TRM ch.12 PERI_CLK_CTRL13/15/18: XTAL, APLL, PAD; IDF adds PLL160 on ECO3+. */
	u32 sel = p4_i2s_read(clk->cc, layout->tx.gate, 0x6) >> 1;

	switch (sel) {
	case 0: return 0; /* XTAL */
	case 1: return 1; /* APLL */
	case 2: return 2; /* PAD_I2S<n>_MCLK (TRM ch.12 PERI_CLK_CTRL11..19). */
	case 3: return 3; /* PLL_F160M, IDF i2s_ll_get_clk_src(), ECO3+. */
	default: return 0;
	}
}

static int p4_i2s_set_parent(struct clk_hw *hw, u8 index)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	const struct p4_i2s_layout *layout = p4_i2s_layout(clk->id);
	static const u8 hw_sel[] = { 0, 1, 2, 3 };
	unsigned long flags;

	if (index >= ARRAY_SIZE(hw_sel) || (index == 3 && cc->revision < 300))
		return -EINVAL;
	spin_lock_irqsave(&cc->lock, flags);
	p4_i2s_write(cc, layout->rx.gate, 0x6, hw_sel[index] << 1);
	p4_i2s_write(cc, layout->tx.gate, 0x6, hw_sel[index] << 1);
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static unsigned long p4_i2s_rate(struct clk_hw *hw, unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	const struct p4_i2s_div *tx = &p4_i2s_layout(clk->id)->tx;
	u32 integer = p4_i2s_read(cc, tx->n, 0xff) ?: 256;
	u32 z = p4_i2s_read(cc, tx->z, I2S_DIV_MAX);
	u32 denom, num;

	integer = max(integer, 2U);
	if (!z)
		return parent / integer;

	denom = (p4_i2s_read(cc, tx->x, I2S_DIV_MAX) + 1) * z +
		p4_i2s_read(cc, tx->y, I2S_DIV_MAX);
	num = p4_i2s_read(cc, tx->yn1, 1) ? denom - z : z;
	return DIV_ROUND_CLOSEST_ULL((u64)parent * denom, integer * denom + num);
}

static int p4_i2s_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	if (req->rate < DIV_ROUND_UP(req->best_parent_rate, 256) ||
	    req->rate > req->best_parent_rate / 2)
		return -ERANGE;
	return 0;
}

static void p4_i2s_write_div(struct p4_cc *cc, const struct p4_i2s_div *div,
			    u32 integer, u32 x, u32 y, u32 z, bool yn1)
{
	p4_i2s_write(cc, div->n, 0xff, integer & 0xff);
	p4_i2s_write(cc, div->x, I2S_DIV_MAX, x);
	p4_i2s_write(cc, div->y, I2S_DIV_MAX, y);
	p4_i2s_write(cc, div->z, I2S_DIV_MAX, z);
	p4_i2s_write(cc, div->yn1, 1, yn1);
}

static int p4_i2s_set_rate(struct clk_hw *hw, unsigned long rate,
			  unsigned long parent)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	const struct p4_i2s_layout *layout = p4_i2s_layout(clk->id);
	unsigned long flags, num, denom;
	u32 integer, x = 0, y = 0, z = 0;
	bool yn1 = false;

	if (!rate)
		return -EINVAL;
	integer = parent / rate;
	if (integer < 2 || integer > 256)
		return -ERANGE;

	num = parent % rate;
	denom = rate;
	if (num) {
		rational_best_approximation(num, denom, I2S_DIV_MAX, I2S_DIV_MAX,
					    &num, &denom);
		if (num == denom)
			integer++;
		else if (num) {
			yn1 = num > denom / 2;
			z = yn1 ? denom - num : num;
			x = denom / z - 1;
			y = denom % z;
		}
	}
	if (integer > 256)
		return -ERANGE;

	spin_lock_irqsave(&cc->lock, flags);
	p4_i2s_write_div(cc, &layout->rx, integer, x, y, z, yn1);
	p4_i2s_write_div(cc, &layout->tx, integer, x, y, z, yn1);
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static const struct clk_ops p4_i2s_clk_ops = {
	.enable = p4_clk_enable,
	.disable = p4_clk_disable,
	.is_enabled = p4_clk_is_enabled,
	.recalc_rate = p4_i2s_rate,
	.get_parent = p4_i2s_get_parent,
	.set_parent = p4_i2s_set_parent,
	.determine_rate = p4_i2s_determine_rate,
	.set_rate = p4_i2s_set_rate,
};

/*
 * Root oscillators, PLLs, reference taps, and HP/LP system clocks.
 * TRM ch.12 §12.2.2 Figure 12.2-1 & §12.5.1-12.5.3.
 */
/* TRM ch.12 LP_CLKRST_HP_CLK_CTRL: HP distribution gates, not PLL power. */
static u32 p4_root_gate(unsigned int id)
{
	switch (id) {
	case ESP32P4_CLK_RC_FAST: return LP_HP_FOSC_20M_EN;
	case ESP32P4_CLK_RC_SLOW: return LP_HP_SOSC_150K_EN;
	/* RC32K is not covered in TRM ch.12 table 12.2-2; IDF
	 * LP_CLKRST_HP_RC_32K_CLK_EN / clk_ll_rc32k_digi_enable(). */
	case ESP32P4_CLK_RC32K:   return BIT(17);
	case ESP32P4_CLK_LP_PLL:  return LP_HP_PLL_8M_EN;
	case ESP32P4_CLK_CPLL:    return LP_HP_CPLL_400M_EN;
	case ESP32P4_CLK_SPLL:    return LP_HP_SPLL_480M_EN;
	case ESP32P4_CLK_MPLL:    return LP_HP_MPLL_500M_EN;
	case ESP32P4_CLK_APLL:    return LP_HP_APLL_EN;
	case ESP32P4_CLK_SDIO_PLL0: return BIT(23);
	default: return 0;
	}
}

static int p4_root_is_enabled(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	u32 mask = p4_root_gate(clk->id);

	return !mask || !!(readl(clk->cc->lp_hp_clk) & mask);
}

static int p4_root_enable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 mask = p4_root_gate(clk->id);
	unsigned long flags;

	spin_lock_irqsave(&cc->lock, flags);
	p4_update_external(cc->lp_hp_clk, mask, mask);
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static void p4_root_disable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;

	spin_lock_irqsave(&cc->lock, flags);
	p4_update_external(cc->lp_hp_clk, p4_root_gate(clk->id), 0);
	spin_unlock_irqrestore(&cc->lock, flags);
}

static unsigned long p4_root_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);

	switch (clk->id) {
	case ESP32P4_CLK_RC_FAST: return RC_FAST_FREQ_HZ;
	case ESP32P4_CLK_RC_SLOW: return RC_SLOW_FREQ_HZ;
	case ESP32P4_CLK_RC32K: return 32768;
	case ESP32P4_CLK_LP_PLL:  return LP_PLL_FREQ_HZ;
	case ESP32P4_CLK_XTAL_D2: return parent_rate / 2;
	case ESP32P4_CLK_CPLL:    return clk->cc->cpll_rate;
	case ESP32P4_CLK_SDIO_PLL0: return parent_rate * 5;
	case ESP32P4_CLK_SPLL:    return parent_rate * 12;    /* 40 MHz * 12 = 480 MHz */
	case ESP32P4_CLK_MPLL:    return clk->cc->mpll_rate;
	case ESP32P4_CLK_APLL:    return clk->cc->apll_rate;
	default:                  return parent_rate;
	}
}

static u8 p4_root_get_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);

	/* IDF clk_ll_lp_pll_get_src(); TRM ch.12 LP_CLK_CONF. */
	if (clk->id == ESP32P4_CLK_LP_PLL)
		return !!(readl(clk->cc->lp_fast_clksel) & BIT(10));
	return 0;
}

static const struct clk_ops p4_root_clk_ops = {
	.get_parent = p4_root_get_parent,
	.enable = p4_root_enable,
	.disable = p4_root_disable,
	.is_enabled = p4_root_is_enabled,
	.recalc_rate = p4_root_rate,
};

struct p4_tap_desc {
	u16 div_reg;
	u32 div_mask;
	u16 en_reg;
	u32 en_mask;
	bool usb_reg;
};

static const struct p4_tap_desc *p4_tap_desc(unsigned int id)
{
	static const struct p4_tap_desc f240 = { REF_CLK0, REF_240M_DIV, REF_CLK1, REF_240M_EN };
	static const struct p4_tap_desc f160 = { REF_CLK0, REF_160M_DIV, REF_CLK2, REF_160M_EN };
	static const struct p4_tap_desc f120 = { REF_CLK1, REF_120M_DIV, REF_CLK2, REF_120M_EN };
	static const struct p4_tap_desc f80  = { REF_CLK1, REF_80M_DIV,  REF_CLK2, REF_80M_EN };
	static const struct p4_tap_desc f50  = { REF_CLK0, REF_50M_DIV,  REF_CLK1, REF_50M_EN };
	static const struct p4_tap_desc f25  = { REF_CLK0, REF_25M_DIV,  REF_CLK1, REF_25M_EN };
	static const struct p4_tap_desc f20  = { REF_CLK1, REF_20M_DIV,  REF_CLK2, REF_20M_EN };
	static const struct p4_tap_desc f48  = { 0, USB_48M_DIV, 0, 0, true };
	static const struct p4_tap_desc f12  = { 0, USB_12M_DIV, 0, 0, true };

	switch (id) {
	case ESP32P4_CLK_PLL_F240M: return &f240;
	case ESP32P4_CLK_PLL_F160M: return &f160;
	case ESP32P4_CLK_PLL_F120M: return &f120;
	case ESP32P4_CLK_PLL_F80M:  return &f80;
	case ESP32P4_CLK_PLL_F50M:  return &f50;
	case ESP32P4_CLK_PLL_F25M:  return &f25;
	case ESP32P4_CLK_PLL_F20M:  return &f20;
	case ESP32P4_CLK_PLL_F48M:  return &f48;
	case ESP32P4_CLK_PLL_F12M:  return &f12;
	default: return NULL;
	}
}

static int p4_pll_tap_is_enabled(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_tap_desc *d = p4_tap_desc(clk->id);

	if (!d || !d->en_mask)
		return 1;
	return !!(readl(clk->cc->base + d->en_reg) & d->en_mask);
}

static int p4_pll_tap_enable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_tap_desc *d = p4_tap_desc(clk->id);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;

	if (!d || !d->en_mask)
		return 0;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, d->en_reg, d->en_mask, d->en_mask);
	spin_unlock_irqrestore(&cc->lock, flags);
	return 0;
}

static void p4_pll_tap_disable(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_tap_desc *d = p4_tap_desc(clk->id);
	struct p4_cc *cc = clk->cc;
	unsigned long flags;

	if (!d || !d->en_mask)
		return;
	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, d->en_reg, d->en_mask, 0);
	spin_unlock_irqrestore(&cc->lock, flags);
}

static unsigned long p4_pll_tap_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	const struct p4_tap_desc *d = p4_tap_desc(clk->id);
	u32 val, div;

	if (!d)
		return parent_rate;
	if (d->usb_reg) {
		if (!clk->cc->lp_usb_ctrl0)
			return clk->id == ESP32P4_CLK_PLL_F48M ?
			       parent_rate / 10 : parent_rate / 40;
		val = readl(clk->cc->lp_usb_ctrl0);
	} else {
		val = readl(clk->cc->base + d->div_reg);
	}
	div = (val & d->div_mask) >> __ffs(d->div_mask);
	return parent_rate / (div + 1);
}

static const struct clk_ops p4_pll_tap_ops = {
	.enable = p4_pll_tap_enable,
	.disable = p4_pll_tap_disable,
	.is_enabled = p4_pll_tap_is_enabled,
	.recalc_rate = p4_pll_tap_rate,
};

static u8 p4_soc_get_parent(struct clk_hw *hw)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 sel;

	switch (clk->id) {
	case ESP32P4_CLK_HP_ROOT:
		if (!cc->lp_hp_clk)
			return 1;
		sel = FIELD_GET(LP_HP_ROOT_SRC, readl(cc->lp_hp_clk));
		return sel;
	/* TRM ch.12 table 12.2-2 leaves sel=2 invalid. IDF
	 * clk_ll_rtc_slow_get_src() identifies it as RC32K on hw_ver1.
	 */
	case ESP32P4_CLK_LP_SLOW:
		if (!cc->lp_fast_clksel)
			return 0;
		sel = FIELD_GET(LP_SLOW_CLK_SEL, readl(cc->lp_fast_clksel));
		return sel;
	case ESP32P4_CLK_LP_FAST:
		if (!cc->lp_fast_clksel)
			return 1;
		sel = FIELD_GET(LP_FAST_CLK_SEL, readl(cc->lp_fast_clksel));
		return sel;
	default:
		return 0;
	}
}

static int p4_soc_is_enabled(struct clk_hw *hw)
{
	return 1;
}

static unsigned long p4_soc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;

	switch (clk->id) {
	case ESP32P4_CLK_CPU: {
		u32 s = readl(cc->base + CPU_CLK_STATUS0);

		return p4_frac_div_rate(parent_rate,
					FIELD_GET(CPU_DIV_NUM_CUR, s),
					FIELD_GET(CPU_DIV_N_CUR, s),
					FIELD_GET(CPU_DIV_D_CUR, s));
	}
	case ESP32P4_CLK_MEM:
		return p4_frac_field_rate(cc, parent_rate, ROOT_CLK1,
					  MEM_DIV_NUM, MEM_DIV_N, MEM_DIV_D);
	case ESP32P4_CLK_SYS: {
		u32 r1 = readl(cc->base + ROOT_CLK1);
		u32 r2 = readl(cc->base + ROOT_CLK2);

		return p4_frac_div_rate(parent_rate, FIELD_GET(SYS_DIV_NUM, r1),
					FIELD_GET(SYS_DIV_N, r2),
					FIELD_GET(SYS_DIV_D, r2));
	}
	case ESP32P4_CLK_APB: {
		u32 r2 = readl(cc->base + ROOT_CLK2);
		u32 r3 = readl(cc->base + ROOT_CLK3);

		return p4_frac_div_rate(parent_rate, FIELD_GET(APB_DIV_NUM, r2),
					FIELD_GET(APB_DIV_N, r2),
					FIELD_GET(APB_DIV_D, r3));
	}

	case ESP32P4_CLK_LP_PERI:
		if (!cc->lp_fast_clksel)
			return parent_rate;
		return parent_rate /
		       (FIELD_GET(LP_PERI_DIV_NUM, readl(cc->lp_fast_clksel)) + 1);
	default:
		return parent_rate;
	}
}

static const struct clk_ops p4_soc_clk_ops = {
	.is_enabled = p4_soc_is_enabled,
	.get_parent = p4_soc_get_parent,
	.recalc_rate = p4_soc_rate,
};

/*
 * ESP32-P4 dynamic CPU/MEM/SYS/APB operating points (ESP-IDF rtc_clk.c).
 * Constraints: MEM_CLK <= 200 MHz, APB_CLK <= 100 MHz, mem_div <= 2.
 * CPLL stays enabled across XTAL transitions so switching back is instant.
 */
struct p4_cpu_rate {
	unsigned long rate;
	u8 src;		/* 0 = XTAL (40 MHz), 1 = CPLL (360/400 MHz) */
	u8 cpu_div;
	u8 mem_div;
	u8 sys_div;
	u8 apb_div;
};

static const struct p4_cpu_rate p4_cpu_rates_360[] = {
	{  90000000UL, 1, 4, 1, 1, 1 },
	{ 180000000UL, 1, 2, 1, 1, 2 },
	{ 360000000UL, 1, 1, 2, 1, 2 },
};

static const struct p4_cpu_rate p4_cpu_rates_400[] = {
	{ 100000000UL, 1, 4, 1, 1, 1 },
	{ 200000000UL, 1, 2, 1, 1, 2 },
	{ 400000000UL, 1, 1, 2, 1, 2 },
};

static const struct p4_cpu_rate *p4_cpu_table(struct p4_cc *cc, size_t *count)
{
	if (cc->cpll_rate >= 380000000UL) {
		*count = ARRAY_SIZE(p4_cpu_rates_400);
		return p4_cpu_rates_400;
	}
	*count = ARRAY_SIZE(p4_cpu_rates_360);
	return p4_cpu_rates_360;
}

static const struct p4_cpu_rate *p4_cpu_find_rate(struct p4_cc *cc,
						  unsigned long rate)
{
	size_t i, count;
	const struct p4_cpu_rate *tbl = p4_cpu_table(cc, &count);

	for (i = 0; i < count; i++) {
		if (tbl[i].rate == rate)
			return &tbl[i];
	}
	return NULL;
}

static int p4_cpu_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct p4_clk *clk = to_p4_clk(hw);
	size_t i, count;
	const struct p4_cpu_rate *tbl = p4_cpu_table(clk->cc, &count);
	const struct p4_cpu_rate *best = &tbl[0];

	for (i = 0; i < count; i++) {
		if (tbl[i].rate <= req->rate)
			best = &tbl[i];
	}
	req->rate = best->rate;
	return 0;
}

struct p4_cpu_switch_args {
	void __iomem *base;
	void __iomem *lp_hp_clk;
	const struct p4_cpu_rate *cfg;
	unsigned long old_rate;
	u32 old_src;
};

static inline void p4_rmw_raw(void __iomem *addr, u32 mask, u32 val)
{
	__raw_writel((__raw_readl(addr) & ~mask) | val, addr);
}

static inline int p4_bus_update_raw(void __iomem *base)
{
	int timeout;

	asm volatile("fence iorw, iorw" ::: "memory");
	__raw_writel(__raw_readl(base + ROOT_CLK0) | SOC_CLK_DIV_UPDATE,
		     base + ROOT_CLK0);
	asm volatile("fence iorw, iorw" ::: "memory");
	for (timeout = 20000; timeout > 0; timeout--) {
		if (!(__raw_readl(base + ROOT_CLK0) & SOC_CLK_DIV_UPDATE))
			return 0;
	}
	return -ETIMEDOUT;
}

static int __section(".p4_sram.text") noinline p4_cpu_hw_switch(void *data)
{
	struct p4_cpu_switch_args *a = data;
	void __iomem *base = a->base;
	const struct p4_cpu_rate *cfg = a->cfg;
	int ret = 0;

	/*
	 * Both harts are parked in stop_machine() with IRQs off and this code
	 * executes from L2MEM SRAM so XIP/PSRAM/APB cannot be accessed while
	 * root clock dividers or LP_HP_ROOT_SRC transition.
	 */
	if (cfg->src == 0) {
		p4_rmw_raw(a->lp_hp_clk, LP_HP_ROOT_SRC,
			   FIELD_PREP(LP_HP_ROOT_SRC, 0));
		asm volatile("fence iorw, iorw" ::: "memory");
		(void)__raw_readl(a->lp_hp_clk);
		p4_rmw_raw(base + ROOT_CLK0,
			   CPU_DIV_NUM | CPU_DIV_N | CPU_DIV_D,
			   FIELD_PREP(CPU_DIV_NUM, cfg->cpu_div - 1));
		p4_rmw_raw(base + ROOT_CLK1,
			   MEM_DIV_NUM | MEM_DIV_N | MEM_DIV_D | SYS_DIV_NUM,
			   FIELD_PREP(MEM_DIV_NUM, cfg->mem_div - 1) |
			   FIELD_PREP(SYS_DIV_NUM, cfg->sys_div - 1));
		p4_rmw_raw(base + ROOT_CLK2,
			   SYS_DIV_N | SYS_DIV_D | APB_DIV_NUM | APB_DIV_N,
			   FIELD_PREP(APB_DIV_NUM, cfg->apb_div - 1));
		p4_rmw_raw(base + ROOT_CLK3, APB_DIV_D, 0);
		ret = p4_bus_update_raw(base);
	} else if (a->old_src != 1 || cfg->rate >= a->old_rate) {
		/* Upscaling (or XTAL->CPLL): APB -> SYS -> MEM -> CPU. */
		p4_rmw_raw(base + ROOT_CLK2, APB_DIV_NUM | APB_DIV_N,
			   FIELD_PREP(APB_DIV_NUM, cfg->apb_div - 1));
		p4_rmw_raw(base + ROOT_CLK3, APB_DIV_D, 0);
		ret = p4_bus_update_raw(base);
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK1, SYS_DIV_NUM,
				   FIELD_PREP(SYS_DIV_NUM, cfg->sys_div - 1));
			p4_rmw_raw(base + ROOT_CLK2, SYS_DIV_N | SYS_DIV_D, 0);
			ret = p4_bus_update_raw(base);
		}
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK1,
				   MEM_DIV_NUM | MEM_DIV_N | MEM_DIV_D,
				   FIELD_PREP(MEM_DIV_NUM, cfg->mem_div - 1));
			ret = p4_bus_update_raw(base);
		}
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK0,
				   CPU_DIV_NUM | CPU_DIV_N | CPU_DIV_D,
				   FIELD_PREP(CPU_DIV_NUM, cfg->cpu_div - 1));
			ret = p4_bus_update_raw(base);
		}
		if (!ret && a->old_src != 1) {
			p4_rmw_raw(a->lp_hp_clk, LP_HP_ROOT_SRC,
				   FIELD_PREP(LP_HP_ROOT_SRC, 1));
			asm volatile("fence iorw, iorw" ::: "memory");
			(void)__raw_readl(a->lp_hp_clk);
		}
	} else {
		/* Downscaling on CPLL: CPU -> MEM -> SYS -> APB. */
		p4_rmw_raw(base + ROOT_CLK0,
			   CPU_DIV_NUM | CPU_DIV_N | CPU_DIV_D,
			   FIELD_PREP(CPU_DIV_NUM, cfg->cpu_div - 1));
		ret = p4_bus_update_raw(base);
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK1,
				   MEM_DIV_NUM | MEM_DIV_N | MEM_DIV_D,
				   FIELD_PREP(MEM_DIV_NUM, cfg->mem_div - 1));
			ret = p4_bus_update_raw(base);
		}
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK1, SYS_DIV_NUM,
				   FIELD_PREP(SYS_DIV_NUM, cfg->sys_div - 1));
			p4_rmw_raw(base + ROOT_CLK2, SYS_DIV_N | SYS_DIV_D, 0);
			ret = p4_bus_update_raw(base);
		}
		if (!ret) {
			p4_rmw_raw(base + ROOT_CLK2, APB_DIV_NUM | APB_DIV_N,
				   FIELD_PREP(APB_DIV_NUM, cfg->apb_div - 1));
			p4_rmw_raw(base + ROOT_CLK3, APB_DIV_D, 0);
			ret = p4_bus_update_raw(base);
		}
	}
	asm volatile("fence iorw, iorw" ::: "memory");
	return ret;
}

static int p4_cpu_set_rate(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	struct p4_cpu_switch_args args;
	unsigned long old_parent_rate;

	args.cfg = p4_cpu_find_rate(cc, rate);
	if (!args.cfg)
		return -EINVAL;

	args.base = cc->base;
	args.lp_hp_clk = cc->lp_hp_clk;
	args.old_src = FIELD_GET(LP_HP_ROOT_SRC, readl(cc->lp_hp_clk));
	old_parent_rate = (args.old_src == 1) ? cc->cpll_rate :
			  (args.old_src == 2) ? RC_FAST_FREQ_HZ :
			  clk_hw_get_rate(cc->xtal_hw);
	args.old_rate = p4_soc_rate(hw, old_parent_rate);

	return stop_machine(p4_cpu_hw_switch, &args, NULL);
}

static unsigned long p4_cpu_recalc_rate(struct clk_hw *hw,
					unsigned long parent_rate)
{
	struct p4_clk *clk = to_p4_clk(hw);
	struct p4_cc *cc = clk->cc;
	u32 src = FIELD_GET(LP_HP_ROOT_SRC, readl(cc->lp_hp_clk));
	unsigned long root = (src == 1) ? cc->cpll_rate :
			     (src == 2) ? RC_FAST_FREQ_HZ :
			     clk_hw_get_rate(cc->xtal_hw);
	u32 s = readl(cc->base + CPU_CLK_STATUS0);

	return p4_frac_div_rate(root, FIELD_GET(CPU_DIV_NUM_CUR, s),
				FIELD_GET(CPU_DIV_N_CUR, s),
				FIELD_GET(CPU_DIV_D_CUR, s));
}

static const struct clk_ops p4_cpu_clk_ops = {
	.is_enabled = p4_soc_is_enabled,
	.recalc_rate = p4_cpu_recalc_rate,
	.determine_rate = p4_cpu_determine_rate,
	.set_rate = p4_cpu_set_rate,
};

static int p4_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct p4_cc *cc = container_of(rcdev, struct p4_cc, reset);
	unsigned long flags;
	u32 reg, bit;

	switch (id) {
	case ESP32P4_RST_I2C0:
		reg = HP_RST1;
		bit = I2C0_RST;
		break;
	case ESP32P4_RST_I2C1:
		reg = HP_RST1;
		bit = I2C1_RST;
		break;
	case ESP32P4_RST_UART0:
		reg = HP_RST1;
		bit = UART_CORE_RST(0) | UART_APB_RST(0);
		break;
	case ESP32P4_RST_UART1 ... ESP32P4_RST_UART4: {
		unsigned int port = 1 + id - ESP32P4_RST_UART1;

		reg = HP_RST1;
		bit = UART_CORE_RST(port) | UART_APB_RST(port);
		break;
	}
	case ESP32P4_RST_UHCI:
		reg = HP_RST1;
		bit = HP_UHCI_RESET;
		break;
	case ESP32P4_RST_PARLIO_BUS:
		reg = HP_RST2;
		bit = HP_PARLIO_RESET;
		break;
	case ESP32P4_RST_PARLIO_RX:
		reg = HP_RST2;
		bit = HP_PARLIO_RX_RESET;
		break;
	case ESP32P4_RST_PARLIO_TX:
		reg = HP_RST2;
		bit = HP_PARLIO_TX_RESET;
		break;
	case ESP32P4_RST_I3C:
		reg = HP_RST1;
		bit = HP_I3C_MST_RESET;
		break;
	case ESP32P4_RST_JPEG:
		reg = HP_RST0;
		bit = HP_JPEG_RESET;
		break;
	case ESP32P4_RST_LCDCAM:
		reg = HP_RST2;
		bit = HP_LCDCAM_RESET;
		break;
	case ESP32P4_RST_ISP:
		reg = HP_RST0;
		bit = HP_ISP_RESET;
		break;
	case ESP32P4_RST_H264:
		reg = HP_RST2;
		bit = HP_H264_RESET;
		break;
	case ESP32P4_RST_PPA:
		reg = HP_RST1;
		bit = HP_PPA_RESET;
		break;
	case ESP32P4_RST_ADC:
		reg = HP_RST2;
		bit = ADC_RESET;
		break;
	case ESP32P4_RST_GPSPI3:
		reg = HP_RST2;
		bit = GPSPI3_RST;
		break;
	case ESP32P4_RST_GPSPI2:
		reg = HP_RST2;
		bit = GPSPI2_RST;
		break;
	case ESP32P4_RST_DMA2D:
		reg = HP_RST0;
		bit = HP_DMA2D_RESET;
		break;
	case ESP32P4_RST_VDMA:
		reg = HP_RST0;
		bit = BIT(21); /* HP_SYS_CLKRST HP_RST_EN0.DW_GDMA_RST_EN */
		break;
	case ESP32P4_RST_AXI_GDMA:
		reg = HP_RST0;
		bit = HP_AXI_PDMA_RESET;
		break;
	case ESP32P4_RST_AHB_GDMA:
		reg = HP_RST0;
		bit = HP_AHB_PDMA_RESET;
		break;
	case ESP32P4_RST_MCPWM0:
		reg = HP_RST1;
		bit = MCPWM0_RESET;
		break;
	case ESP32P4_RST_MCPWM1:
		reg = HP_RST1;
		bit = MCPWM1_RESET;
		break;
	case ESP32P4_RST_RMT:
		reg = HP_RST1;
		bit = RMT_RESET;
		break;
	case ESP32P4_RST_LEDC:
		reg = HP_RST1;
		bit = LEDC_RESET;
		break;
	case ESP32P4_RST_PCNT:
		reg = HP_RST1;
		bit = PCNT_APB_RESET;
		break;
	case ESP32P4_RST_TWAI0 ... ESP32P4_RST_TWAI2:
		reg = HP_RST1;
		bit = TWAI_RESET(id - ESP32P4_RST_TWAI0);
		break;
	case ESP32P4_RST_I2S0:
	case ESP32P4_RST_I2S1:
	case ESP32P4_RST_I2S2:
		reg = HP_RST2;
		bit = I2S_APB_RESET(id == ESP32P4_RST_I2S0 ? 0 : 1 + id - ESP32P4_RST_I2S1);
		break;
	default:
		return -EINVAL;
	}

	spin_lock_irqsave(&cc->lock, flags);
	p4_update(cc, reg, bit, bit);
	readl(cc->base + reg);
	udelay(1);
	p4_update(cc, reg, bit, 0);
	readl(cc->base + reg);
	spin_unlock_irqrestore(&cc->lock, flags);

	return 0;
}

static const struct reset_control_ops p4_reset_ops = {
	.reset = p4_reset,
};

static int p4_reg_clk(struct device *dev, struct p4_cc *cc, unsigned int id,
		      const char *name, const struct clk_ops *ops,
		      unsigned long flags, struct clk_hw **parents,
		      unsigned int num_parents)
{
	struct clk_parent_data pdata[5] = { };
	struct clk_init_data init = {
		.name = name,
		.ops = ops,
		.flags = flags,
		.parent_data = pdata,
		.num_parents = num_parents,
	};
	struct p4_clk *clk;
	unsigned int i;
	int ret;

	for (i = 0; i < num_parents; i++) {
		pdata[i].hw = parents[i];
		if (!parents[i]) {
			switch (id) {
			case ESP32P4_CLK_PARLIO_RX:
				pdata[i].fw_name = "parlio-rx";
				break;
			case ESP32P4_CLK_I2S0:
				pdata[i].fw_name = "i2s0-mclk";
				break;
			case ESP32P4_CLK_I2S1:
				pdata[i].fw_name = "i2s1-mclk";
				break;
			case ESP32P4_CLK_I2S2:
				pdata[i].fw_name = "i2s2-mclk";
				break;
			default:
				pdata[i].fw_name = i == 1 ? "xtal32k" : "osc-slow";
				break;
			}
		}
	}

	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return -ENOMEM;
	clk->cc = cc;
	clk->id = id;
	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);
	if (ret)
		return ret;
	cc->hws[id] = &clk->hw;
	return 0;
}

static void __iomem *p4_opt_ioremap(struct platform_device *pdev, unsigned int idx)
{
	if (!platform_get_resource(pdev, IORESOURCE_MEM, idx))
		return NULL;
	return devm_platform_ioremap_resource(pdev, idx);
}

/*
 * TRM ch.49 Analog I2C Controller — I2C0_CTRL, ANA_CONF2; ch.12
 * Reset and Clock — CPLL/MPLL/APLL sources. The internal PLL byte fields
 * are not described by the TRM. Their definitions and arithmetic are from
 * IDF clk_ll_cpll_get_freq_mhz(), clk_ll_mpll_get_freq_mhz(),
 * clk_ll_apll_get_config() and clk_tree_hal_get_apll_freq_hz().
 *
 * Snapshot firmware-owned PLLs before registering any clocks/consumers.
 * Linux never retunes these PLLs. Do not access the analog controller from
 * recalc_rate(): the sensor regmap owns it after provider registration.
 */
static int p4_pll_read(void __iomem *ana, u8 block, u32 route, u8 reg, u8 *data)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(ana, val, !(val & BIT(25)), 1, 10000);
	if (ret)
		return ret;
	writel(0, ana + 0x1c);
	writel(route, ana + 0x20);
	writel(block | (reg << 8), ana);
	ret = readl_poll_timeout(ana, val, !(val & BIT(25)), 1, 10000);
	if (!ret)
		*data = FIELD_GET(GENMASK(23, 16), val);
	return ret;
}

static int p4_read_plls(struct platform_device *pdev, struct p4_cc *cc)
{
	void __iomem *ana, *efuse;
	u32 version, old_en, conf1, conf2, clock;
	u8 ref, div, od, s0, s1, s2;
	unsigned long xtal = clk_hw_get_rate(cc->xtal_hw);
	int ret, restore;

	/* Temporary mappings avoid claiming the sensor/nvmem resources. */
	efuse = of_iomap(pdev->dev.of_node, 7);
	ana = of_iomap(pdev->dev.of_node, 6);
	if (!efuse || !ana) {
		ret = -ENOMEM;
		goto unmap;
	}
	ret = regmap_read(cc->lpperi, LP_PERI_CLOCK_EN, &old_en);
	if (ret)
		goto unmap;
	ret = regmap_set_bits(cc->lpperi, LP_PERI_CLOCK_EN,
			      LP_I2CMST_CLOCK_EN | LP_EFUSE_CLOCK_EN);
	if (ret)
		goto unmap;
	/* TRM ch.10 eFuse Controller — RD_MAC_SYS_2 is a read-only shadow.
	 * IDF efuse_ll_get_chip_wafer_version_{major,minor} supplies the fields.
	 */
	version = readl(efuse);
	cc->revision = ((FIELD_GET(BIT(23), version) << 2) |
			FIELD_GET(GENMASK(5, 4), version)) * 100 + (version & 0xf);
	conf1 = readl(ana + 0x1c);
	conf2 = readl(ana + 0x20);
	clock = readl(ana + 0x34);
	writel(clock | BIT(0), ana + 0x34);

	ret = p4_pll_read(ana, 0x67, BIT(11), 2, &ref);
	if (ret)
		goto restore;
	ret = p4_pll_read(ana, 0x67, BIT(11), 3, &div);
	if (ret)
		goto restore;
	/* IDF clk_ll_cpll_get_freq_mhz(): +4 applies only before ECO1. */
	cc->cpll_rate = div_u64((u64)xtal * (div + (cc->revision < 1 ? 4 : 0)),
				(ref & 0xf) + 1);
	ret = p4_pll_read(ana, 0x63, BIT(9), 2, &div);
	if (ret)
		goto restore;
	cc->mpll_rate = div_u64((u64)xtal * ((div >> 3) + 1), (div & 7) + 1);
	ret = p4_pll_read(ana, 0x6f, BIT(8), 4, &od);
	if (ret)
		goto restore;
	ret = p4_pll_read(ana, 0x6f, BIT(8), 7, &s2);
	if (ret)
		goto restore;
	ret = p4_pll_read(ana, 0x6f, BIT(8), 8, &s1);
	if (ret)
		goto restore;
	ret = p4_pll_read(ana, 0x6f, BIT(8), 9, &s0);
	if (ret)
		goto restore;
	cc->apll_rate = div_u64((u64)xtal * (((4 + (s2 & 0x3f)) << 16) |
					 (s1 << 8) | s0), ((od & 0x1f) + 2) << 17);
restore:
	writel(conf1, ana + 0x1c);
	writel(conf2, ana + 0x20);
	writel(clock, ana + 0x34);
	restore = regmap_update_bits(cc->lpperi, LP_PERI_CLOCK_EN,
				     LP_I2CMST_CLOCK_EN | LP_EFUSE_CLOCK_EN, old_en);
	if (!ret)
		ret = restore;
unmap:
	iounmap(ana);
	iounmap(efuse);
	return ret;
}

static int p4_peripheral_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw **h;
	struct clk *c;
	struct p4_cc *cc;
	unsigned int i;
	int ret;

	cc = devm_kzalloc(dev, sizeof(*cc), GFP_KERNEL);
	if (!cc)
		return -ENOMEM;
	cc->dev = dev;
	cc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cc->base))
		return PTR_ERR(cc->base);
	cc->lp_reset = p4_opt_ioremap(pdev, 1);
	if (IS_ERR(cc->lp_reset))
		return PTR_ERR(cc->lp_reset);
	cc->lp_hp_clk = p4_opt_ioremap(pdev, 2);
	if (IS_ERR(cc->lp_hp_clk))
		return PTR_ERR(cc->lp_hp_clk);
	cc->emac_ctrl = p4_opt_ioremap(pdev, 3);
	if (IS_ERR(cc->emac_ctrl))
		return PTR_ERR(cc->emac_ctrl);
	cc->lp_fast_clksel = p4_opt_ioremap(pdev, 4);
	if (IS_ERR(cc->lp_fast_clksel))
		return PTR_ERR(cc->lp_fast_clksel);
	cc->lp_usb_ctrl0 = p4_opt_ioremap(pdev, 5);
	if (IS_ERR(cc->lp_usb_ctrl0))
		return PTR_ERR(cc->lp_usb_ctrl0);
	cc->lpperi = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
							     "espressif,lpperi");
	if (IS_ERR(cc->lpperi))
		return PTR_ERR(cc->lpperi);

	if (!cc->lp_hp_clk || !cc->lp_fast_clksel || !cc->lp_usb_ctrl0 ||
	    !cc->lpperi)
		return dev_err_probe(dev, -EINVAL, "missing clock register resources\n");

	c = devm_clk_get(dev, "xtal");
	if (IS_ERR(c))
		return PTR_ERR(c);
	cc->xtal_hw = __clk_get_hw(c);

	c = devm_clk_get_optional(dev, "rmii-ref");
	if (IS_ERR(c))
		return PTR_ERR(c);
	cc->rmii_ref_hw = c ? __clk_get_hw(c) : NULL;

	c = devm_clk_get_optional(dev, "parlio-rx");
	if (IS_ERR(c))
		return PTR_ERR(c);
	cc->parlio_rx_hw = c ? __clk_get_hw(c) : NULL;

	ret = p4_read_plls(pdev, cc);
	if (ret)
		return dev_err_probe(dev, ret, "PLL readback failed\n");
	spin_lock_init(&cc->lock);
	cc->sdmmc_div = SDIO_DEFAULT_DIV;
	/*
	 * Firmware (SPL/U-Boot) may leave the SDMMC LS clock running with a
	 * programmed divider.  The clk core derives the initial rate from
	 * those edges, but it skips set_rate when the requested rate matches,
	 * so seed the cached divider from the hardware.  Otherwise the first
	 * enable would reprogram the default divider and the DW-MSHC would
	 * divide a clock that is off by a factor of two from bus_hz.
	 * TRM ch.12 HP_SYS_CLKRST_PERI_CLK_CTRL01/02.
	 */
	if (readl(cc->base + SDIO_CLK_SOURCE) & SDIO_LS_EN) {
		unsigned int hw_div = FIELD_GET(SDIO_EDGE_L,
						readl(cc->base + SDIO_CLK_EDGES)) + 1;

		if (hw_div >= SDIO_MIN_DIV && hw_div <= SDIO_MAX_DIV)
			cc->sdmmc_div = hw_div;
	}

	/*
	 * Set safe default muxes for peripherals whose POR default differs from
	 * board usage (ISP expects PLL_F240M/3 = 80 MHz; LP UART/I2C need XTAL_D2
	 * for crystal-accurate baud/bus timings).
	 */
	if (FIELD_GET(ISP_CLK_SRC, readl(cc->base + CRYPTO_CLK25)) == 0 &&
	    !(readl(cc->base + CRYPTO_CLK25) & ISP_CLK_EN)) {
		p4_update(cc, CRYPTO_CLK25, ISP_CLK_SRC, ISP_CLK_PLL240);
		p4_update(cc, IOMUX_CLK26, ISP_CLK_DIV, FIELD_PREP(ISP_CLK_DIV, 2));
	}

	h = cc->hws;
	for (i = 0; i < ESP32P4_CLK_NR; i++)
		h[i] = ERR_PTR(-ENOENT);

	/*
	 * Register roots, PLLs, taps, and system buses first so child clocks
	 * resolve parent struct clk_hw pointers immediately.
	 */
#define REG(id, name, ops, flags, ...) do {					\
	struct clk_hw *__p[] = { __VA_ARGS__ };					\
	ret = p4_reg_clk(dev, cc, (id), (name), (ops), (flags),			\
			 __p, ARRAY_SIZE(__p));					\
	if (ret)								\
		return ret;							\
} while (0)
#define REG0(id, name, ops, flags)						\
	p4_reg_clk(dev, cc, (id), (name), (ops), (flags), NULL, 0)

	/* Root oscillators: always-on / PMU-owned (TRM ch.12 §12.2.3). */
	ret = REG0(ESP32P4_CLK_RC_FAST, "p4-rc-fast", &p4_root_clk_ops, 0);
	if (ret)
		return ret;
	ret = REG0(ESP32P4_CLK_RC_SLOW, "p4-rc-slow", &p4_root_clk_ops, 0);
	if (ret)
		return ret;
	ret = REG0(ESP32P4_CLK_RC32K, "p4-rc32k", &p4_root_clk_ops, 0);
	if (ret)
		return ret;
	REG(ESP32P4_CLK_LP_PLL, "p4-lp-pll", &p4_root_clk_ops, 0,
	    h[ESP32P4_CLK_RC32K], NULL);
	REG(ESP32P4_CLK_XTAL_D2, "p4-xtal-d2", &p4_root_clk_ops, 0, cc->xtal_hw);

	/* Main PLLs: CPLL drives CPU/SYS/APB; SPLL drives Flash; MPLL drives PSRAM. */
	REG(ESP32P4_CLK_CPLL, "p4-cpll", &p4_root_clk_ops, 0, cc->xtal_hw);
	REG(ESP32P4_CLK_SPLL, "p4-spll", &p4_root_clk_ops, 0, cc->xtal_hw);
	REG(ESP32P4_CLK_MPLL, "p4-mpll", &p4_root_clk_ops, 0, cc->xtal_hw);
	REG(ESP32P4_CLK_APLL, "p4-apll", &p4_root_clk_ops, 0, cc->xtal_hw);
	/* TRM ch.12 SDIO_PLL0; IDF CLK_LL_PLL_SDIO_FREQ_MHZ = 200. */
	REG(ESP32P4_CLK_SDIO_PLL0, "p4-sdio-pll0", &p4_root_clk_ops, 0, cc->xtal_hw);

	/*
	 * PLL reference taps (TRM §12.5.1 REF_CLK_CTRL0..2 & HP_USB_CLKRST_CTRL0).
	 * IDF clk_gate_ll.h warns PLL_F240M (Key Manager) & PLL_F160M (PVT) must
	 * stay ungated; 120M/80M/50M/25M/20M can gate when no consumer is active.
	 */
	REG(ESP32P4_CLK_PLL_F240M, "p4-pll-f240m", &p4_pll_tap_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F160M, "p4-pll-f160m", &p4_pll_tap_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F120M, "p4-pll-f120m", &p4_pll_tap_ops, 0, h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F80M,  "p4-pll-f80m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F50M,  "p4-pll-f50m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_MPLL]);
	REG(ESP32P4_CLK_PLL_F25M,  "p4-pll-f25m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_MPLL]);
	REG(ESP32P4_CLK_PLL_F20M,  "p4-pll-f20m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F48M,  "p4-pll-f48m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_PLL_F12M,  "p4-pll-f12m",  &p4_pll_tap_ops, 0, h[ESP32P4_CLK_SPLL]);

	/* HP & LP system/bus hierarchy (TRM §12.2.4.1 & §12.2.4.2). Always-on. */
	REG(ESP32P4_CLK_HP_ROOT, "p4-hp-root", &p4_soc_clk_ops,
	    CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
	    cc->xtal_hw, h[ESP32P4_CLK_CPLL], h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_CPU, "p4-cpu", &p4_cpu_clk_ops,
	    CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE, h[ESP32P4_CLK_HP_ROOT]);
	REG(ESP32P4_CLK_MEM, "p4-mem", &p4_soc_clk_ops,
	    CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE, h[ESP32P4_CLK_CPU]);
	REG(ESP32P4_CLK_SYS, "p4-sys", &p4_soc_clk_ops,
	    CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE, h[ESP32P4_CLK_MEM]);
	REG(ESP32P4_CLK_APB, "p4-apb", &p4_soc_clk_ops,
	    CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE, h[ESP32P4_CLK_SYS]);

	REG(ESP32P4_CLK_LP_SLOW, "p4-lp-slow", &p4_soc_clk_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_RC_SLOW], NULL, h[ESP32P4_CLK_RC32K], NULL);
	REG(ESP32P4_CLK_LP_FAST, "p4-lp-fast", &p4_soc_clk_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_RC_FAST], cc->xtal_hw, h[ESP32P4_CLK_LP_PLL]);
	REG(ESP32P4_CLK_LP_PERI, "p4-lp-peri", &p4_soc_clk_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_LP_FAST]);

	/*
	 * TRM ch.12 SOC_CLK_CTRL0.SPI{0,1}_MEM_CLK_EN and
	 * PERI_CLK_CTRL00: flash supplies XIP instructions, PSRAM holds data.
	 * Neither may be gated during Linux execution.
	 * SOC_CLK_CTRL2.SYSTIMER_CLK_EN / PERI_CLK_CTRL21.SYSTIMER_CLK_EN:
	 * the early TIMER_OF_DECLARE clocksource predates this provider.
	 * SOC_CLK_CTRL3.IOMUX_CLK_EN / PERI_CLK_CTRL26.IOMUX_CLK_EN:
	 * preserve pin routing, including the early console.
	 * SOC_CLK_CTRL2.USB_DEVICE_CLK_EN / LP_CLKRST_HP_USB_CLKRST_CTRL0:
	 * USB Serial/JTAG is also the external debug transport; it must remain
	 * available without a Linux tty consumer (TRM ch.56 USB Serial/JTAG).
	 */
	REG(ESP32P4_CLK_FLASH, "p4-flash", &p4_clk_ops, CLK_IS_CRITICAL,
	    cc->xtal_hw, h[ESP32P4_CLK_SPLL], h[ESP32P4_CLK_CPLL]);
	REG(ESP32P4_CLK_PSRAM, "p4-psram", &p4_clk_ops, CLK_IS_CRITICAL,
	    cc->xtal_hw, h[ESP32P4_CLK_MPLL], h[ESP32P4_CLK_SPLL], h[ESP32P4_CLK_CPLL]);
	REG(ESP32P4_CLK_SYSTIMER, "p4-systimer", &p4_clk_ops, CLK_IS_CRITICAL,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_IOMUX, "p4-iomux", &p4_clk_ops, CLK_IS_CRITICAL,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_USB_DEVICE, "p4-usb-device", &p4_clk_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_PLL_F48M]);
	REG(ESP32P4_CLK_RTC_TIMER, "p4-rtc-timer", &p4_soc_clk_ops, CLK_IS_CRITICAL,
	    h[ESP32P4_CLK_LP_SLOW]);

	/* TRM ch.12 SOC_CLK_CTRL0/1 and PERI_CLK_CTRL03: DSI and VDMA. */
	REG(ESP32P4_CLK_DSI_BUS, "p4-dsi-bus", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_VDMA, "p4-vdma", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_DSI_PHY, "p4-dsi-phy", &p4_clk_ops, 0,
	    h[ESP32P4_CLK_PLL_F20M], h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F25M]);
	REG(ESP32P4_CLK_DSI_DPI, "p4-dsi-dpi", &p4_dsi_clk_ops, CLK_SET_RATE_GATE | CLK_SET_PARENT_GATE,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F240M], h[ESP32P4_CLK_PLL_F160M], h[ESP32P4_CLK_APLL]);

	/* Peripheral clocks (IDs 0..59) */
	REG(ESP32P4_CLK_I2C0, "p4-i2c0", &p4_clk_ops, 0, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_I2C1, "p4-i2c1", &p4_clk_ops, 0, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_GPSPI2, "p4-gpspi2", &p4_clk_ops, CLK_GET_RATE_NOCACHE,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_SDIO_PLL0],
	    h[ESP32P4_CLK_APLL], h[ESP32P4_CLK_SPLL]);
	REG(ESP32P4_CLK_GPSPI3, "p4-gpspi3", &p4_clk_ops, CLK_GET_RATE_NOCACHE,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_SDIO_PLL0],
	    h[ESP32P4_CLK_APLL], h[ESP32P4_CLK_SPLL]);

	REG(ESP32P4_CLK_UART0, "p4-uart0", &p4_uart_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_UART1, "p4-uart1", &p4_uart_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_UART2, "p4-uart2", &p4_uart_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_UART3, "p4-uart3", &p4_uart_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_UART4, "p4-uart4", &p4_uart_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);

	REG(ESP32P4_CLK_AHB_GDMA, "p4-ahb-gdma", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_AXI_GDMA, "p4-axi-gdma", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_DMA2D, "p4-dma2d", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_PPA, "p4-ppa", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_JPEG, "p4-jpeg", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_UHCI, "p4-uhci", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_USBHS, "p4-usbhs", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_USBFS, "p4-usbfs", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_PARLIO_BUS, "p4-parlio-bus", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	REG(ESP32P4_CLK_PCNT, "p4-pcnt", &p4_clk_ops, 0, h[ESP32P4_CLK_APB]);
	REG(ESP32P4_CLK_LCDCAM, "p4-lcdcam", &p4_clk_ops, 0, h[ESP32P4_CLK_APB]);

	REG(ESP32P4_CLK_I2S0, "p4-i2s0", &p4_i2s_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_APLL], NULL, h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_I2S1, "p4-i2s1", &p4_i2s_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_APLL], NULL, h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_I2S2, "p4-i2s2", &p4_i2s_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_APLL], NULL, h[ESP32P4_CLK_PLL_F160M]);

	REG(ESP32P4_CLK_MWDT0, "p4-mwdt0", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_MWDT1, "p4-mwdt1", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_GPTIMER0, "p4-gptimer0", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_GPTIMER1, "p4-gptimer1", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_LEDC, "p4-ledc", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_RMT, "p4-rmt", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_ADC, "p4-adc", &p4_clk_ops, CLK_GET_RATE_NOCACHE,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F80M]);
	REG(ESP32P4_CLK_EMAC_PTP, "p4-emac-ptp", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F80M]);

	REG(ESP32P4_CLK_MCPWM0, "p4-mcpwm0", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_MCPWM1, "p4-mcpwm1", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_I3C, "p4-i3c", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F160M], h[ESP32P4_CLK_PLL_F120M]);
	REG(ESP32P4_CLK_LCD, "p4-lcd", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F160M], h[ESP32P4_CLK_APLL]);
	REG(ESP32P4_CLK_CAM, "p4-cam", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F160M], h[ESP32P4_CLK_APLL]);
	REG(ESP32P4_CLK_ISP, "p4-isp", &p4_clk_ops, CLK_GET_RATE_NOCACHE,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F240M], h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_H264, "p4-h264", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_PLL_F240M]);

	REG(ESP32P4_CLK_AES_SHA, "p4-aes-sha", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST],
	    h[ESP32P4_CLK_PLL_F240M], h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_RSA, "p4-rsa", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST],
	    h[ESP32P4_CLK_PLL_F240M], h[ESP32P4_CLK_PLL_F160M]);
	REG(ESP32P4_CLK_ECC, "p4-ecc", &p4_clk_ops, 0,
	    cc->xtal_hw, h[ESP32P4_CLK_RC_FAST],
	    h[ESP32P4_CLK_PLL_F240M], h[ESP32P4_CLK_PLL_F160M]);

	REG(ESP32P4_CLK_TWAI0, "p4-twai0", &p4_clk_ops, 0, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_TWAI1, "p4-twai1", &p4_clk_ops, 0, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);
	REG(ESP32P4_CLK_TWAI2, "p4-twai2", &p4_clk_ops, 0, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST]);

	if (cc->lp_reset) {
		REG(ESP32P4_CLK_SDMMC, "p4-sdmmc", &p4_sdmmc_clk_ops, CLK_SET_RATE_GATE,
		    h[ESP32P4_CLK_PLL_F160M], h[ESP32P4_CLK_APLL]);
		REG(ESP32P4_CLK_EMAC, "p4-emac", &p4_clk_ops, 0, h[ESP32P4_CLK_SYS]);
	}
	if (cc->lp_hp_clk) {
		if (cc->rmii_ref_hw)
			REG(ESP32P4_CLK_EMAC_RMII, "p4-emac-rmii", &p4_rmii_clk_ops, 0,
			    cc->rmii_ref_hw);
		REG(ESP32P4_CLK_PARLIO_RX, "p4-parlio-rx", &p4_parlio_rx_ops,
		    CLK_SET_PARENT_GATE, cc->xtal_hw, cc->parlio_rx_hw,
		    h[ESP32P4_CLK_RC_FAST], h[ESP32P4_CLK_PLL_F160M]);
		REG(ESP32P4_CLK_PARLIO_TX, "p4-parlio-tx", &p4_parlio_tx_ops,
		    CLK_SET_RATE_GATE, cc->xtal_hw, h[ESP32P4_CLK_RC_FAST],
		    h[ESP32P4_CLK_PLL_F160M]);
	}
	if (cc->lpperi) {
		/* Always-on eFuse clock (shared S31/P4 nvmem driver has no clk_get). */
		REG(ESP32P4_CLK_LP_EFUSE, "p4-lp-efuse", &p4_clk_ops, CLK_IS_CRITICAL,
		    h[ESP32P4_CLK_LP_PERI]);
		REG(ESP32P4_CLK_ANA_I2C, "p4-ana-i2c", &p4_clk_ops, 0,
		    h[ESP32P4_CLK_LP_PERI]);
	}

#undef REG
#undef REG0

	data = devm_kzalloc(dev, struct_size(data, hws, ESP32P4_CLK_NR), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = ESP32P4_CLK_NR;
	memcpy(data->hws, h, sizeof(data->hws[0]) * ESP32P4_CLK_NR);

	cc->reset.owner = THIS_MODULE;
	cc->reset.ops = &p4_reset_ops;
	cc->reset.of_node = dev->of_node;
	cc->reset.nr_resets = ESP32P4_RST_NR;
	ret = devm_reset_controller_register(dev, &cc->reset);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id p4_peripheral_of_match[] = {
	{ .compatible = "espressif,esp32p4-rev1-peripheral-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4_peripheral_of_match);

static struct platform_driver p4_peripheral_driver = {
	.probe = p4_peripheral_probe,
	.driver = {
		.name = "esp32p4-peripheral-clock",
		.of_match_table = p4_peripheral_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(p4_peripheral_driver);
