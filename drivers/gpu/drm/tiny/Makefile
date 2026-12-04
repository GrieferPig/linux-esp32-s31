# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_DRM_ARCPGU)		+= arcpgu.o
obj-$(CONFIG_DRM_BOCHS)			+= bochs.o
obj-$(CONFIG_DRM_CIRRUS_QEMU)		+= cirrus.o
obj-$(CONFIG_DRM_GM12U320)		+= gm12u320.o
obj-$(CONFIG_DRM_OFDRM)			+= ofdrm.o
obj-$(CONFIG_DRM_PANEL_MIPI_DBI)	+= panel-mipi-dbi.o
obj-$(CONFIG_DRM_SIMPLEDRM)		+= simpledrm.o
# built in only (no exports from a file that cannot include kernel headers)
ifeq ($(CONFIG_DRM_SIMPLEDRM)$(CONFIG_ARM)$(CONFIG_KERNEL_MODE_NEON),yyy)
obj-y					+= simpledrm_neon.o
CFLAGS_simpledrm_neon.o			+= $(CC_FLAGS_FPU)
CFLAGS_REMOVE_simpledrm_neon.o		+= -mgeneral-regs-only
endif
obj-$(CONFIG_TINYDRM_HX8357D)		+= hx8357d.o
obj-$(CONFIG_TINYDRM_ILI9163)		+= ili9163.o
obj-$(CONFIG_TINYDRM_ILI9225)		+= ili9225.o
obj-$(CONFIG_TINYDRM_ILI9341)		+= ili9341.o
obj-$(CONFIG_TINYDRM_ILI9486)		+= ili9486.o
obj-$(CONFIG_TINYDRM_MI0283QT)		+= mi0283qt.o
obj-$(CONFIG_TINYDRM_REPAPER)		+= repaper.o
obj-$(CONFIG_TINYDRM_ST7586)		+= st7586.o
obj-$(CONFIG_TINYDRM_ST7735R)		+= st7735r.o
